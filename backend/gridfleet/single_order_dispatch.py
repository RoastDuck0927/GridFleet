"""Restricted autonomous dispatcher for a single inbound/outbound order.

This integration accepts exactly one inbound cargo, one vehicle, no initial
inventory and no competing work. Multi-vehicle charging remains unsupported.
"""
from gridfleet.dstar import for_task
from gridfleet.energy import choose_charger_route,charge_required,energy_for,trajectory_energy,ChargingStation
from gridfleet.charging import ChargingCoordinator
from gridfleet.motion import Trajectory,build_trajectory
from gridfleet.operation_execution import OperationExecution
from gridfleet.motion_execution import MotionExecution
from gridfleet.shared_execution import SharedExecution
from gridfleet.workload import Workload
from gridfleet.workload_events import WorkloadEvents
from gridfleet.world_transactions import WorldTransactions

class SingleOrderDispatcher:
    def __init__(self,clock,workload: Workload):
        if not isinstance(workload,Workload) or len(workload.inbound)!=1 or len(workload.outbound)!=1 or workload.initial or len(clock.meters)!=1:
            raise ValueError('single-order dispatcher requires one inbound cargo and one robot')
        cargo_id=workload.inbound[0].cargo_id
        if workload.outbound[0].cargo_id!=cargo_id or set(clock.flow.records)!={cargo_id} or clock.flow.inventory:
            raise ValueError('single-order dispatcher workload does not match world')
        self.clock=clock;self.robot=next(iter(clock.meters));self.cargo_id=cargo_id
        meter=clock.meters[self.robot];self.config=meter.config
        if self.robot in clock.flow.charging_robots or self.robot in clock.flow.carriers or self.robot in clock.flow.busy_robots:
            raise ValueError('single-order dispatcher needs an idle empty robot')
        source=next(f for f in clock.flow.map.facilities if f.id==workload.inbound[0].inbound_port)
        plan=clock.table.get(self.robot);size=clock.flow.map.cell_size_meters
        if plan is None or meter.state!='IDLE':raise ValueError('single-order dispatcher requires a stopped idle robot')
        position=plan.trajectory.position_at(0);start=(int(position[0]//size),int(position[1]//size))
        center=((start[0]+.5)*size,(start[1]+.5)*size)
        if position!=center or abs(plan.trajectory.velocity_at(0))>1e-10:raise ValueError('robot must start at a cell center')
        self.floors={self.robot:self.config.energy_reserve*self.config.battery_capacity_wh}
        self._charger(start,0)  # Refuse before time advances if no safe charger is reachable.
        needs_charge=charge_required(meter.battery,self.config.charge_low)
        self.runner=SharedExecution(clock,[],minimums=self.floors,continue_after_lift=True)
        self.workload_events=WorkloadEvents(self.runner,workload);self.tx=WorldTransactions(clock)
        stations={f.id:ChargingStation(f.id,self.config.charging_power,warehouse_map=clock.flow.map) for f in clock.flow.map.facilities if f.type=='CHARGING'}
        self.charging=ChargingCoordinator(clock.flow,clock.table,clock.meters,stations)
        self.runner.add_after_batch(self._dispatch)
        self._charge_budget=None;self._charging_phase=None;self._station_id=None;self._exit_budget=None;self._charge_check=None
        self.charge_sessions=[];self._charge_started=None
        if needs_charge:self.runner.schedule_action(0,20,self._start_charge)
        else:self.runner.schedule_action(0,20,lambda world,at,runner:None)
    def _charger(self,cell,at):
        stations={f.id:0.0 for f in self.clock.flow.map.facilities if f.type=='CHARGING'}
        choice=choose_charger_route(self.clock.flow.map,cell,self.clock.meters[self.robot].battery,self.config,start_time=at,estimated_waits=stations)
        if choice is None:raise ValueError('no safely reachable charging station')
        return choice.travel_energy_wh+choice.waiting_energy_wh
    def _build(self,path,start):
        c=self.config
        return build_trajectory(path,cell_size=self.clock.flow.map.cell_size_meters,acceleration=c.acceleration,
            deceleration=c.deceleration,max_speed=c.max_speed,direction_change_time=c.direction_change_time,start_time=start)
    def _schedule_wait_charge(self,at,deadline,state):
        if deadline<=at or self._charge_check is not None:return
        meter=self.clock.meters[self.robot];idle=self.config.idle_power
        if idle<=0:return
        pos=self.clock.table.get(self.robot).trajectory.position_at(at);size=self.clock.flow.map.cell_size_meters
        cell=(int(pos[0]//size),int(pos[1]//size))
        charge_wh=self._charger(cell,at)
        trigger=max(self.config.charge_low*meter.battery.capacity_wh,self.floors[self.robot]+charge_wh+0.001)
        if meter.battery.remaining_wh<=trigger+1e-9:
            self._start_charge(self.clock,at,self.runner);return
        when=at+(meter.battery.remaining_wh-trigger)*3600/idle
        if when>=deadline:return
        def check(world,time,runner):
            self._charge_check=None
            if world.flow.records[self.cargo_id].state==state and self._charging_phase is None and self.robot not in runner.members:
                self._start_charge(world,time,runner)
        self._charge_check=self.runner.schedule_action(when,20,check)
    def _start_charge(self,world,at,runner):
        if self._charging_phase is not None:raise ValueError('charging task already active')
        size=world.flow.map.cell_size_meters;pos=world.table.get(self.robot).trajectory.position_at(at)
        start=(int(pos[0]//size),int(pos[1]//size))
        waits={sid:0.0 for sid in self.charging.stations}
        choice=choose_charger_route(world.flow.map,start,world.meters[self.robot].battery,self.config,start_time=at,estimated_waits=waits)
        if choice is None:raise ValueError('no safely reachable charging station')
        station=self.charging.stations[choice.station_id];self._station_id=station.id
        self.tx.plan_empty_trip(self.robot,station.cell,at,to_charger_wh=0,waiting_wh=0,charger_reachable=True)
        self._charging_phase='TO_STATION';runner.add(MotionExecution(world,self.robot,minimums=self.floors))
    def _exit_plan(self,station,at):
        world=self.clock;r,c=station.cell;options=[]
        for cell in sorted(((r-1,c),(r+1,c),(r,c-1),(r,c+1))):
            if not (0<=cell[0]<world.flow.map.rows and 0<=cell[1]<world.flow.map.cols) or world.flow.map.grid[cell[0]][cell[1]] not in 'AS':continue
            path=for_task(world.flow.map,cell,station.cell,loaded=False,inventory=set(world.flow.inventory),allowed_facilities=frozenset({station.id})).path()
            if path is not None:
                tr=self._build(path,at);cost=trajectory_energy(tr,move_power_w=self.config.empty_power,idle_power_w=self.config.idle_power)
                options.append((cost,cell))
        if not options:raise ValueError('charging station has no safe exit')
        cost,target=min(options)
        budget=dict(task_wh=0,to_charger_wh=cost,waiting_wh=0,reserve_fraction=self.config.energy_reserve,charger_reachable=True)
        return target,budget
    def _charging_step(self,world,at,runner):
        if self._charging_phase is None:return False
        if self.robot in runner.members:return True
        station=self.charging.stations[self._station_id];meter=world.meters[self.robot]
        if self._charging_phase=='TO_STATION':
            self._exit_target,self._exit_budget=self._exit_plan(station,at)
            self.charging.schedule_charge(runner,self.robot,station.id,at,target_soc=self.config.charge_target,exit_budget=self._exit_budget)
            self._charge_started=(station.id,at,meter.battery.remaining_wh)
            self._charging_phase='CHARGING';return True
        if self._charging_phase=='CHARGING':
            if meter.state=='CHARGING':return True
            sid,started,initial=self._charge_started
            self.charge_sessions.append((sid,started,at,initial,meter.battery.remaining_wh));self._charge_started=None
            plan,clearance=self.charging.plan_exit(self.robot,station.id,self._exit_target,at,exit_budget=self._exit_budget)
            self._charging_phase='EXITING';runner.add(MotionExecution(world,self.robot,minimums=self.floors))
            def clear(current,when,shared):self.charging.release_after_exit(self.robot,station.id,when,exit_budget=self._exit_budget)
            runner.schedule_action(clearance,0,clear);return True
        if self._charging_phase=='EXITING':
            if self.robot in world.flow.charging_robots:return True
            self._charging_phase=None;return False
        raise ValueError('invalid charging task phase')
    def _dispatch(self,world,at,runner):
        cargo=world.flow.records[self.cargo_id];meter=world.meters[self.robot];c=self.config
        if self._charging_step(world,at,runner):return
        if self.robot in runner.members:return
        source=next(f for f in world.flow.map.facilities if f.id==cargo.inbound_port)
        outlet=next(f for f in world.flow.map.facilities if f.id==cargo.outbound_port)
        if cargo.state=='NOT_ARRIVED':
            self._schedule_wait_charge(at,cargo.arrival_time,'NOT_ARRIVED');return
        if cargo.state=='AT_INBOUND' and cargo.pending_robot is None and cargo.pending_inbound_robot is None:
            if charge_required(meter.battery,c.charge_low):raise ValueError('charging is required before dispatch')
            direct=at>=cargo.release_time
            if not direct and cargo.reserved_cell is None:
                try:world.flow.reserve(self.cargo_id,at)
                except ValueError:
                    world.flow.reject_if_no_storage(self.cargo_id,at)
                    return
            target=(outlet.row,outlet.col) if direct else cargo.reserved_cell
            allowed=frozenset({source.id,outlet.id}) if direct else frozenset({source.id})
            path=for_task(world.flow.map,(source.row,source.col),target,loaded=True,inventory=set(world.flow.inventory),allowed_facilities=allowed).path()
            if path is None:raise ValueError('loaded inbound route unavailable')
            move=self._build(path,at+c.lift_time);trajectory=Trajectory(move.segments,move.initial,at)
            self._charge_budget=self._charger(target,move.end_time+c.drop_time)
            current=world.table.get(self.robot).trajectory.position_at(at);size=world.flow.map.cell_size_meters
            origin=((source.row+.5)*size,(source.col+.5)*size)
            if current!=origin:
                bound=energy_for(max(c.loaded_power,c.idle_power),trajectory.end_time-at)+energy_for(c.lift_drop_power,c.lift_time+c.drop_time)
                self.tx.plan_empty_trip(self.robot,(source.row,source.col),at,to_charger_wh=bound+self._charge_budget,waiting_wh=0,charger_reachable=True)
                runner.add(MotionExecution(world,self.robot,minimums=self.floors));return
            if direct:
                self.tx.begin_crossdock_lift(self.cargo_id,self.robot,at,trajectory=trajectory,to_charger_wh=self._charge_budget,waiting_wh=0,charger_reachable=True,allow_unreserved=True)
            else:
                self.tx.begin_inbound_lift(self.cargo_id,self.robot,at,trajectory=trajectory,to_charger_wh=self._charge_budget,waiting_wh=0,charger_reachable=True)
            runner.add(OperationExecution(self.tx,self.cargo_id,self.robot,minimums=self.floors,to_charger_wh=self._charge_budget,waiting_wh=0,charger_reachable=True))
        elif cargo.state=='CARRIED_INBOUND' and meter.state=='IDLE':
            if at>=cargo.release_time:
                pos=world.table.get(self.robot).trajectory.position_at(at);size=world.flow.map.cell_size_meters
                start=(int(pos[0]//size),int(pos[1]//size))
                allowed=frozenset(f.id for f in world.flow.map.facilities if (f.row,f.col) in (start,(outlet.row,outlet.col)))
                path=for_task(world.flow.map,start,(outlet.row,outlet.col),loaded=True,inventory=set(world.flow.inventory),allowed_facilities=allowed).path()
                if path is not None:
                    move=self._build(path,at);budget=self._charger((outlet.row,outlet.col),move.end_time+c.drop_time)
                    try:self.tx.convert_carried_to_crossdock(self.cargo_id,self.robot,at,trajectory=move,to_charger_wh=budget,waiting_wh=0,charger_reachable=True)
                    except ValueError:pass
                    else:
                        self._charge_budget=budget;runner.add(MotionExecution(world,self.robot,minimums=self.floors));return
            self.tx.begin_storage_drop(self.cargo_id,self.robot,at,to_charger_wh=self._charge_budget,waiting_wh=0,charger_reachable=True)
            runner.add(OperationExecution(self.tx,self.cargo_id,self.robot,minimums=self.floors,to_charger_wh=self._charge_budget,waiting_wh=0,charger_reachable=True))
        elif cargo.state=='STORED' and meter.state=='IDLE':
            if at<cargo.release_time:
                self._schedule_wait_charge(at,cargo.release_time,'STORED');return
            if charge_required(meter.battery,c.charge_low):raise ValueError('charging is required before outbound')
            path=for_task(world.flow.map,cargo.cell,(outlet.row,outlet.col),loaded=True,inventory=set(world.flow.inventory),allowed_facilities=frozenset({outlet.id}),handling_cargo_cell=cargo.cell).path()
            if path is None:raise ValueError('stored outbound route unavailable')
            move=self._build(path,at+c.lift_time);trajectory=Trajectory(move.segments,move.initial,at)
            self._charge_budget=self._charger((outlet.row,outlet.col),move.end_time+c.drop_time)
            size=world.flow.map.cell_size_meters;current=world.table.get(self.robot).trajectory.position_at(at)
            origin=((cargo.cell[0]+.5)*size,(cargo.cell[1]+.5)*size)
            if current!=origin:
                bound=energy_for(max(c.loaded_power,c.idle_power),trajectory.end_time-at)+energy_for(c.lift_drop_power,c.lift_time+c.drop_time)
                self.tx.plan_empty_trip(self.robot,cargo.cell,at,to_charger_wh=bound+self._charge_budget,waiting_wh=0,charger_reachable=True)
                runner.add(MotionExecution(world,self.robot,minimums=self.floors));return
            self.tx.begin_outbound_lift(self.cargo_id,self.robot,at,trajectory=trajectory,to_charger_wh=self._charge_budget,waiting_wh=0,charger_reachable=True)
            runner.add(OperationExecution(self.tx,self.cargo_id,self.robot,minimums=self.floors,to_charger_wh=self._charge_budget,waiting_wh=0,charger_reachable=True))
        elif cargo.state=='AT_OUTBOUND' and meter.state=='IDLE':
            self._schedule_wait_charge(at,cargo.outbound_started+world.flow.processing_time,'AT_OUTBOUND');return
        elif cargo.state=='CARRIED_OUTBOUND' and meter.state=='IDLE':
            self.tx.begin_delivery_drop(self.cargo_id,self.robot,at,to_charger_wh=self._charge_budget,waiting_wh=0,charger_reachable=True)
            runner.add(OperationExecution(self.tx,self.cargo_id,self.robot,minimums=self.floors,to_charger_wh=self._charge_budget,waiting_wh=0,charger_reachable=True))
    def run(self):
        engine=self.runner.engine
        if engine.status=='CREATED':engine.start()
        if engine.status!='RUNNING':raise ValueError('execution is not running')
        while engine.status=='RUNNING' and engine.next_time is not None:engine.step()
        if engine.status!='RUNNING':return engine.status
        if self.clock.flow.records[self.cargo_id].state in ('DEPARTED','REJECTED'):engine.finish(all_terminal=True)
        else:engine.stall('direct order is not terminal and no future event remains')
        return engine.status
