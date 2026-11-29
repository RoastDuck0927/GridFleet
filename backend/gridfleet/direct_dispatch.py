"""Restricted autonomous dispatcher for a single direct-cross-dock order.

This incremental integration accepts exactly one inbound cargo, one vehicle,
no initial inventory and no competing work. It is not the fleet dispatcher.
"""
from gridfleet.dstar import for_task
from gridfleet.energy import choose_charger_route,charge_required
from gridfleet.motion import Trajectory,build_trajectory
from gridfleet.operation_execution import OperationExecution
from gridfleet.shared_execution import SharedExecution
from gridfleet.workload import Workload
from gridfleet.workload_events import WorkloadEvents
from gridfleet.world_transactions import WorldTransactions

class DirectCrossdockDispatcher:
    def __init__(self,clock,workload: Workload):
        if not isinstance(workload,Workload) or len(workload.inbound)!=1 or len(workload.outbound)!=1 or workload.initial or len(clock.meters)!=1:
            raise ValueError('direct dispatcher requires one inbound cargo and one robot')
        cargo_id=workload.inbound[0].cargo_id
        if workload.outbound[0].cargo_id!=cargo_id or set(clock.flow.records)!={cargo_id} or clock.flow.inventory:
            raise ValueError('direct dispatcher workload does not match world')
        if workload.outbound[0].release_time>workload.inbound[0].arrival_time:
            raise ValueError('this restricted dispatcher requires release by arrival')
        self.clock=clock;self.robot=next(iter(clock.meters));self.cargo_id=cargo_id
        meter=clock.meters[self.robot];self.config=meter.config
        if self.robot in clock.flow.charging_robots or self.robot in clock.flow.carriers or self.robot in clock.flow.busy_robots:
            raise ValueError('direct dispatcher needs an idle empty robot')
        source=next(f for f in clock.flow.map.facilities if f.id==workload.inbound[0].inbound_port)
        center=((source.row+.5)*clock.flow.map.cell_size_meters,(source.col+.5)*clock.flow.map.cell_size_meters)
        plan=clock.table.get(self.robot)
        if plan is None or plan.trajectory.position_at(0)!=center or meter.state!='IDLE':
            raise ValueError('direct dispatcher requires the robot at the inbound port')
        self.floors={self.robot:self.config.energy_reserve*self.config.battery_capacity_wh}
        # This restricted runner has no charging scheduler. It must refuse
        # before time advances if waiting for arrival would require charging.
        start_charger=self._charger((source.row,source.col),0)
        before_arrival=meter.preview_at(workload.inbound[0].arrival_time,minimum_remaining_wh=self.floors[self.robot]+start_charger)
        if charge_required(before_arrival,self.config.charge_low):raise ValueError('charging is required before arrival')
        self.runner=SharedExecution(clock,[],minimums=self.floors,continue_after_lift=True)
        self.workload_events=WorkloadEvents(self.runner,workload);self.tx=WorldTransactions(clock)
        self.runner.add_after_batch(self._dispatch)
        self._charge_budget=None
    def _charger(self,cell,at):
        stations={f.id:0.0 for f in self.clock.flow.map.facilities if f.type=='CHARGING'}
        choice=choose_charger_route(self.clock.flow.map,cell,self.clock.meters[self.robot].battery,self.config,start_time=at,estimated_waits=stations)
        if choice is None:raise ValueError('no safely reachable charging station')
        return choice.travel_energy_wh+choice.waiting_energy_wh
    def _build(self,path,start):
        c=self.config
        return build_trajectory(path,cell_size=self.clock.flow.map.cell_size_meters,acceleration=c.acceleration,
            deceleration=c.deceleration,max_speed=c.max_speed,direction_change_time=c.direction_change_time,start_time=start)
    def _dispatch(self,world,at,runner):
        cargo=world.flow.records[self.cargo_id];meter=world.meters[self.robot]
        if cargo.state=='AT_INBOUND' and cargo.pending_robot is None and self.robot not in runner.members:
            if charge_required(meter.battery,self.config.charge_low):raise ValueError('charging is required before dispatch')
            source=next(f for f in world.flow.map.facilities if f.id==cargo.inbound_port)
            if at<cargo.release_time:raise ValueError('cargo is not released')
            outlet=next(f for f in world.flow.map.facilities if f.id==cargo.outbound_port)
            path=for_task(world.flow.map,(source.row,source.col),(outlet.row,outlet.col),loaded=True,inventory=set(world.flow.inventory),allowed_facilities=frozenset({source.id,outlet.id})).path()
            if path is None:raise ValueError('direct cross-dock path unavailable')
            move=self._build(path,at+self.config.lift_time);trajectory=Trajectory(move.segments,move.initial,at)
            self._charge_budget=self._charger((outlet.row,outlet.col),move.end_time+self.config.drop_time)
            self.tx.begin_crossdock_lift(self.cargo_id,self.robot,at,trajectory=trajectory,to_charger_wh=self._charge_budget,waiting_wh=0,charger_reachable=True,allow_unreserved=True)
            runner.add(OperationExecution(self.tx,self.cargo_id,self.robot,minimums=self.floors,to_charger_wh=self._charge_budget,waiting_wh=0,charger_reachable=True))
        elif cargo.state=='CARRIED_OUTBOUND' and meter.state=='IDLE' and self.robot not in runner.members:
            self.tx.begin_delivery_drop(self.cargo_id,self.robot,at,to_charger_wh=self._charge_budget,waiting_wh=0,charger_reachable=True)
            runner.add(OperationExecution(self.tx,self.cargo_id,self.robot,minimums=self.floors,to_charger_wh=self._charge_budget,waiting_wh=0,charger_reachable=True))
    def run(self):
        engine=self.runner.engine;engine.start()
        while engine.next_time is not None:engine.step()
        if self.clock.flow.records[self.cargo_id].state=='DEPARTED':engine.finish(all_terminal=True)
        else:engine.stall('direct order is not terminal and no future event remains')
        return engine.status
