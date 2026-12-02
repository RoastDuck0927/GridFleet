"""Restricted one-robot dispatcher for multiple optimized initial pallets."""
from gridfleet.assignment import FeasibleEdge,WaitingTask,fair_hungarian,fair_nearest
from gridfleet.charging import ChargingCoordinator
from gridfleet.dstar import for_task
from gridfleet.energy import ChargingStation,charge_required,energy_for,trajectory_energy
from gridfleet.initialize import InitializedWorld
from gridfleet.motion import Trajectory
from gridfleet.motion_execution import MotionExecution
from gridfleet.operation_execution import OperationExecution
from gridfleet.priority import task_priority
from gridfleet.shared_execution import SharedExecution
from gridfleet.single_order_dispatch import SingleOrderDispatcher
from gridfleet.storage import _path
from gridfleet.workload_events import WorkloadEvents
from gridfleet.world_transactions import WorldTransactions

class SerialInitialDispatcher(SingleOrderDispatcher):
    def __init__(self,initialized: InitializedWorld):
        if not isinstance(initialized,InitializedWorld):raise ValueError('optimized initialized world required')
        world=initialized.clock;work=initialized.scenario.workload
        if work.inbound or not work.initial or len(work.initial)!=len(work.outbound) or len(world.meters)!=1:
            raise ValueError('serial runner requires initial pallets, one robot and no inbound orders')
        if {x.cargo_id for x in initialized.layout.stocks}!=set(work.initial):raise ValueError('optimized layout mismatch')
        self.priority_weights=initialized.scenario.algorithms.priority_weights
        self.clock=world;self.robot=next(iter(world.meters));self.cargo_id=work.initial[0]
        meter=world.meters[self.robot];self.config=meter.config
        if world.flow.time!=0 or meter.state!='IDLE' or self.robot in world.flow.charging_robots or self.robot in world.flow.carriers:
            raise ValueError('fresh idle initialized world required')
        self.floors={self.robot:self.config.energy_reserve*self.config.battery_capacity_wh}
        pos=world.table.get(self.robot).trajectory.position_at(0);size=world.flow.map.cell_size_meters
        self._charger((int(pos[0]//size),int(pos[1]//size)),0)
        needs_charge=charge_required(meter.battery,self.config.charge_low)
        self.runner=SharedExecution(world,[],minimums=self.floors,continue_after_lift=True)
        self.workload_events=WorkloadEvents(self.runner,work);self.tx=WorldTransactions(world)
        stations={f.id:ChargingStation(f.id,self.config.charging_power,warehouse_map=world.flow.map) for f in world.flow.map.facilities if f.type=='CHARGING'}
        self.charging=ChargingCoordinator(world.flow,world.table,world.meters,stations)
        self.runner.add_after_batch(self._dispatch)
        self._charge_budget=None;self._charging_phase=None;self._station_id=None;self._exit_budget=None;self._charge_check=None
        self.charge_sessions=[];self._charge_started=None;self.assignments=[];self._chosen=None;self._energy_retry_key=None
        if needs_charge:self.runner.schedule_action(0,20,self._start_charge)
        else:self.runner.schedule_action(0,20,lambda world,at,runner:None)

    def _candidate(self,world,cargo,at):
        c=self.config;table=world.table;size=world.flow.map.cell_size_meters
        pos=table.get(self.robot).trajectory.position_at(at);start=(int(pos[0]//size),int(pos[1]//size))
        outlet=next(f for f in world.flow.map.facilities if f.id==cargo.outbound_port)
        facilities=frozenset(f.id for f in world.flow.map.facilities if (f.row,f.col) in (start,cargo.cell))
        empty=for_task(world.flow.map,start,cargo.cell,loaded=False,inventory=set(world.flow.inventory),allowed_facilities=facilities).path()
        loaded=for_task(world.flow.map,cargo.cell,(outlet.row,outlet.col),loaded=True,inventory=set(world.flow.inventory),allowed_facilities=frozenset({outlet.id}),handling_cargo_cell=cargo.cell).path()
        if empty is None or loaded is None:return None
        approach=self._build(empty,at);move=self._build(loaded,approach.end_time+c.lift_time)
        try:charger=self._charger((outlet.row,outlet.col),move.end_time+c.drop_time)
        except ValueError:return None
        empty_wh=trajectory_energy(approach,move_power_w=c.empty_power,idle_power_w=c.idle_power)
        loaded_wh=trajectory_energy(move,move_power_w=c.loaded_power,idle_power_w=c.idle_power)
        operation_wh=energy_for(c.lift_drop_power,c.lift_time+c.drop_time)
        task_wh=empty_wh+loaded_wh+operation_wh+energy_for(c.idle_power,c.lift_time)
        if not world.meters[self.robot].battery.can_accept(task_wh,charger,0,c.energy_reserve,charger_reachable=True):return None
        return approach,move,charger,task_wh

    @staticmethod
    def _outbound_components(flow,blocked,ports):
        from collections import deque
        m=flow.map;goals={f.id:(f.row,f.col) for f in m.facilities if f.type=="OUTBOUND"}
        result={}
        for port in ports:
            goal=goals[port];seen={goal};queue=deque([goal])
            while queue:
                node=queue.popleft()
                for cell in m.neighbors(*node):
                    if cell not in seen and cell not in blocked and m.grid[cell[0]][cell[1]] in "SA":
                        seen.add(cell);queue.append(cell)
            result[port]=seen
        return result

    @staticmethod
    def _static_outbound_reachable(flow,cargo,components):
        return any(cell in components[cargo.outbound_port] for cell in flow.map.neighbors(*cargo.cell))

    def _unblocks(self,flow,cargo,*,before=None):
        # Reverse reachability answers all pallet queries for each outlet.
        inventory=set(flow.inventory);after=inventory-{cargo.cell}
        relevant=[item for item in flow.records.values() if item.state=="STORED" and item.cargo_id!=cargo.cargo_id]
        used={item.outbound_port for item in relevant}
        if before is None:before=SerialInitialDispatcher._outbound_components(flow,inventory,used)
        after_reach=SerialInitialDispatcher._outbound_components(flow,after,used)
        m=flow.map
        return sum(not any(cell in before[item.outbound_port] for cell in m.neighbors(*item.cell))
                   and any(cell in after_reach[item.outbound_port] for cell in m.neighbors(*item.cell))
                   for item in relevant)

    def _select(self,world,at,ready):
        candidates={};tasks=[];edges=[];total=sum(row.count('S') for row in world.flow.map.grid)
        for cargo_id,_ in ready:
            cargo=world.flow.records[cargo_id];candidate=self._candidate(world,cargo,at)
            if candidate is None:continue
            score=task_priority(kind='OUTBOUND',wait_seconds=at-cargo.release_time,queue_length=0,
                  inventory_fraction=len(world.flow.inventory)/total,unblocks=self._unblocks(world.flow,cargo),weights=self.priority_weights)
            tasks.append(WaitingTask(cargo_id,score.points,at-cargo.release_time));candidates[cargo_id]=candidate
            approach,move,_,_=candidate
            edges.append(FeasibleEdge(self.robot,cargo_id,move.end_time-at+self.config.drop_time))
        if not edges:return None
        if self.config.assignment=='nearest':
            selected=fair_nearest((self.robot,),tuple(tasks),tuple(edges))
        else:selected=fair_hungarian((self.robot,),tuple(tasks),tuple(edges))
        return None if not selected else (selected[0][1],candidates[selected[0][1]])

    def _dispatch(self,world,at,runner):
        if self._charging_step(world,at,runner):return
        if self.robot in runner.members:return
        meter=world.meters[self.robot];flow=world.flow;c=self.config
        carried=next((item for item in flow.records.values() if item.state=='CARRIED_OUTBOUND'),None)
        if carried is not None:
            if carried.robot!=self.robot or meter.state!='IDLE':raise ValueError('outbound carrier state mismatch')
            self.cargo_id=carried.cargo_id
            self.tx.begin_delivery_drop(self.cargo_id,self.robot,at,to_charger_wh=self._charge_budget,waiting_wh=0,charger_reachable=True)
            runner.add(OperationExecution(self.tx,self.cargo_id,self.robot,minimums=self.floors,to_charger_wh=self._charge_budget,waiting_wh=0,charger_reachable=True));return
        processing=next((item for item in flow.records.values() if item.state=='AT_OUTBOUND'),None)
        if processing is not None:
            self.cargo_id=processing.cargo_id
            self._schedule_wait_charge(at,processing.outbound_started+flow.processing_time,'AT_OUTBOUND');return
        remaining=[item for item in flow.records.values() if item.state=='STORED']
        if not remaining:return
        if charge_required(meter.battery,c.charge_low):self._start_charge(world,at,runner);return
        ready=flow.ready_outbound(at)
        if not ready:
            future=[item for item in remaining if item.release_time>at]
            if not future:raise ValueError('released initial inventory is spatially blocked')
            item=min(future,key=lambda x:(x.release_time,x.cargo_id));self.cargo_id=item.cargo_id
            self._schedule_wait_charge(at,item.release_time,'STORED');return
        selection=self._select(world,at,ready)
        if selection is None:
            key=tuple(sorted((item.cargo_id,item.cell,item.release_time) for item in remaining))
            if self._energy_retry_key!=key and meter.battery.soc<c.charge_target-1e-9:
                self._energy_retry_key=key;self._start_charge(world,at,runner);return
            raise ValueError('no released task has a safe route and energy budget after charging')
        self._energy_retry_key=None
        cid,(approach,move,charger,task_wh)=selection;self.cargo_id=cid;cargo=flow.records[cid];self._charge_budget=charger
        pos=world.table.get(self.robot).trajectory.position_at(at);size=flow.map.cell_size_meters
        origin=((cargo.cell[0]+.5)*size,(cargo.cell[1]+.5)*size)
        if pos!=origin:
            approach_wh=trajectory_energy(approach,move_power_w=c.empty_power,idle_power_w=c.idle_power)
            # The approach transaction calculates its own energy; pass only
            # the remaining task and charger budget to avoid counting it twice.
            self.tx.plan_empty_trip(self.robot,cargo.cell,at,to_charger_wh=task_wh-approach_wh+charger,waiting_wh=0,charger_reachable=True)
            self.assignments.append((at,cid));runner.add(MotionExecution(world,self.robot,minimums=self.floors));return
        future=Trajectory(move.segments,move.initial,at)
        self.tx.begin_outbound_lift(cid,self.robot,at,trajectory=future,to_charger_wh=charger,waiting_wh=0,charger_reachable=True)
        if not self.assignments or self.assignments[-1][1]!=cid:self.assignments.append((at,cid))
        runner.add(OperationExecution(self.tx,cid,self.robot,minimums=self.floors,to_charger_wh=charger,waiting_wh=0,charger_reachable=True))

    def run(self):
        engine=self.runner.engine
        if engine.status=='CREATED':engine.start()
        if engine.status!='RUNNING':raise ValueError('execution is not running')
        while engine.status=='RUNNING' and engine.next_time is not None:engine.step()
        if engine.status!='RUNNING':return engine.status
        if all(item.state in ('DEPARTED','REJECTED') for item in self.clock.flow.records.values()):engine.finish(all_terminal=True)
        else:engine.stall('initial orders are not terminal and no future event remains')
        return engine.status
