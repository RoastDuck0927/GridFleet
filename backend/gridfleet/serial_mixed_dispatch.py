"""Restricted single-robot dispatcher for mixed real inbound and initial stock."""
from gridfleet.assignment import FeasibleEdge,Task,WaitingTask,fair_hungarian,nearest
from gridfleet.charging import ChargingCoordinator
from gridfleet.dstar import for_task
from gridfleet.energy import ChargingStation,charge_required,energy_for,trajectory_energy
from gridfleet.initialize import InitializedWorld
from gridfleet.motion import Trajectory
from gridfleet.motion_execution import MotionExecution
from gridfleet.operation_execution import OperationExecution
from gridfleet.priority import task_priority
from gridfleet.serial_initial_dispatch import SerialInitialDispatcher
from gridfleet.shared_execution import SharedExecution
from gridfleet.workload_events import WorkloadEvents
from gridfleet.world_transactions import WorldTransactions

class SerialMixedDispatcher(SerialInitialDispatcher):
    def __init__(self,initialized: InitializedWorld):
        if not isinstance(initialized,InitializedWorld):raise ValueError('optimized initialized world required')
        world=initialized.clock;work=initialized.scenario.workload
        if not work.outbound or len(world.meters)!=1 or {x.cargo_id for x in initialized.layout.stocks}!=set(work.initial):
            raise ValueError('mixed runner requires one robot and the complete optimized layout')
        self.priority_weights=initialized.scenario.algorithms.priority_weights
        self.clock=world;self.robot=next(iter(world.meters));self.cargo_id=work.outbound[0].cargo_id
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
        self.charge_sessions=[];self._charge_started=None;self.assignments=[];self._energy_retry_key=None
        if needs_charge:self.runner.schedule_action(0,20,self._start_charge)
        else:self.runner.schedule_action(0,20,lambda world,at,runner:None)
    def _inbound_candidate(self,world,cargo,at):
        c=self.config;flow=world.flow;size=flow.map.cell_size_meters
        direct=at>=cargo.release_time
        if direct:target_fac=next(f for f in flow.map.facilities if f.id==cargo.outbound_port);target=(target_fac.row,target_fac.col)
        else:
            if cargo.reserved_cell is not None:target=cargo.reserved_cell
            else:
                allocation=flow._allocation(cargo)
                if allocation.cell is None:return ('NO_STORAGE',allocation.reason)
                target=allocation.cell
        source=next(f for f in flow.map.facilities if f.id==cargo.inbound_port);origin=(source.row,source.col)
        p=world.table.get(self.robot).trajectory.position_at(at);start=(int(p[0]//size),int(p[1]//size))
        allowed=frozenset(f.id for f in flow.map.facilities if (f.row,f.col) in (start,origin))
        empty=for_task(flow.map,start,origin,loaded=False,inventory=set(flow.inventory),allowed_facilities=allowed).path()
        allowed_loaded=frozenset({source.id,cargo.outbound_port}) if direct else frozenset({source.id})
        loaded=for_task(flow.map,origin,target,loaded=True,inventory=set(flow.inventory),allowed_facilities=allowed_loaded).path()
        if empty is None or loaded is None:return None
        approach=self._build(empty,at);move=self._build(loaded,approach.end_time+c.lift_time)
        try:charger=self._charger(target,move.end_time+c.drop_time)
        except ValueError:return None
        empty_wh=trajectory_energy(approach,move_power_w=c.empty_power,idle_power_w=c.idle_power)
        loaded_wh=trajectory_energy(move,move_power_w=c.loaded_power,idle_power_w=c.idle_power)
        if direct:
            # Match the conservative cross-dock lift-and-travel bound.
            loaded_wh=energy_for(max(c.loaded_power,c.idle_power),move.end_time-approach.end_time)
        else:
            # The inbound transaction also budgets stationary time during lift.
            loaded_wh+=energy_for(c.idle_power,c.lift_time)
        task_wh=empty_wh+loaded_wh+energy_for(c.lift_drop_power,c.lift_time+c.drop_time)
        if not world.meters[self.robot].battery.can_accept(task_wh,charger,0,c.energy_reserve,charger_reachable=True):return None
        return ('INBOUND',target,direct,approach,move,charger,task_wh)
    def _select_mixed(self,world,at):
        flow=world.flow;c=self.config;total=sum(row.count('S') for row in flow.map.grid)
        tasks=[];edges=[];candidates={};no_storage=[];unresolved=False
        ready=flow.ready_outbound(at)
        for cid,_ in ready:
            cargo=flow.records[cid];candidate=self._candidate(world,cargo,at)
            if candidate is None:unresolved=True;continue
            score=task_priority(kind='OUTBOUND',wait_seconds=at-cargo.release_time,queue_length=0,inventory_fraction=len(flow.inventory)/total,unblocks=self._unblocks(flow,cargo),weights=self.priority_weights)
            tasks.append(WaitingTask(cid,score.points,at-cargo.release_time));candidates[cid]=('OUTBOUND',candidate)
            edges.append(FeasibleEdge(self.robot,cid,candidate[1].end_time-at+c.drop_time))
        for port in sorted(flow.inbound_active):
            cid=flow.inbound_active[port]
            if cid is None:continue
            cargo=flow.records[cid]
            if cargo.pending_robot is not None or cargo.pending_inbound_robot is not None:continue
            candidate=self._inbound_candidate(world,cargo,at)
            if candidate is not None and candidate[0]=='NO_STORAGE':
                no_storage.append(cid);continue
            if candidate is None:unresolved=True;continue
            _,_,direct,approach,move,_,_=candidate
            wait=at-cargo.arrival_time
            score=task_priority(kind='OUTBOUND' if direct else 'INBOUND',wait_seconds=wait,queue_length=len(flow.queues[port])+1,inventory_fraction=len(flow.inventory)/total,unblocks=0,weights=self.priority_weights)
            tasks.append(WaitingTask(cid,score.points,wait));candidates[cid]=candidate
            edges.append(FeasibleEdge(self.robot,cid,move.end_time-at+c.drop_time))
        if not edges:
            # Consider a no-storage rejection only when no executable task
            # can first release capacity; mere scanning is not dispatch.
            if no_storage and not unresolved:
                flow.reject_if_no_storage(no_storage[0],at)
                self.runner.schedule_action(at,20,lambda world,time,runner:None)
            return None
        if c.assignment=='nearest':selected=nearest((self.robot,),tuple(Task(t.id,t.priority) for t in tasks),tuple(edges))
        else:selected=fair_hungarian((self.robot,),tuple(tasks),tuple(edges))
        return None if not selected else (selected[0][1],candidates[selected[0][1]])
    def _dispatch(self,world,at,runner):
        if self._charging_step(world,at,runner):return
        if self.robot in runner.members:return
        meter=world.meters[self.robot];flow=world.flow;c=self.config
        carried=next((item for item in flow.records.values() if item.state in ('CARRIED_INBOUND','CARRIED_OUTBOUND')),None)
        if carried is not None:
            if carried.robot!=self.robot or meter.state!='IDLE':raise ValueError('carrier state mismatch')
            self.cargo_id=carried.cargo_id
            if carried.state=='CARRIED_OUTBOUND':
                self.tx.begin_delivery_drop(self.cargo_id,self.robot,at,to_charger_wh=self._charge_budget,waiting_wh=0,charger_reachable=True)
                runner.add(OperationExecution(self.tx,self.cargo_id,self.robot,minimums=self.floors,to_charger_wh=self._charge_budget,waiting_wh=0,charger_reachable=True));return
            if at>=carried.release_time:
                outlet=next(f for f in flow.map.facilities if f.id==carried.outbound_port);size=flow.map.cell_size_meters
                p=world.table.get(self.robot).trajectory.position_at(at);start=(int(p[0]//size),int(p[1]//size))
                allowed=frozenset(f.id for f in flow.map.facilities if (f.row,f.col) in (start,(outlet.row,outlet.col)))
                path=for_task(flow.map,start,(outlet.row,outlet.col),loaded=True,inventory=set(flow.inventory),allowed_facilities=allowed).path()
                if path is not None:
                    move=self._build(path,at);budget=self._charger((outlet.row,outlet.col),move.end_time+c.drop_time)
                    try:self.tx.convert_carried_to_crossdock(self.cargo_id,self.robot,at,trajectory=move,to_charger_wh=budget,waiting_wh=0,charger_reachable=True)
                    except ValueError:pass
                    else:
                        self._charge_budget=budget;runner.add(MotionExecution(world,self.robot,minimums=self.floors));return
            self.tx.begin_storage_drop(self.cargo_id,self.robot,at,to_charger_wh=self._charge_budget,waiting_wh=0,charger_reachable=True)
            runner.add(OperationExecution(self.tx,self.cargo_id,self.robot,minimums=self.floors,to_charger_wh=self._charge_budget,waiting_wh=0,charger_reachable=True));return
        processing=next((item for item in flow.records.values() if item.state=='AT_OUTBOUND'),None)
        if processing is not None:
            self.cargo_id=processing.cargo_id
            self._schedule_wait_charge(at,processing.outbound_started+flow.processing_time,'AT_OUTBOUND');return
        if all(item.state in ('DEPARTED','REJECTED') for item in flow.records.values()):return
        if charge_required(meter.battery,c.charge_low):self._start_charge(world,at,runner);return
        selected=self._select_mixed(world,at)
        if selected is None:
            if all(item.state in ('DEPARTED','REJECTED') for item in flow.records.values()):return
            future=[(item.arrival_time,item.cargo_id,'NOT_ARRIVED') for item in flow.records.values() if item.state=='NOT_ARRIVED' and item.arrival_time>at]
            future.extend((item.release_time,item.cargo_id,'STORED') for item in flow.records.values() if item.state=='STORED' and item.release_time>at)
            if future:
                deadline,self.cargo_id,state=min(future);self._schedule_wait_charge(at,deadline,state);return
            # Any terminal rejection may have queued a same-time admission.
            if runner.engine.next_time==at:return
            key=tuple(sorted((item.cargo_id,item.state,item.reserved_cell,item.cell) for item in flow.records.values()))
            if self._energy_retry_key!=key and meter.battery.soc<c.charge_target-1e-9:
                self._energy_retry_key=key;self._start_charge(world,at,runner);return
            future_inbound=[(item.release_time,item.cargo_id,'AT_INBOUND') for item in flow.records.values() if item.state=='AT_INBOUND' and item.release_time>at]
            if future_inbound:
                deadline,self.cargo_id,state=min(future_inbound);self._schedule_wait_charge(at,deadline,state);return
            raise ValueError('no pending mixed task has a safe route and energy budget')
        self._energy_retry_key=None
        cid,candidate=selected;self.cargo_id=cid;cargo=flow.records[cid]
        if candidate[0]=='OUTBOUND':
            approach,move,charger,task_wh=candidate[1];target=cargo.cell
            origin=((target[0]+.5)*flow.map.cell_size_meters,(target[1]+.5)*flow.map.cell_size_meters)
            current=world.table.get(self.robot).trajectory.position_at(at);self._charge_budget=charger
            if current!=origin:
                empty_wh=trajectory_energy(approach,move_power_w=c.empty_power,idle_power_w=c.idle_power)
                self.tx.plan_empty_trip(self.robot,target,at,to_charger_wh=task_wh-empty_wh+charger,waiting_wh=0,charger_reachable=True)
                self.assignments.append((at,cid,'OUTBOUND'));runner.add(MotionExecution(world,self.robot,minimums=self.floors));return
            self.tx.begin_outbound_lift(cid,self.robot,at,trajectory=Trajectory(move.segments,move.initial,at),to_charger_wh=charger,waiting_wh=0,charger_reachable=True)
        else:
            _,target,direct,approach,move,charger,task_wh=candidate;self._charge_budget=charger
            if not direct and cargo.reserved_cell is None:
                reserved=flow.reserve(cid,at)
                if reserved.cell!=target:raise ValueError('inbound allocation changed before reservation')
            source=next(f for f in flow.map.facilities if f.id==cargo.inbound_port);size=flow.map.cell_size_meters
            origin=((source.row+.5)*size,(source.col+.5)*size);current=world.table.get(self.robot).trajectory.position_at(at)
            if current!=origin:
                empty_wh=trajectory_energy(approach,move_power_w=c.empty_power,idle_power_w=c.idle_power)
                self.tx.plan_empty_trip(self.robot,(source.row,source.col),at,to_charger_wh=task_wh-empty_wh+charger,waiting_wh=0,charger_reachable=True)
                self.assignments.append((at,cid,'CROSSDOCK' if direct else 'INBOUND'));runner.add(MotionExecution(world,self.robot,minimums=self.floors));return
            trajectory=Trajectory(move.segments,move.initial,at)
            if direct:self.tx.begin_crossdock_lift(cid,self.robot,at,trajectory=trajectory,to_charger_wh=charger,waiting_wh=0,charger_reachable=True,allow_unreserved=True)
            else:self.tx.begin_inbound_lift(cid,self.robot,at,trajectory=trajectory,to_charger_wh=charger,waiting_wh=0,charger_reachable=True)
        if not self.assignments or self.assignments[-1][1]!=cid:self.assignments.append((at,cid,'OUTBOUND' if candidate[0]=='OUTBOUND' else ('CROSSDOCK' if candidate[2] else 'INBOUND')))
        runner.add(OperationExecution(self.tx,cid,self.robot,minimums=self.floors,to_charger_wh=self._charge_budget,waiting_wh=0,charger_reachable=True))
