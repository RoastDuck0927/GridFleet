"""Restricted concurrent initial-outbound dispatcher with protected return routes.

Only initial inventory is supported. Charging runs between cargo batches.
Bounded idle-vehicle repositioning can clear some blockers; conservative static
protection can still report STALLED.
"""
from gridfleet.assignment import FeasibleEdge,WaitingTask,SaturatingPrefix,fair_hungarian,fair_nearest
from gridfleet.dstar import for_task
from gridfleet.energy import energy_for,trajectory_energy,charge_required
from gridfleet.reservations import ReservationConflict
from gridfleet.deadlock import ReservationWaitTracker,edge_from_reservation_conflict,find_cycles
from gridfleet.fleet_charging import FleetChargingRunner
from gridfleet.fleet_initial_serial import FleetInitialSerialDispatcher
from gridfleet.initialize import InitializedWorld
from gridfleet.motion import Trajectory
from gridfleet.motion_execution import MotionExecution
from gridfleet.operation_execution import OperationExecution
from gridfleet.occupancy import coverage
from gridfleet.priority import task_priority
from gridfleet.serial_initial_dispatch import SerialInitialDispatcher

class FleetInitialConcurrentDispatcher(FleetInitialSerialDispatcher):
    def __init__(self,initialized,*,allow_inbound=False):
        if not isinstance(initialized,InitializedWorld):raise ValueError('optimized initialized world required')
        low={r for r,m in initialized.clock.meters.items() if charge_required(m.battery,m.config.charge_low)}
        super().__init__(initialized,allow_low_soc=bool(low),allow_inbound=allow_inbound)
        self.claims={};self.protected={};self.task_intervals=[];self.charge_runner=None
        self.preempt_pending=set();self.cancelled_claims=[];self.repositions=[];self.recovery_active=False
        self.auto_preemptions=[];self._auto_preempt_attempts=set();self._auto_preempt_last=None
        self.loaded_wait_pending={};self.loaded_waiting={};self.loaded_holds={};self.empty_holds={};self.loaded_waits=[];self.post_drop_waits=[];self.loaded_wait_rejections=[]
        self.loaded_replan_pending={};self.loaded_replans=[];self.loaded_replan_rejections=[]
        self._reposition_states=set();self._reposition_attempts=0
        self._candidate_conflicts={};self._traffic_tasks=();self._traffic_signature=None;self._traffic_failed_signature=None;self._traffic_defer_until=None;self.traffic_cycles=[]
        self._batch_outbound_charger_routes=None;self._batch_outbound_coverage=None
        self._unlock_cache_key=None;self._unlock_cache={}
        # If an otherwise charged idle vehicle cannot safely wait for the
        # initial charging queue, include it in the queue before time advances.
        if low:
            from gridfleet.motion import MotionProfile
            c=self.config;size=self.clock.flow.map.cell_size_meters
            step=MotionProfile.build(size,c.acceleration,c.deceleration,c.max_speed).duration+c.direction_change_time
            service=2*self.clock.flow.map.rows*self.clock.flow.map.cols*step+c.charge_target*c.battery_capacity_wh/c.charging_power*3600
            while True:
                added=set()
                for robot in self.robots:
                    if robot in low:continue
                    start=self._cell(robot,0);route=self._charger_route(robot,start,0,self._other_occupied(robot,0))
                    if route is None:raise ValueError('idle robot has no safe charger route before fleet charging')
                    floor=max(c.charge_low*c.battery_capacity_wh,c.energy_reserve*c.battery_capacity_wh+route[0]+.001)
                    if self.clock.meters[robot].battery.remaining_wh<floor+energy_for(c.idle_power,service*len(low)):added.add(robot)
                if not added:break
                low.update(added)
        self.charge_pending=set(low);self.charging_active=bool(low);self._watches={};self._watch_versions={};self._recovery_attempted=set()
        # Charging approaches may spend energy below the task-acceptance SOC.
        # Idle/queue providers still impose their stronger phase-specific floors.
        self.runner._base_minimums={r:m.config.energy_reserve*m.battery.capacity_wh for r,m in self.clock.meters.items()}
        try:self.runner.add_floor_provider(self._refresh_idle_energy)
        except ValueError as exc:
            if low or str(exc)!='idle robot has no protected charger route' or not self._clear_idle_blocker():raise
            self.runner.add_floor_provider(self._refresh_idle_energy)
        if low:self.charge_runner=FleetChargingRunner(self.clock,tuple(sorted(low)),runner=self.runner)
        self.traffic_waits=ReservationWaitTracker(self.clock.table,threshold=self.config.deadlock_wait)
        self.traffic_waits.bind_runner(self.runner,self._recover_traffic_cycle)
    @staticmethod
    def _unavailable_outbound_ports(flow):
        # Both outbound and direct cross-dock proposals reject these states
        # before reserving any route. Evaluate once per synchronous batch.
        busy={port for port,cargo_id in flow.outbound_active.items() if cargo_id is not None}
        busy.update(cargo.outbound_port for cargo in flow.records.values()
                    if cargo.pending_delivery_until is not None)
        return busy

    def _unlock_scores_for_state(self,flow):
        # Scores depend only on static map, occupied cells, and stored cargo
        # cells/outlets; release time and robot traffic do not affect them.
        from gridfleet.dstar import _navigation_map_is_immutable
        if not _navigation_map_is_immutable(flow.map):
            self._unlock_cache_key=None;self._unlock_cache={}
            return self._unlock_cache
        stored=tuple((cargo.cargo_id,cargo.cell,cargo.outbound_port)
                     for cargo in flow.records.values() if cargo.state=="STORED")
        key=(flow.map,frozenset(flow.inventory),stored)
        if key!=self._unlock_cache_key:
            self._unlock_cache_key=key;self._unlock_cache={}
        return self._unlock_cache

    def _recovery_robot_order(self,positions,at):
        return self.robots

    def _recovery_target_order(self,robot,start,candidates,positions,at):
        return candidates

    def _reset_alternative_recovery(self):
        pass

    def _clear_idle_blocker(self):
        """Bounded empty-vehicle reposition from a fully idle fleet.

        Every other car must safely wait and have a protected post-move charger
        route; this is not a general deadlock detector or completeness proof.
        """
        from gridfleet.energy import trajectory_energy
        from gridfleet.reservations import ReservationConflict
        c=self.config;world=self.clock;table=world.table;at=world.flow.time;size=world.flow.map.cell_size_meters
        positions={r:self._cell(r,at) for r in self.robots}
        if self._reposition_attempts>=c.max_local_recovery_attempts:return False
        state=tuple(positions[r] for r in self.robots);self._reposition_states.add(state)
        queue_wh=energy_for(c.idle_power,max(0,len(self.robots)-1)*c.charge_target*c.battery_capacity_wh/c.charging_power*3600)
        for robot in self._recovery_robot_order(positions,at):
            start=positions[robot];others={cell for r,cell in positions.items() if r!=robot}
            candidates=sorted(((r,col) for r,row in enumerate(world.flow.map.grid) for col,k in enumerate(row)
                if k in 'AS' and (r,col)!=start and (r,col) not in others and abs(r-start[0])+abs(col-start[1])<=c.initial_avoid_radius),
                key=lambda cell:(abs(cell[0]-start[0])+abs(cell[1]-start[1]),cell))
            candidates=self._recovery_target_order(robot,start,candidates,positions,at)
            for target in candidates[:c.max_local_recovery_attempts]:
                next_state=tuple(target if r==robot else positions[r] for r in self.robots)
                if next_state in self._reposition_states:continue
                allowed=frozenset(f.id for f in world.flow.map.facilities if (f.row,f.col)==start)
                planner=for_task(world.flow.map,start,target,loaded=False,inventory=set(world.flow.inventory),allowed_facilities=allowed)
                planner.update_blocked(add=others);path=planner.path()
                if path is None:continue
                trajectory=self._build(path,at);charge=self._charger_route(robot,target,trajectory.end_time,others)
                if charge is None:continue
                budget=charge[0]+queue_wh+max(0,c.charge_low-c.energy_reserve)*c.battery_capacity_wh
                travel=trajectory_energy(trajectory,move_power_w=c.empty_power,idle_power_w=c.idle_power)
                if not world.meters[robot].battery.can_accept(travel,budget,0,c.energy_reserve,charger_reachable=True):continue
                forbidden={(r,col) for r,row in enumerate(world.flow.map.grid) for col,k in enumerate(row) if k=='X' or (k in 'IOC' and (r,col)!=start)}|others
                try:proposal=table.propose_at_stop(robot,trajectory,at,blocked_cells=forbidden)
                except (ValueError,ReservationConflict):continue
                old=table.get(robot);old_protected=self.protected.get(robot)
                try:
                    plan=table.commit_proposal(proposal,blocked_cells=forbidden)
                    self.protected[robot]=(set(charge[3]),budget)
                    from types import SimpleNamespace
                    self._refresh_idle_energy(world,at,SimpleNamespace(members={robot}))
                except Exception as exc:
                    table._plans[robot]=old;table._pending.pop(id(proposal),None)
                    if old_protected is None:self.protected.pop(robot,None)
                    else:self.protected[robot]=old_protected
                    if isinstance(exc,ValueError):continue
                    raise
                self.paths[robot].append(plan.trajectory);self.repositions.append((at,robot,start,target))
                self._reposition_states.add(next_state);self._reposition_attempts+=1
                self.recovery_active=True;self.runner.add(MotionExecution(world,robot,minimums=self.runner.minimums))
                return True
        return False
    def _auto_preemption_claims(self):
        return {robot:claim[0] for robot,claim in self.claims.items()}

    @staticmethod
    def _preemption_outranks(wait,points,cargo_id,victim_wait,victim_points,victim_id,min_gain):
        task_rank=(0 if wait>=300 else 1,-wait if wait>=300 else 0,-points,cargo_id)
        victim_rank=(0 if victim_wait>=300 else 1,-victim_wait if victim_wait>=300 else 0,-victim_points,victim_id)
        if task_rank>=victim_rank:return False
        aged_advantage=wait>=300 and (victim_wait<300 or wait>victim_wait)
        return aged_advantage or points>=victim_points+min_gain

    def _consider_auto_preemption(self,world,at,runner):
        """Request one bounded empty-claim cancellation for a higher-ranked task."""
        from gridfleet.motion_execution import MotionExecution
        flow=world.flow;c=self.config
        if self._auto_preempt_last is not None and at-self._auto_preempt_last<c.preempt_cooldown:return
        claims={}
        for robot,cid in self._auto_preemption_claims().items():
            member=runner.members.get(robot)
            if (isinstance(member,MotionExecution) and not member.loaded and robot not in self.preempt_pending
                    and robot not in getattr(self,"inbound_preempt_pending",set())):
                claims[robot]=cid
        if not claims:return
        busy_ports=self._unavailable_outbound_ports(flow)
        stored=[item for item in flow.records.values() if item.state=="STORED"]
        components=SerialInitialDispatcher._outbound_components(flow,set(flow.inventory),{item.outbound_port for item in stored})
        unlock=self._unlock_scores_for_state(flow)
        total=sum(row.count("S") for row in flow.map.grid)
        def score(item):
            inbound=item.state=="AT_INBOUND"
            wait=at-(item.arrival_time if inbound else item.release_time)
            kind="OUTBOUND" if not inbound or at>=item.release_time else "INBOUND"
            if inbound:
                queue=len(flow.queues[item.inbound_port])+1;unblocks=0
            else:
                queue=0
                if item.cargo_id not in unlock:
                    unlock[item.cargo_id]=SerialInitialDispatcher._unblocks(self,flow,item,before=components)
                unblocks=unlock[item.cargo_id]
            points=task_priority(kind=kind,wait_seconds=wait,queue_length=queue,
                inventory_fraction=len(flow.inventory)/total,unblocks=unblocks,weights=self.weights).points
            return wait,points
        waiting=[]
        for item in flow.records.values():
            if item.state=="STORED" and item.claimed_outbound_robot is None and item.pending_outbound_robot is None and at>=item.release_time:
                if item.outbound_port in busy_ports or not SerialInitialDispatcher._static_outbound_reachable(flow,item,components):continue
            elif item.state=="AT_INBOUND" and item.claimed_inbound_robot is None and item.pending_inbound_robot is None and item.pending_robot is None:
                if at>=item.release_time and item.outbound_port in busy_ports:continue
            else:continue
            waiting_since=item.arrival_time if item.state=="AT_INBOUND" else item.release_time
            if at-waiting_since<c.preempt_min_wait:continue
            if item.state=="AT_INBOUND":
                if at<item.release_time and item.reserved_cell is None:
                    try:allocation=flow._allocation(item)
                    except ValueError:continue
                    if allocation.cell is None:continue
                elif at>=item.release_time:
                    source=next(f for f in flow.map.facilities if f.id==item.inbound_port)
                    outlet=next(f for f in flow.map.facilities if f.id==item.outbound_port)
                    planner=for_task(flow.map,(source.row,source.col),(outlet.row,outlet.col),loaded=True,
                        inventory=set(flow.inventory),allowed_facilities=frozenset({source.id,outlet.id}))
                    if planner.path() is None:continue
            wait,points=score(item)
            waiting.append((item,wait,points))
        waiting_ids={item.cargo_id for item,_,_ in waiting}
        self._auto_preempt_attempts={key for key in self._auto_preempt_attempts if key[0] in waiting_ids}
        waiting.sort(key=lambda row:(0 if row[1]>=300 else 1,-row[1] if row[1]>=300 else 0,-row[2],row[0].cargo_id))
        for item,wait,points in waiting:
            victims=[]
            for robot,cid in claims.items():
                victim=flow.records[cid]
                victim_wait,victim_points=score(victim)
                if not self._preemption_outranks(wait,points,item.cargo_id,
                                                  victim_wait,victim_points,cid,c.preempt_min_gain):continue
                key=(item.cargo_id,robot,cid)
                if key not in self._auto_preempt_attempts:victims.append((victim_points,victim_wait,robot,cid,key))
            if not victims:continue
            _,_,robot,cid,key=min(victims)
            self.request_claim_preemption(robot,at)
            self._auto_preempt_attempts.add(key);self._auto_preempt_last=at
            self.auto_preemptions.append((at,robot,cid,item.cargo_id))
            return

    def request_claim_preemption(self,robot,at):
        """Request cancellation at the next safe full stop.

        The current segment remains reserved until its full stop. If parking
        or charging cannot be secured there, retain the route and try later stops.
        No cargo operation or loaded task is interrupted.
        """
        if (at!=self.clock.flow.time or at!=self.runner.engine.time or self.runner.engine.status not in ('RUNNING','PAUSED')
                or robot not in self.claims or robot not in self.runner.members or robot in self.preempt_pending):
            raise ValueError('no interruptible empty approach at this time')
        if self.clock.flow.outbound_claims.get(robot)!=self.claims[robot][0]:
            raise ValueError('outbound claim no longer matches the approach')
        self.preempt_pending.add(robot)
        plan=self.clock.table.get(robot);arrival=self.claims[robot][1]
        active=[segment for segment in plan.trajectory.segments if segment.start_time<=at<segment.end_time]
        stops=[segment.end_time for segment in plan.trajectory.segments if at<segment.end_time<arrival]
        if not active and at<arrival and self.clock.meters[robot].state in ("WAIT","IDLE"):stops.insert(0,at)
        for stop in stops:
            # Segment WAIT events precede these callbacks; later MOVE events
            # have lower precedence. Versioning cancels all remaining attempts.
            self.runner.schedule_action(stop,20 if stop==at else 0,
                lambda world,when,runner,r=robot,v=plan.version:self._preempt_at_intermediate_stop(r,when,v,runner),entity=robot,version=plan.version)
    def _preempt_at_intermediate_stop(self,robot,at,version,runner):
        """Cancel only after proving a stationary reservation and charger safety."""
        from copy import deepcopy
        from gridfleet.reservations import ReservationConflict
        if robot not in self.preempt_pending or robot not in self.claims or robot not in runner.members:return
        old=self.clock.table.get(robot)
        if old is None or old.version!=version:return
        cid,arrival,_,_=self.claims[robot]
        if at>=arrival:return
        old_flow=deepcopy(self.clock.flow.__dict__);claim=self.claims[robot]
        protected=self.protected.pop(robot,None);member=runner.members.pop(robot)
        try:
            plan=self.tx.cancel_outbound_claim(cid,robot,at,expected_version=version)
            del self.claims[robot]
            self._refresh_idle_energy(self.clock,at,runner)
        except (ValueError,ReservationConflict):
            self.clock.table._plans[robot]=old
            self.clock.flow.__dict__.clear();self.clock.flow.__dict__.update(old_flow)
            self.claims[robot]=claim;runner.members[robot]=member
            if protected is not None:self.protected[robot]=protected
            return
        except Exception:
            self.clock.table._plans[robot]=old
            self.clock.flow.__dict__.clear();self.clock.flow.__dict__.update(old_flow)
            self.claims[robot]=claim;runner.members[robot]=member
            if protected is not None:self.protected[robot]=protected
            raise
        runner.engine.set_version(robot,plan.version)
        self.preempt_pending.remove(robot)
        original=self.paths[robot][-1]
        self.paths[robot][-1]=Trajectory(tuple(segment for segment in original.segments if segment.end_time<=at),original.initial,original.start_time)
        self.task_intervals=[entry for entry in self.task_intervals if not (entry[0]==cid and entry[1]==robot and entry[3]==arrival)]
        self.cancelled_claims.append((at,robot,cid))
    def request_carried_wait(self,robot,at,duration):
        """Request a bounded wait at the next safe loaded stop.

        Requests during lift or delivery drop take effect only after that
        atomic operation completes. Moving carriers stop at the next stop.
        """
        from math import isfinite
        if (at!=self.clock.flow.time or at!=self.runner.engine.time or self.runner.engine.status not in ("RUNNING","PAUSED")
                or robot in self.loaded_wait_pending or robot in self.loaded_waiting or robot in self.loaded_replan_pending or isinstance(duration,bool) or not isinstance(duration,(int,float))
                or not isfinite(duration) or duration<=0):
            raise ValueError("invalid loaded wait request")
        member=self.runner.members.get(robot);plan=self.clock.table.get(robot);flow=self.clock.flow
        if plan is None or robot not in self.protected:raise ValueError("protected carrier task required")
        if isinstance(member,OperationExecution):
            cargo=flow.records[member.cargo_id]
            if cargo.pending_outbound_robot==robot and cargo.pending_outbound_version==plan.version:
                stop=cargo.pending_outbound_until;post_drop=False
            elif cargo.pending_inbound_robot==robot and cargo.pending_inbound_version==plan.version:
                stop=cargo.pending_inbound_until;post_drop=False
            elif cargo.pending_robot==robot and cargo.pending_plan_version==plan.version:
                stop=cargo.pending_until;post_drop=False
            elif cargo.robot==robot and cargo.pending_delivery_version==plan.version and cargo.pending_delivery_until is not None:
                stop=cargo.pending_delivery_until;post_drop=True
            elif cargo.robot==robot and cargo.pending_drop_version==plan.version and cargo.pending_drop_until is not None:
                stop=cargo.pending_drop_until;post_drop=True
            else:raise ValueError("no protected lift or drop")
        elif isinstance(member,MotionExecution) and member.loaded and robot in flow.carriers:
            active=[segment for segment in plan.trajectory.segments if segment.start_time<=at<segment.end_time]
            if active:stop=active[0].end_time
            elif self.clock.meters[robot].state in ("WAIT","IDLE") and at<plan.trajectory.end_time:stop=at
            else:raise ValueError("no safe remaining stop for the carrier")
            post_drop=False
        else:raise ValueError("active protected carrier motion or operation required")
        version=plan.version
        self.loaded_wait_pending[robot]=(version,stop,float(duration))
        if post_drop:
            self.runner.schedule_action(stop,0,lambda world,when,runner,r=robot,v=version,cid=member.cargo_id:self._apply_post_drop_wait(r,cid,when,v,runner),entity=robot,version=version)
        else:
            self.runner.schedule_action(stop,0,lambda world,when,runner,r=robot,v=version:self._apply_carried_wait(r,when,v,runner),entity=robot,version=version)
    def request_carried_replan(self,robot,at,*,extra_blocked=frozenset()):
        """Request a same-destination replan after a lift or at the next stop."""
        flow=self.clock.flow;runner=self.runner;plan=self.clock.table.get(robot);member=runner.members.get(robot)
        if (at!=flow.time or at!=runner.engine.time or runner.engine.status not in ("RUNNING","PAUSED")
                or robot in self.loaded_replan_pending or robot in self.loaded_wait_pending or robot in self.loaded_waiting
                or robot in self.loaded_holds or plan is None or robot not in self.protected):
            raise ValueError("invalid loaded replan request")
        if (not isinstance(extra_blocked,(set,frozenset)) or any(not isinstance(cell,tuple) or len(cell)!=2
                or any(type(x) is not int for x in cell) or not (0<=cell[0]<flow.map.rows and 0<=cell[1]<flow.map.cols)
                for cell in extra_blocked)):
            raise ValueError("invalid additional blocked cells")
        if isinstance(member,OperationExecution):
            cargo=flow.records[member.cargo_id]
            if cargo.pending_outbound_robot==robot and cargo.pending_outbound_version==plan.version:stop=cargo.pending_outbound_until
            elif cargo.pending_inbound_robot==robot and cargo.pending_inbound_version==plan.version:stop=cargo.pending_inbound_until
            elif cargo.pending_robot==robot and cargo.pending_plan_version==plan.version:stop=cargo.pending_until
            else:raise ValueError("loaded replan requires a protected lift or carrier motion")
        elif isinstance(member,MotionExecution) and member.loaded and robot in flow.carriers:
            active=[segment for segment in plan.trajectory.segments if segment.start_time<=at<segment.end_time]
            if active:stop=active[0].end_time
            elif self.clock.meters[robot].state in ("WAIT","IDLE") and at<plan.trajectory.end_time:stop=at
            else:raise ValueError("no safe remaining stop for loaded replanning")
        else:raise ValueError("loaded replan requires a protected lift or carrier motion")
        if stop>=plan.trajectory.end_time:raise ValueError("no safe remaining stop for loaded replanning")
        version=plan.version;self.loaded_replan_pending[robot]=(version,stop,frozenset(extra_blocked))
        try:runner.schedule_action(stop,0,lambda world,when,shared,r=robot,v=version:self._apply_carried_replan(r,when,v,shared),entity=robot,version=version)
        except Exception:
            del self.loaded_replan_pending[robot]
            raise

    def _apply_carried_replan(self,robot,at,version,runner):
        pending=self.loaded_replan_pending.pop(robot,None)
        if pending is None or pending[:2]!=(version,at):return
        old=self.clock.table.get(robot);member=runner.members.get(robot)
        if old is None or old.version!=version or not isinstance(member,MotionExecution) or not member.loaded:return
        cid=self.clock.flow.carriers.get(robot)
        if cid is None:return
        queue=list(runner.engine._queue);versions=dict(runner.engine.versions)
        meter=self.clock.meters[robot];accounting=meter._accounting_snapshot();state=(meter.state,meter.state_since)
        protected=set().union(*(cells for other,(cells,_) in self.protected.items() if other!=robot)) if self.protected else set()
        try:
            plan=runner.replan_loaded_at_stop(self.tx,robot,at,to_charger_wh=self.protected[robot][1],waiting_wh=0,
                charger_reachable=True,extra_blocked=pending[2]|protected)
            self._refresh_idle_energy(self.clock,at,runner)
        except ValueError as exc:
            self.clock.table._plans[robot]=old;runner.members[robot]=member
            runner.engine._queue[:]=queue;runner.engine.versions.clear();runner.engine.versions.update(versions)
            meter._restore_accounting(accounting);meter.state,meter.state_since=state
            self.loaded_replan_rejections.append((at,robot,str(exc)));return
        except Exception:
            self.clock.table._plans[robot]=old;runner.members[robot]=member
            runner.engine._queue[:]=queue;runner.engine.versions.clear();runner.engine.versions.update(versions)
            meter._restore_accounting(accounting);meter.state,meter.state_since=state
            raise
        original=self.paths[robot][-1]
        self.paths[robot][-1]=Trajectory(tuple(segment for segment in original.segments if segment.end_time<=at),original.initial,original.start_time)
        self.paths[robot].append(plan.trajectory)
        self.task_intervals=[entry[:-1]+(plan.trajectory.end_time,) if entry[0]==cid and entry[1]==robot and entry[-1]==old.trajectory.end_time else entry for entry in self.task_intervals]
        if hasattr(self,"inbound_intervals"):
            self.inbound_intervals=[entry[:-1]+(plan.trajectory.end_time,) if entry[0]==cid and entry[1]==robot and entry[-1]==old.trajectory.end_time else entry for entry in self.inbound_intervals]
        if hasattr(self,"crossdock_conversions"):
            self.crossdock_conversions=[entry[:-1]+(plan.trajectory.end_time,) if entry[1]==robot and entry[2]==cid and entry[-1]==old.trajectory.end_time else entry for entry in self.crossdock_conversions]
        self.loaded_replans.append((at,robot,plan.version))

    def _apply_post_drop_wait(self,robot,cid,at,version,runner):
        pending=self.loaded_wait_pending.pop(robot,None);flow=self.clock.flow;plan=self.clock.table.get(robot)
        if pending is None or pending[:2]!=(version,at):return
        if plan is None or plan.version!=version or robot in runner.members or robot in flow.carriers or flow.records[cid].state not in ("AT_OUTBOUND","STORED"):
            raise ValueError("cargo drop did not finish before the deferred wait")
        meter=self.clock.meters[robot];accounting=meter._accounting_snapshot();state=(meter.state,meter.state_since)
        queue=list(runner.engine._queue);versions=dict(runner.engine.versions)
        try:
            cost=energy_for(self.config.idle_power,pending[2])
            if not meter.battery.can_accept(cost,self.protected[robot][1],0,self.config.energy_reserve,charger_reachable=True):
                raise ValueError("energy budget does not permit post-drop wait")
            meter.transition("WAIT",at);self.empty_holds[robot]=(version,at+pending[2]);self._refresh_idle_energy(self.clock,at,runner)
            def finish(world,when,shared,r=robot,v=version):
                if self.empty_holds.get(r)!=(v,when) or world.table.get(r).version!=v or r in world.flow.carriers:
                    raise ValueError("post-drop wait lost its stationary reservation")
                del self.empty_holds[r];world.meters[r].transition("IDLE",when)
            runner.schedule_action(at+pending[2],0,finish,entity=robot,version=version)
        except ValueError as exc:
            self.empty_holds.pop(robot,None);meter._restore_accounting(accounting);meter.state,meter.state_since=state
            runner.engine._queue[:]=queue;runner.engine.versions.clear();runner.engine.versions.update(versions)
            self.loaded_wait_rejections.append((at,robot,str(exc)));return
        except Exception:
            self.empty_holds.pop(robot,None);meter._restore_accounting(accounting);meter.state,meter.state_since=state
            runner.engine._queue[:]=queue;runner.engine.versions.clear();runner.engine.versions.update(versions)
            raise
        self.post_drop_waits.append((at,robot,pending[2]))

    def _apply_carried_wait(self,robot,at,version,runner):
        pending=self.loaded_wait_pending.pop(robot,None)
        if pending is None or pending[:2]!=(version,at):return
        old=self.clock.table.get(robot);member=runner.members.get(robot)
        if old is None or old.version!=version or not isinstance(member,MotionExecution):return
        queue=list(runner.engine._queue);versions=dict(runner.engine.versions)
        meter=self.clock.meters[robot];accounting=meter._accounting_snapshot();state=(meter.state,meter.state_since)
        at_destination=at>=old.trajectory.end_time
        try:
            if at_destination:
                cargo=self.clock.flow.records[self.clock.flow.carriers[robot]];config=self.config
                point=old.trajectory.position_at(at);size=self.clock.flow.map.cell_size_meters
                if cargo.state=="CARRIED_OUTBOUND":
                    outlet=next(f for f in self.clock.flow.map.facilities if f.id==cargo.outbound_port);target=(outlet.row,outlet.col)
                elif cargo.state=="CARRIED_INBOUND" and cargo.reserved_cell is not None:target=cargo.reserved_cell
                else:raise ValueError("loaded endpoint has no preserved destination")
                if point!=((target[0]+.5)*size,(target[1]+.5)*size):
                    raise ValueError("loaded endpoint does not match cargo destination")
                cost=energy_for(config.idle_power,pending[2])+energy_for(config.lift_drop_power,config.drop_time)
                if not meter.battery.can_accept(cost,self.protected[robot][1],0,config.energy_reserve,charger_reachable=True):
                    raise ValueError("energy budget does not permit destination wait")
                plan=self.clock.table.replace_at_stop(robot,Trajectory((),point,at),at,half_row=old.half_row,half_col=old.half_col)
                del runner.members[robot];runner.engine.set_version(robot,plan.version)
                meter.transition("WAIT",at);self.loaded_holds[robot]=(plan.version,at+pending[2])
                def finish(current,when,shared,r=robot,v=plan.version):
                    if self.loaded_holds.get(r)!=(v,when) or current.table.get(r).version!=v or r not in current.flow.carriers:
                        raise ValueError("loaded destination wait lost ownership or reservation")
                    del self.loaded_holds[r];current.meters[r].transition("IDLE",when)
                runner.schedule_action(at+pending[2],0,finish,entity=robot,version=plan.version)
            else:
                plan=runner.delay_loaded_at_stop(self.tx,robot,at,pending[2],to_charger_wh=self.protected[robot][1],waiting_wh=0,charger_reachable=True)
            self._refresh_idle_energy(self.clock,at,runner)
        except ValueError as exc:
            self.loaded_holds.pop(robot,None)
            meter._restore_accounting(accounting);meter.state,meter.state_since=state
            self.clock.table._plans[robot]=old;runner.members[robot]=member
            runner.engine._queue[:]=queue;runner.engine.versions.clear();runner.engine.versions.update(versions)
            self.loaded_wait_rejections.append((at,robot,str(exc)));return
        except Exception:
            self.loaded_holds.pop(robot,None)
            meter._restore_accounting(accounting);meter.state,meter.state_since=state
            self.clock.table._plans[robot]=old;runner.members[robot]=member
            runner.engine._queue[:]=queue;runner.engine.versions.clear();runner.engine.versions.update(versions)
            raise
        original=self.paths[robot][-1]
        self.paths[robot][-1]=Trajectory(tuple(segment for segment in original.segments if segment.end_time<=at),original.initial,original.start_time)
        if not at_destination:self.paths[robot].append(plan.trajectory)
        cid=self.clock.flow.carriers[robot]
        loaded_end=at+pending[2] if at_destination else plan.trajectory.end_time
        self.task_intervals=[entry[:-1]+(loaded_end,) if entry[0]==cid and entry[1]==robot and entry[-1]==old.trajectory.end_time else entry for entry in self.task_intervals]
        if hasattr(self,"inbound_intervals"):
            self.inbound_intervals=[entry[:-1]+(loaded_end,) if entry[0]==cid and entry[1]==robot and entry[-1]==old.trajectory.end_time else entry for entry in self.inbound_intervals]
        if hasattr(self,"crossdock_conversions"):
            self.crossdock_conversions=[entry[:-1]+(loaded_end,) if entry[1]==robot and entry[2]==cid and entry[-1]==old.trajectory.end_time else entry for entry in self.crossdock_conversions]
        self.loaded_waits.append((at,robot,pending[2]))
        if not at_destination:
            self.loaded_waiting[robot]=(plan.version,at+pending[2])
            def finish_wait(current,when,shared,r=robot,v=plan.version):
                if self.loaded_waiting.get(r)==(v,when):del self.loaded_waiting[r]
            runner.schedule_action(at+pending[2],0,finish_wait,entity=robot,version=plan.version)

    def _position_cell(self,robot,at):
        p=self.clock.table.get(robot).trajectory.position_at(at);size=self.clock.flow.map.cell_size_meters
        return (int(p[0]//size),int(p[1]//size))
    def _other_occupied(self,robot,at):
        # The outbound candidate batch is synchronous and never commits a
        # reservation; its contents cannot change until the batch is cleared.
        cache=getattr(self,"_batch_outbound_occupied",None);key=(robot,at)
        if cache is not None and key in cache:return set(cache[key])
        occupied={item.cell for other in self.robots if other!=robot for item in self.clock.table.get(other).intervals if item.end>at}
        if cache is not None:cache[key]=frozenset(occupied)
        return occupied
    def _charger_route(self,robot,start,at,blocked,*,anchor_blocked=None):
        c=self.config;choices=[];warehouse=self.clock.flow.map
        # The fleet retains the actual map object while these identity-based
        # keys exist. Replacing it invalidates all related path state.
        if getattr(self,"_charge_cache_map",None) is not warehouse:
            cache=getattr(self,"_charge_path_cache",None)
            if cache is not None:cache.clear()
            for name in ("_batch_outbound_anchor_paths","_batch_outbound_dynamic_planners"):
                pending=getattr(self,name,None)
                if pending is not None:pending.clear()
            self._charge_cache_map=warehouse
        for station in warehouse.facilities:
            if station.type!='CHARGING':continue
            goal=(station.row,station.col)
            allowed=frozenset(f.id for f in self.clock.flow.map.facilities if (f.row,f.col) in (start,goal))
            # Spatial paths include the full blocked set in their key.
            # Timed geometry may only be reused for the identical trajectory
            # within one batch; blocked cells and energy remain rechecked.
            from gridfleet.charger_cache import ChargerPathCache
            cache=getattr(self,"_charge_path_cache",None)
            if cache is None:self._charge_path_cache=cache=ChargerPathCache()
            key=(id(warehouse),start,goal,frozenset(blocked))
            if key in cache:
                path=cache[key];cache.move_to_end(key)
            else:
                # A shortest deterministic path remains the same if obstacles
                # are only added away from it. A previously unreachable route
                # also remains unreachable as obstacles are added.
                for cell in blocked:
                    if (not isinstance(cell,tuple) or len(cell)!=2 or any(type(v) is not int for v in cell)
                            or not (0<=cell[0]<self.clock.flow.map.rows and 0<=cell[1]<self.clock.flow.map.cols)):
                        raise ValueError("invalid blocked cell")
                missing=object();path=missing
                for old_key,old_path in cache.candidates(key[:3]):
                    if not old_key[3]<=key[3]:continue
                    if old_path is None or all(cell not in blocked for cell in old_path):
                        path=old_path;break
                anchors=getattr(self,"_batch_outbound_anchor_paths",None)
                if path is missing and anchors is not None and anchor_blocked is not None:
                    anchor=frozenset(anchor_blocked)
                    if not anchor<=key[3]:raise ValueError("charger anchor must be a subset of blocked cells")
                    anchor_key=(id(warehouse),start,goal,anchor)
                    if anchor_key not in anchors:
                        planner=for_task(self.clock.flow.map,start,goal,loaded=False,inventory=set(),allowed_facilities=allowed)
                        planner.update_blocked(add=anchor);anchors[anchor_key]=planner.path()
                    original=anchors[anchor_key]
                    if original is None or all(cell not in blocked for cell in original):path=original
                if path is missing:
                    planners=getattr(self,"_batch_outbound_dynamic_planners",None)
                    planner_key=(id(warehouse),start,goal)
                    if planners is not None and planner_key in planners and planners[planner_key][3]<32:
                        planner,static,previous,updates=planners[planner_key]
                        planner.update_blocked(add=key[3]-previous,remove=(previous-key[3])-static)
                        planners[planner_key]=(planner,static,key[3],updates+1);planners.move_to_end(planner_key)
                    else:
                        planner=for_task(self.clock.flow.map,start,goal,loaded=False,inventory=set(),allowed_facilities=allowed)
                        static=frozenset(planner.blocked);planner.update_blocked(add=blocked)
                        if planners is not None:
                            planners[planner_key]=(planner,static,key[3],0);planners.move_to_end(planner_key)
                            if len(planners)>64:planners.popitem(last=False)
                    path=planner.path()
                cache[key]=path
                if len(cache)>256:cache.popitem(last=False)
            if path is None:continue
            tr=self._build(path,at);wh=trajectory_energy(tr,move_power_w=c.empty_power,idle_power_w=c.idle_power)
            # Only the spatial cell set is reused: a uniform time shift of a
            # canonical path cannot change its swept geometry. Check the newly
            # built trajectory's time ordering separately; abnormal floating
            # point overflow takes the full original coverage path instead.
            # Timed reservations and energy are never reused here.
            from math import isfinite
            geometry=getattr(self,"_batch_outbound_coverage",None)
            key=((tr.initial,tuple((segment.start,segment.end,segment.profile) for segment in tr.segments)),
                 self.clock.flow.map.rows,self.clock.flow.map.cols,self.clock.flow.map.cell_size_meters,
                 c.robot_length/2+c.safety_margin,c.robot_width/2+c.safety_margin,c.time_safety_buffer,
                 c.acceleration,c.deceleration,c.max_speed,c.direction_change_time)
            previous=0.0;valid_times=isfinite(tr.start_time) and tr.start_time>=0
            for segment in tr.segments:
                if not isfinite(segment.start_time) or not isfinite(segment.end_time) or segment.start_time<max(previous,tr.start_time):
                    valid_times=False;break
                previous=segment.end_time
            try:
                if geometry is not None and valid_times and key in geometry:
                    protected=geometry[key];geometry.move_to_end(key)
                else:
                    intervals=coverage(tr,self.clock.flow.map.rows,self.clock.flow.map.cols,cell_size=self.clock.flow.map.cell_size_meters,
                        half_row=key[4],half_col=key[5],time_buffer=key[6])
                    protected=frozenset(item.cell for item in intervals)
                    if geometry is not None and valid_times:
                        geometry[key]=protected
                        if len(geometry)>256:geometry.popitem(last=False)
            except ValueError:continue
            if protected & blocked:continue
            choices.append((wh,station.id,path,protected))
        return None if not choices else min(choices)
    def _remember_candidate_conflict(self,robot,cargo_id,conflict):
        # Persist only the wait-graph diagnostics. Keeping the raised
        # exception itself would retain its traceback, candidate trajectory,
        # planners and world frames for every conflicting candidate.
        self._candidate_conflicts[(robot,cargo_id)]=ReservationConflict(
            str(conflict),cell=conflict.cell,holder=conflict.holder,
            expected_release=conflict.expected_release,holder_version=conflict.holder_version,
            requester_version=conflict.requester_version)

    def _outbound_eligible_robots(self,flow,free,at,ports):
        """Find a conservative robot upper bound using mandatory charger checks."""
        exits={f.id:(f.row,f.col) for f in flow.map.facilities if f.id in ports}
        result={}
        for port,goal in sorted(exits.items()):
            eligible=[]
            for robot in free:
                blocked=self._other_occupied(robot,at)
                key=(robot,goal,at,frozenset(blocked))
                if key not in self._batch_outbound_charger_routes:
                    self._batch_outbound_charger_routes[key]=self._charger_route(robot,goal,at,blocked)
                if self._batch_outbound_charger_routes[key] is not None:eligible.append(robot)
            result[port]=tuple(eligible)
        return result

    def _outbound_robot_reachability(self,flow,outbound_robots):
        """Build conservative loaded components under each robot's protected routes."""
        goals={f.id:(f.row,f.col) for f in flow.map.facilities if f.type=="OUTBOUND"}
        inventory=set(flow.inventory);result={};shared={}
        for port,robots in outbound_robots.items():
            for robot in robots:
                avoid=frozenset().union(*(entry[0] for other,entry in self.protected.items() if other!=robot))
                key=(port,avoid)
                if key not in shared:
                    blocked=inventory|set(avoid)
                    shared[key]=(set() if goals[port] in blocked else
                        SerialInitialDispatcher._outbound_components(flow,blocked,{port})[port])
                result[(robot,port)]=(shared[key],avoid)
        return result

    def _outbound_empty_components(self,flow,outbound_robots,at):
        """Necessary empty-approach reachability under other charger protection."""
        from collections import deque
        components={}
        for robot in sorted({robot for robots in outbound_robots.values() for robot in robots}):
            start=self._position_cell(robot,at)
            avoid=set().union(*(entry[0] for other,entry in self.protected.items() if other!=robot)) if self.protected else set()
            if start in avoid:components[robot]=set();continue
            reached={start};queue=deque((start,))
            while queue:
                cell=queue.popleft()
                for neighbor in flow.map.neighbors(*cell):
                    if (neighbor not in reached and neighbor not in avoid
                            and flow.map.grid[neighbor[0]][neighbor[1]] in 'SA'):
                        reached.add(neighbor);queue.append(neighbor)
            components[robot]=reached
        return components

    def _filter_outbound_robots(self,flow,ready,outbound_robots,components,at):
        empty=self._outbound_empty_components(flow,outbound_robots,at)
        by_port={port:[cargo for cargo in ready if cargo.outbound_port==port] for port in outbound_robots}
        return {port:tuple(robot for robot in robots if any(cargo.cell in empty[robot]
                    and self._robot_outbound_reachable(flow,cargo,robot,components) for cargo in by_port[port]))
                for port,robots in outbound_robots.items()},empty

    @staticmethod
    def _robot_outbound_reachable(flow,cargo,robot,components):
        if components is None:return True
        reachable,avoid=components[(robot,cargo.outbound_port)]
        return cargo.cell not in avoid and any(cell in reachable for cell in flow.map.neighbors(*cargo.cell))

    def _some_idle_cannot_reach_charger(self,flow,proposal_cells,starts):
        from gridfleet.charger_reachability import some_idle_cannot_reach_charger
        return some_idle_cannot_reach_charger(flow.map,proposal_cells,starts)

    def _offer(self,robot,cargo,at):
        flow=self.clock.flow;c=self.config;outlet=next(f for f in flow.map.facilities if f.id==cargo.outbound_port)
        goal=(outlet.row,outlet.col);blocked=self._other_occupied(robot,at)
        # Each candidate in this synchronous batch sees the same reservations.
        # Reuse only an exact robot, time, goal and blocked-cell match; the
        # accepted trip still undergoes all transaction and energy checks.
        cache=self._batch_outbound_charger_routes
        key=(robot,goal,at,frozenset(blocked))
        if cache is not None and key in cache:route=cache[key]
        else:
            route=self._charger_route(robot,goal,at,blocked)
            if cache is not None:cache[key]=route
        if route is None:return None
        charge_wh,station,path,protected_cells=route
        # A conservative full-target charging wait for each other vehicle.
        queue_wh=energy_for(c.idle_power,max(0,len(self.robots)-1)*c.charge_target*c.battery_capacity_wh/c.charging_power*3600)
        extra_reserve=max(0,c.charge_low-c.energy_reserve)*c.battery_capacity_wh
        budget=charge_wh+queue_wh+extra_reserve
        avoid=set().union(*(entry[0] for other,entry in self.protected.items() if other!=robot)) if self.protected else set()
        try:proposal,arrival,pickup,bound=self.tx.propose_outbound_trip(cargo.cargo_id,robot,at,to_charger_wh=budget,waiting_wh=0,charger_reachable=True,extra_blocked=avoid)
        except ReservationConflict as exc:
            if exc.holder is not None:self._remember_candidate_conflict(robot,cargo.cargo_id,exc)
            return None
        except ValueError:return None
        # Other currently idle robots must be able to wait through this task
        # and still reach a charger while avoiding this entire reserved route.
        occupied_by_proposal={item.cell for item in proposal.intervals if item.end>at}
        finish=proposal.trajectory.end_time+c.drop_time+self.clock.flow.processing_time
        others=[other for other in self.robots if other!=robot and other not in self.runner.members
                and other not in self.claims and other not in flow.carriers and other not in flow.busy_robots]
        starts={other:self._position_cell(other,at) for other in others}
        bases={other:self._other_occupied(other,at) for other in others}
        common=set.intersection(*bases.values()) if bases else set()
        if self._some_idle_cannot_reach_charger(flow,occupied_by_proposal|common,starts.values()):return None
        for other in others:
            start=starts[other]
            anchor_blocked=bases[other]
            anchor_blocked.discard(start)
            other_blocked=anchor_blocked|occupied_by_proposal
            other_blocked.discard(start)
            if getattr(self,"_batch_outbound_anchor_paths",None) is not None:
                safe=self._charger_route(other,start,finish,other_blocked,anchor_blocked=anchor_blocked)
            else:safe=self._charger_route(other,start,finish,other_blocked)
            if safe is None:return None
            other_wh=safe[0]+queue_wh
            required=max(self.floors[other],c.energy_reserve*c.battery_capacity_wh+other_wh)
            if self.clock.meters[other].battery.remaining_wh<required+energy_for(c.idle_power,finish-at):return None
        return proposal,arrival,pickup,budget,set(protected_cells),bound
    def _refresh_idle_energy(self,world,at,runner):
        c=self.config;floors={}
        queue_wh=energy_for(c.idle_power,max(0,len(self.robots)-1)*c.charge_target*c.battery_capacity_wh/c.charging_power*3600)
        for robot in self.robots:
            if self.charging_active:
                if self.charge_runner is None or (robot in self.charge_pending and self.charge_runner.phase[robot]!='DONE'):continue
                start=self._cell(robot,at);blocked_by_robot={};size=world.flow.map.cell_size_meters
                stations={s.cell for s in self.charge_runner.coordinator.stations.values()}
                for other in self.robots:
                    if other==robot:continue
                    plan=world.table.get(other);p=plan.trajectory.position_at(at)
                    cell=(int(p[0]//size),int(p[1]//size))
                    if abs(plan.trajectory.velocity_at(at))<=1e-10 and cell not in stations:blocked_by_robot[other]=cell
                blocked=set(blocked_by_robot.values());route=self._charger_route(robot,start,at,blocked);delay=0
                if route is None:
                    from gridfleet.charging_clearance import verified_granted_approaches
                    active=verified_granted_approaches(world,runner,self.charge_runner.coordinator.stations,at)
                    moving=set(blocked_by_robot)&set(active)
                    if not moving:raise ValueError('charged idle robot has no safe charger route')
                    route=self._charger_route(robot,start,at,{cell for other,cell in blocked_by_robot.items() if other not in moving})
                    if route is None:raise ValueError('charged idle robot has no safe charger route')
                    delay=max(active[other][1]-at for other in moving)
                remaining=sum(self.charge_runner.phase[r]!='DONE' for r in self.charge_pending)
                from gridfleet.motion import MotionProfile
                step=MotionProfile.build(size,c.acceleration,c.deceleration,c.max_speed).duration+c.direction_change_time
                wait=delay+remaining*(2*world.flow.map.rows*world.flow.map.cols*step+c.charge_target*c.battery_capacity_wh/c.charging_power*3600)
                floor=max(c.charge_low*c.battery_capacity_wh,c.energy_reserve*c.battery_capacity_wh+route[0]+queue_wh)
                if world.meters[robot].battery.remaining_wh<floor+energy_for(c.idle_power,wait):
                    raise ValueError('charged idle robot cannot safely wait for the fleet')
                floors[robot]=floor+energy_for(c.idle_power,delay);continue
            if robot in runner.members or robot in self.claims or robot in world.flow.carriers or robot in world.flow.busy_robots or robot in world.flow.outbound_claims or robot in world.flow.inbound_claims or robot in world.flow.charging_robots or robot in world.flow.charging_requests:continue
            start=self._cell(robot,at);blocked=set();wait_until=self.empty_holds.get(robot,(0,at))[1]
            for other in self.robots:
                if other==robot:continue
                plan=world.table.get(other);size=world.flow.map.cell_size_meters
                endpoint=plan.trajectory.position_at(max(at,plan.trajectory.end_time))
                blocked.add((int(endpoint[0]//size),int(endpoint[1]//size)))
                if other in runner.members or other in self.claims or other in world.flow.carriers or other in world.flow.busy_robots or other in self.empty_holds:
                    wait_until=max(wait_until,plan.trajectory.end_time+c.drop_time+world.flow.processing_time,self.loaded_holds.get(other,(0,at))[1]+c.drop_time+world.flow.processing_time,self.empty_holds.get(other,(0,at))[1])
            for cargo in world.flow.records.values():
                if cargo.state=='AT_OUTBOUND':wait_until=max(wait_until,cargo.outbound_started+world.flow.processing_time)
            route=self._charger_route(robot,start,at,blocked)
            if route is None:raise ValueError('idle robot has no protected charger route')
            floor=max(c.charge_low*c.battery_capacity_wh,c.energy_reserve*c.battery_capacity_wh+route[0]+queue_wh)
            waiting=energy_for(c.idle_power,max(0,wait_until-at))
            if world.meters[robot].battery.remaining_wh<floor+waiting:
                raise ValueError('idle robot cannot safely wait and reach a charger')
            floors[robot]=floor
        return floors
    def _expand_charging_set(self,at):
        # Idle vehicles that cannot wait through the full charging queue must
        # enter it as well; otherwise a safe first charge can strand them.
        from gridfleet.motion import MotionProfile
        c=self.config;size=self.clock.flow.map.cell_size_meters
        step=MotionProfile.build(size,c.acceleration,c.deceleration,c.max_speed).duration+c.direction_change_time
        service=2*self.clock.flow.map.rows*self.clock.flow.map.cols*step+c.charge_target*c.battery_capacity_wh/c.charging_power*3600
        queue_wh=energy_for(c.idle_power,max(0,len(self.robots)-1)*c.charge_target*c.battery_capacity_wh/c.charging_power*3600)
        while True:
            added=set()
            for robot in self.robots:
                if robot in self.charge_pending:continue
                route=self._charger_route(robot,self._cell(robot,at),at,self._other_occupied(robot,at))
                if route is None:raise ValueError('idle robot has no safe charger route before fleet charging')
                floor=max(c.charge_low*c.battery_capacity_wh,c.energy_reserve*c.battery_capacity_wh+route[0]+queue_wh)
                if self.clock.meters[robot].battery.remaining_wh<floor+energy_for(c.idle_power,service*len(self.charge_pending)):
                    added.add(robot)
            if not added:return
            self.charge_pending.update(added)
    def _clear_watches(self,runner):
        for robot in tuple(self._watches):
            version=self._watch_versions.get(robot,0)+1;self._watch_versions[robot]=version
            runner.engine.set_version('fleet-energy:'+robot,version)
        self._watches.clear()
    def _watch_energy(self,world,at,runner):
        floors=self._refresh_idle_energy(world,at,runner);c=self.config
        for robot in self.robots:
            if robot not in floors:
                if robot in self._watches:
                    version=self._watch_versions.get(robot,0)+1;self._watch_versions[robot]=version
                    runner.engine.set_version('fleet-energy:'+robot,version);del self._watches[robot]
                continue
            # Leave an extra margin for discrete scheduling and charger approach.
            meter=world.meters[robot];margin=max(.01,meter.battery.capacity_wh*.002)
            if c.idle_power<=0:continue
            wait_until=at
            for other in self.robots:
                if other!=robot and (other in runner.members or other in self.claims or other in world.flow.carriers or other in world.flow.busy_robots):
                    wait_until=max(wait_until,world.table.get(other).trajectory.end_time+c.drop_time+world.flow.processing_time,self.loaded_holds.get(other,(0,at))[1]+c.drop_time+world.flow.processing_time,self.empty_holds.get(other,(0,at))[1])
            for cargo in world.flow.records.values():
                if cargo.state=='AT_OUTBOUND':wait_until=max(wait_until,cargo.outbound_started+world.flow.processing_time)
            wait_energy=energy_for(c.idle_power,max(0,wait_until-at))
            deadline=at+max(0,(meter.battery.remaining_wh-floors[robot]-wait_energy-margin)*3600/c.idle_power)
            if robot in self._watches and self._watches[robot]<=deadline+1e-8:continue
            version=self._watch_versions.get(robot,0)+1;self._watch_versions[robot]=version
            key='fleet-energy:'+robot;runner.engine.set_version(key,version);self._watches[robot]=deadline
            def request(current,when,shared,r=robot):
                self._watches.pop(r,None)
                if r not in shared.members and r not in self.claims and r not in current.flow.carriers and r not in current.flow.busy_robots:
                    self.charge_pending.add(r)
            runner.schedule_action(deadline,20,request,entity=key,version=version)
    def _additional_offers(self,world,at,free):
        return (),(),{}

    def _clear_traffic_waits(self):
        for edge in self.traffic_waits.edges():self.traffic_waits.clear(edge.waiter)
        self._traffic_signature=None

    def _track_traffic_intents(self,at,tasks):
        ranks={task.id:(0 if task.wait_seconds>=300 else 1,
            -task.wait_seconds if task.wait_seconds>=300 else 0,-task.priority,task.id) for task in tasks}
        chosen=[];used_robots=set();used_tasks=set()
        entries=sorted(self._candidate_conflicts.items(),key=lambda item:(ranks.get(item[0][1],(2,0,0,item[0][1])),item[0][0]))
        for (robot,cid),conflict in entries:
            if robot in used_robots or cid in used_tasks or cid not in ranks:continue
            try:edge=edge_from_reservation_conflict(robot,conflict,since=at)
            except ValueError:continue
            chosen.append((robot,cid,conflict,edge));used_robots.add(robot);used_tasks.add(cid)
        cycles=find_cycles(tuple(item[3] for item in chosen),now=at,threshold=0)
        if not cycles:
            self._clear_traffic_waits();self._traffic_failed_signature=None;self._traffic_defer_until=None;return
        members={robot for cycle in cycles for robot in cycle}
        selected=[item for item in chosen if item[0] in members and item[3].holder in members]
        signature=tuple((r,cid,e.holder,e.holder_version,e.requester_version,e.cell) for r,cid,e,_ in selected)
        if signature==self._traffic_failed_signature:
            if self._traffic_defer_until is None or at<self._traffic_defer_until:return
            self._traffic_failed_signature=None;self._traffic_defer_until=None
        current={edge.waiter for edge in self.traffic_waits.edges()}
        for robot in current-{item[0] for item in selected}:self.traffic_waits.clear(robot)
        self._traffic_signature=signature
        for robot,cid,conflict,_ in selected:self.traffic_waits.observe(robot,conflict,at=at,request_id=cid)

    def _recover_traffic_cycle(self,world,at,runner,cycles):
        flow=world.flow;signature=self._traffic_signature
        future=[event.time for event in runner.engine._queue if event.time>at
                and (event.version is None or runner.engine.versions.get(event.entity)==event.version)
                and not (event.kind=="WORLD_ACTION" and isinstance(event.entity,str)
                         and (event.entity.startswith("deadlock-wait:") or event.entity.startswith("fleet-energy:")))]
        if future:
            self._traffic_failed_signature=signature;self._traffic_defer_until=min(future)
            self.traffic_cycles.append((at,cycles,"deferred until future event"));self._clear_traffic_waits();return
        busy=runner.members or self.claims or flow.inbound_claims or flow.carriers or flow.busy_robots or self.charging_active or self.empty_holds or any(c.state=='AT_OUTBOUND' for c in flow.records.values())
        if busy:
            self.traffic_cycles.append((at,cycles,'deferred'));self._clear_traffic_waits();return
        if self._clear_idle_blocker():
            self.traffic_cycles.append((at,cycles,'safe yield scheduled'));self._traffic_failed_signature=None
        else:
            self.traffic_cycles.append((at,cycles,'bounded yield unavailable'));self._traffic_failed_signature=signature;self._traffic_defer_until=None
        self._clear_traffic_waits()

    def _on_no_task_edges(self,world,at,runner):
        self._track_traffic_intents(at,self._traffic_tasks)
        return False

    def _commit_additional_offer(self,world,at,runner,robot,cid,offer):
        raise ValueError("unsupported additional fleet task")

    def _start_ready_outbound(self,world,at,runner):
        flow=world.flow
        # Finished approaches become actual protected lifts, only after the
        # real robot is at the claimed source and stock is still present.
        for robot in tuple(sorted(self.claims)):
            if robot in runner.members:continue
            cid,arrival,pickup,budget=self.claims[robot];cargo=flow.records[cid]
            plan=world.table.get(robot)
            if cargo.claimed_outbound_robot!=robot or plan is None:raise ValueError('claimed task lost its reservation')
            if at<arrival:continue
            if robot in self.preempt_pending:
                from gridfleet.reservations import ReservationConflict
                self.preempt_pending.remove(robot)
                try:self.tx.cancel_outbound_claim(cid,robot,at,expected_version=plan.version)
                except ReservationConflict:pass  # Preserve the original trip if a stationary reservation is unsafe.
                else:
                    del self.claims[robot];self.protected.pop(robot,None)
                    original=self.paths[robot][-1]
                    self.paths[robot][-1]=Trajectory(tuple(segment for segment in original.segments if segment.end_time<=arrival),original.initial,original.start_time)
                    self.task_intervals=[entry for entry in self.task_intervals if not (entry[0]==cid and entry[1]==robot and entry[3]==arrival)]
                    self.cancelled_claims.append((at,robot,cid));continue
            remaining=tuple(s for s in plan.trajectory.segments if s.start_time>=pickup)
            future=Trajectory(remaining,plan.trajectory.position_at(at),at)
            self.tx.begin_outbound_lift(cid,robot,at,trajectory=future,to_charger_wh=budget,waiting_wh=0,charger_reachable=True)
            del self.claims[robot]
            runner.add(OperationExecution(self.tx,cid,robot,minimums=runner.minimums,to_charger_wh=budget,waiting_wh=0,charger_reachable=True))
        # A carrier may unload independently at its own available port.
        for cargo in sorted(flow.records.values(),key=lambda item:item.cargo_id):
            if cargo.state!='CARRIED_OUTBOUND' or cargo.robot in runner.members or cargo.robot in self.loaded_holds:continue
            robot=cargo.robot;budget=self.protected[robot][1]
            self.tx.begin_delivery_drop(cargo.cargo_id,robot,at,to_charger_wh=budget,waiting_wh=0,charger_reachable=True)
            runner.add(OperationExecution(self.tx,cargo.cargo_id,robot,minimums=runner.minimums,to_charger_wh=budget,waiting_wh=0,charger_reachable=True))

    def _dispatch(self,world,at,runner):
        flow=world.flow;c=self.config
        for robot,(version,_,_) in tuple(self.loaded_wait_pending.items()):
            plan=world.table.get(robot)
            cargo=flow.records.get(flow.busy_robots.get(robot))
            lifting=cargo is not None and (cargo.pending_outbound_robot==robot or cargo.pending_inbound_robot==robot or cargo.pending_robot==robot)
            if plan is None or plan.version!=version or (robot not in flow.carriers and not lifting):
                del self.loaded_wait_pending[robot]
        for robot,(version,_,_) in tuple(self.loaded_replan_pending.items()):
            plan=world.table.get(robot);cargo=flow.records.get(flow.busy_robots.get(robot))
            lifting=cargo is not None and (cargo.pending_outbound_robot==robot or cargo.pending_inbound_robot==robot or cargo.pending_robot==robot)
            if plan is None or plan.version!=version or (robot not in flow.carriers and not lifting):
                del self.loaded_replan_pending[robot]
        for robot,(version,_) in tuple(self.loaded_waiting.items()):
            plan=world.table.get(robot)
            if plan is None or plan.version!=version or robot not in flow.carriers:del self.loaded_waiting[robot]
        if self.recovery_active:
            if runner.members:return
            self.recovery_active=False
        if self.charging_active:
            if any(self.charge_runner.phase[r]!='DONE' for r in self.charge_pending):return
            self.charge_pending.clear();self.charging_active=False
        self._start_ready_outbound(world,at,runner)
        remaining=[item for item in flow.records.values() if item.state not in ('DEPARTED','REJECTED')]
        if remaining and not self.charge_pending:self._watch_energy(world,at,runner)
        if self.charge_pending:
            # Drain committed cargo work before moving vehicles to a charger.
            if runner.members or self.claims or flow.carriers or flow.busy_robots or self.empty_holds or any(item.state=='AT_OUTBOUND' for item in remaining):return
            self._expand_charging_set(at);self._clear_watches(runner)
            jobs=tuple(sorted(self.charge_pending));self.charging_active=True
            if self.charge_runner is None:self.charge_runner=FleetChargingRunner(world,jobs,runner=runner)
            else:self.charge_runner.add_robots(jobs,at)
            return
        if not remaining:self._clear_watches(runner)
        while True:
            free=tuple(r for r in self.robots if r not in runner.members and r not in self.claims and r not in flow.carriers and r not in flow.busy_robots and r not in flow.charging_robots and r not in flow.outbound_claims and r not in flow.inbound_claims and r not in self.empty_holds)
            ready=[x for x in flow.records.values() if x.state=='STORED' and x.claimed_outbound_robot is None and x.pending_outbound_robot is None and at>=x.release_time]
            if not free:
                self._consider_auto_preemption(world,at,runner)
                self._clear_traffic_waits();break
            self._candidate_conflicts={}
            total=sum(row.count('S') for row in flow.map.grid);tasks=[];edges=[]
            components=SerialInitialDispatcher._outbound_components(flow,set(flow.inventory),{cargo.outbound_port for cargo in flow.records.values() if cargo.state=="STORED"})
            unlock_scores=self._unlock_scores_for_state(flow)
            busy_outbound=self._unavailable_outbound_ports(flow)
            ready_by_id={cargo.cargo_id:cargo for cargo in ready}
            for cargo in ready:
                if cargo.cargo_id not in unlock_scores:
                    unlock_scores[cargo.cargo_id]=SerialInitialDispatcher._unblocks(self,flow,cargo,before=components)
                score=task_priority(kind='OUTBOUND',wait_seconds=at-cargo.release_time,queue_length=0,
                    inventory_fraction=len(flow.inventory)/total,unblocks=unlock_scores[cargo.cargo_id],weights=self.weights)
                tasks.append(WaitingTask(cargo.cargo_id,score.points,at-cargo.release_time))
            # Inbound preflight is read-only; retain its already verified edges
            # and visit all task types in the same fair rank used by matching.
            more_tasks,more_edges,more_offers=self._additional_offers(world,at,free)
            tasks.extend(more_tasks);self._traffic_tasks=tuple(tasks)
            inbound_edges={}
            for edge in more_edges:inbound_edges.setdefault(edge.task,[]).append(edge)
            ordered=sorted(tasks,key=lambda task:(0 if task.wait_seconds>=300 else 1,
                -task.wait_seconds if task.wait_seconds>=300 else 0,-task.priority,task.id))
            from collections import OrderedDict
            self._batch_outbound_charger_routes={};self._batch_outbound_coverage=OrderedDict();self._batch_outbound_anchor_paths={};self._batch_outbound_occupied={};self._batch_outbound_dynamic_planners=OrderedDict()
            try:
                with self.tx.preflight_path_batch():
                    # A candidate cannot pass _offer unless this exact robot,
                    # exit and blocked-set charger route exists. Inbound edges
                    # were already preflighted above.
                    ports={cargo.outbound_port for cargo in ready
                           if cargo.outbound_port not in busy_outbound
                           and SerialInitialDispatcher._static_outbound_reachable(flow,cargo,components)}
                    outbound_robots=self._outbound_eligible_robots(flow,free,at,ports)
                    robot_components=self._outbound_robot_reachability(flow,outbound_robots)
                    outbound_robots,empty_components=self._filter_outbound_robots(flow,ready,outbound_robots,robot_components,at)
                    possible=set(edge.robot for edge in more_edges)
                    possible.update(robot for robots in outbound_robots.values() for robot in robots)
                    prefix=SaturatingPrefix(possible)
                    for task in ordered:
                        cargo=ready_by_id.get(task.id);current=[]
                        if cargo is None:
                            current=inbound_edges.get(task.id,[])
                        elif cargo.outbound_port not in busy_outbound and SerialInitialDispatcher._static_outbound_reachable(flow,cargo,components):
                            for robot in outbound_robots.get(cargo.outbound_port,()):
                                if (cargo.cell not in empty_components[robot]
                                        or not self._robot_outbound_reachable(flow,cargo,robot,robot_components)):continue
                                offer=self._offer(robot,cargo,at)
                                if offer is not None:
                                    current.append(FeasibleEdge(robot,cargo.cargo_id,offer[0].trajectory.end_time-at+c.drop_time))
                        edges.extend(current);prefix.add(task.id,(edge.robot for edge in current))
                        if prefix.saturated:
                            if c.assignment=='hungarian' or len(fair_nearest(free,tuple(tasks),tuple(edges)))==len(possible):
                                break
            finally:self._batch_outbound_charger_routes=None;self._batch_outbound_coverage=None;self._batch_outbound_anchor_paths=None;self._batch_outbound_occupied=None;self._batch_outbound_dynamic_planners=None
            if not edges:
                if self._on_no_task_edges(world,at,runner):continue
                break
            self._clear_traffic_waits();self._traffic_failed_signature=None;self._traffic_defer_until=None
            if c.assignment=='nearest':matching=fair_nearest(free,tuple(tasks),tuple(edges))
            else:matching=fair_hungarian(free,tuple(tasks),tuple(edges))
            scores={t.id:(t.wait_seconds,t.priority) for t in tasks}
            robot,cid=min(matching,key=lambda pair:(0 if scores[pair[1]][0]>=300 else 1,
                -scores[pair[1]][0] if scores[pair[1]][0]>=300 else 0,-scores[pair[1]][1],pair[1],pair[0]))
            if (robot,cid) in more_offers:
                self._commit_additional_offer(world,at,runner,robot,cid,more_offers[(robot,cid)])
                continue
            # The batch stores only feasible edge costs. Rebuild the chosen
            # proposal against the unchanged world before atomic commitment,
            # instead of retaining every candidate trajectory in memory.
            selected=self._offer(robot,flow.records[cid],at)
            if selected is None:raise ValueError("selected outbound offer failed revalidation")
            proposal,arrival,pickup,budget,protected,bound=selected
            plan=self.tx.commit_outbound_trip(proposal,at)
            self.claims[robot]=(cid,arrival,pickup,budget);self.protected[robot]=(protected,budget)
            self.assignments.append((at,robot,cid));self.paths[robot].append(plan.trajectory);self._recovery_attempted.clear();self._reposition_states.clear();self._reposition_attempts=0
            self._reset_alternative_recovery()
            self.task_intervals.append((cid,robot,at,arrival,pickup,plan.trajectory.end_time))
            runner.add(MotionExecution(world,robot,minimums=runner.minimums,end_at=arrival))
        remaining=[item for item in flow.records.values() if item.state not in ('DEPARTED','REJECTED')]
        if remaining and not runner.members and not self.claims and not any(item.state=='AT_OUTBOUND' for item in remaining):
            # Future arrivals/releases must still be processed, but a stream of
            # future events must not postpone bounded safe clearance forever.
            # Retry only at an existing event after a real task has aged; no
            # artificial timer, optimistic energy budget, or early stall.
            if (self._traffic_tasks and max(task.wait_seconds for task in self._traffic_tasks)>=300
                    and not flow.inbound_claims and not flow.carriers and not flow.busy_robots
                    and not self.empty_holds and not self.charging_active):
                if self._clear_idle_blocker():return
            future=[item.release_time for item in remaining if item.state=='STORED' and item.release_time>at]
            if future:
                if not self._watches or min(self._watches.values())>=min(future):self._check_safe_wait(at,min(future))
                return
            if runner.engine.next_time==at:return
            # Future non-watch events may change availability; retain the
            # energy watches and wait rather than declaring early stagnation.
            watch_keys={'fleet-energy:'+r for r in self._watch_versions}
            if any((event.version is None or runner.engine.versions.get(event.entity)==event.version)
                   and not (event.kind=='WORLD_ACTION' and event.entity in watch_keys)
                   for event in runner.engine._queue):return
            # No task edge may be energy-feasible even before the low-SOC
            # threshold. Try charging each idle candidate once per progress
            # epoch; this is not evidence that energy was the only blocker.
            candidates={r for r in self.robots if r not in self._recovery_attempted
                        and world.meters[r].battery.soc<c.charge_target-.001}
            if candidates:
                self._recovery_attempted.update(candidates);self.charge_pending.update(candidates)
                runner.schedule_action(at,20,lambda current,when,shared:None);return
            if self._clear_idle_blocker():return
            self._clear_watches(runner)
            runner.engine.stall('no safe concurrent task; bounded charging and blocker recovery exhausted')
