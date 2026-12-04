"""Restricted automatic fleet integration for optimized inbound and outbound.

Storage and released cross-dock tasks use real atomic claims. General mixed
traffic recovery and general in-transit replanning remain incomplete; this is not
complete M4 dispatch.
"""
from gridfleet.assignment import FeasibleEdge,WaitingTask
from gridfleet.energy import energy_for
from gridfleet.flow import StorageDropBlocked
from gridfleet.dstar import for_task
from gridfleet.reservations import ReservationConflict
from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
from gridfleet.motion import Trajectory
from gridfleet.motion_execution import MotionExecution
from gridfleet.operation_execution import OperationExecution
from gridfleet.priority import task_priority


class FleetMixedConcurrentDispatcher(FleetInitialConcurrentDispatcher):
    def __init__(self,initialized):
        self.inbound_jobs={};self.inbound_assignments=[];self.crossdock_assignments=[];self.inbound_intervals=[]
        self.inbound_preempt_pending=set();self.cancelled_inbound_claims=[]
        self.conversion_pending={};self.conversion_attempted=set();self.conversion_counts={};self.crossdock_conversions=[]
        self.storage_retargets=[];self.auto_storage_retarget_attempts={}
        self._alternative_recovery_active=False;self._alternative_recovery_tried=False;self._fallback_base_config=None
        from collections import OrderedDict
        self._preflight_allocations=OrderedDict();self._batch_inbound_charger_routes=None
        super().__init__(initialized,allow_inbound=True)
        self.runner.add_floor_provider(self._refresh_carrier_energy)

    def _charger_route(self,robot,start,at,blocked,**kwargs):
        # During the bounded fallback, prefer a real, fully checked return
        # route that leaves released stored cargo accessible to the fleet.
        # If no such route exists, retain the original conservative search.
        if self._fallback_base_config is not None:
            flow=self.clock.flow
            critical={item.cell for item in flow.records.values()
                      if item.state=='STORED' and item.cell is not None and item.release_time is not None
                      and item.release_time<=flow.time and item.cell!=start}
            if critical-blocked:
                route=super()._charger_route(robot,start,at,blocked|critical,**kwargs)
                if route is not None:return route
        return super()._charger_route(robot,start,at,blocked,**kwargs)

    def request_inbound_retarget(self,robot,at):
        """Optimize a carried pallet destination at a fully stopped, idle fleet."""
        from copy import deepcopy
        from gridfleet.energy import trajectory_energy
        world=self.clock;runner=self.runner;flow=world.flow;c=self.config
        if (runner.engine.status not in ("RUNNING","PAUSED") or at!=runner.engine.time or at!=flow.time
                or robot not in flow.carriers or runner.members or self.claims or self.inbound_jobs
                or flow.busy_robots or self.charge_pending or self.charging_active or self.empty_holds
                or self.loaded_holds or self.loaded_wait_pending or self.loaded_waiting or self.loaded_replan_pending
                or any(r!=robot for r in flow.carriers)):
            raise ValueError("retarget requires a stopped inbound carrier and otherwise idle fleet")
        cid=flow.carriers[robot];cargo=flow.records[cid];old=world.table.get(robot)
        if cargo.state!="CARRIED_INBOUND" or cargo.pending_drop_until is not None or old is None:
            raise ValueError("retarget requires an unstored inbound pallet")
        original_cell=cargo.reserved_cell;old_flow=deepcopy(flow.__dict__);old_protected=self.protected.get(robot)
        queue=list(runner.engine._queue);versions=dict(runner.engine.versions)
        try:
            choice,plan,_,_=self.tx.search_and_retarget_inbound(cid,robot,at,waiting_wh=0)
            charge=self._charger_route(robot,choice.cell,plan.trajectory.end_time,self._other_occupied(robot,at))
            if charge is None:raise ValueError("retarget cannot protect a charger route")
            queue_wh=energy_for(c.idle_power,max(0,len(self.robots)-1)*c.charge_target*c.battery_capacity_wh/c.charging_power*3600)
            budget=charge[0]+queue_wh+max(0,c.charge_low-c.energy_reserve)*c.battery_capacity_wh
            travel=trajectory_energy(plan.trajectory,move_power_w=c.loaded_power,idle_power_w=c.idle_power,
                operation_power_w=c.lift_drop_power,operation_seconds=c.drop_time)
            if not world.meters[robot].battery.can_accept(travel,budget,0,c.energy_reserve,charger_reachable=True):
                raise ValueError("retarget cannot preserve the fleet charger budget")
            self.protected[robot]=(set(charge[3]),budget)
            runner.add(MotionExecution(world,robot,minimums=runner.minimums))
            self._refresh_idle_energy(world,at,runner)
        except Exception:
            world.table._plans[robot]=old;flow.__dict__.clear();flow.__dict__.update(old_flow)
            runner.members.pop(robot,None);runner.engine._queue[:]=queue
            runner.engine.versions.clear();runner.engine.versions.update(versions)
            if old_protected is None:self.protected.pop(robot,None)
            else:self.protected[robot]=old_protected
            raise
        self.paths[robot].append(plan.trajectory)
        self.inbound_intervals.append((cid,robot,at,at,at,plan.trajectory.end_time))
        self.storage_retargets.append((at,robot,cid,original_cell,choice.cell,charge[1]))
        return choice.cell

    def _clear_idle_blocker(self):
        if super()._clear_idle_blocker():return True
        if self.runner.engine.status=="CREATED":return False
        if not self._alternative_recovery_tried:
            # Preserve visited configurations while trying a different ordering.
            self._alternative_recovery_tried=True;self._alternative_recovery_active=True
            self._reposition_attempts=0
            if super()._clear_idle_blocker():return True
        if self._fallback_base_config is not None or self.config.recovery_fallback_attempts==0:return False
        # A separate, explicitly bounded fallback starts only after both normal
        # passes fail. Physical and energy configuration fields remain unchanged.
        from dataclasses import replace
        self._fallback_base_config=self.config
        self.config=replace(self.config,max_local_recovery_attempts=self.config.recovery_fallback_attempts)
        self._reposition_attempts=0;self._alternative_recovery_tried=False;self._alternative_recovery_active=False
        try:return self._clear_idle_blocker()
        except Exception:
            self.config=self._fallback_base_config;self._fallback_base_config=None
            raise

    def _reset_alternative_recovery(self):
        self._alternative_recovery_active=False;self._alternative_recovery_tried=False
        if self._fallback_base_config is not None:
            self.config=self._fallback_base_config;self._fallback_base_config=None

    def _recovery_robot_order(self,positions,at):
        flow=self.clock.flow;targets=[];heads=[]
        for cid in flow.inbound_active.values():
            if cid is None:continue
            cargo=flow.records[cid]
            if at<cargo.release_time:continue
            heads.append(cargo)
            targets.extend((f.row,f.col) for f in flow.map.facilities if f.id in (cargo.inbound_port,cargo.outbound_port))
        if not heads and self.runner.engine.status!="CREATED":
            for cargo in flow.records.values():
                if cargo.state!="STORED" or at<cargo.release_time:continue
                targets.append(cargo.cell)
                targets.extend((f.row,f.col) for f in flow.map.facilities if f.id==cargo.outbound_port)
        # A long-waiting stored outbound can unlock work even while a released
        # inbound head exists. Prefer clearing its occupied exit before trying
        # unrelated cars; very recent releases keep the usual head ordering.
        threshold=max((at-cargo.arrival_time for cargo in heads),default=0)/2
        ports={cargo.outbound_port for cargo in flow.records.values()
               if heads and cargo.state=="STORED" and at>=cargo.release_time and at-cargo.release_time>=threshold}
        exits={(f.row,f.col) for f in flow.map.facilities if f.id in ports}
        recent=self.repositions[-self._reposition_attempts:] if self._reposition_attempts else ()
        counts={robot:sum(item[1]==robot for item in recent) for robot in self.robots}
        return tuple(sorted(self.robots,key=lambda r:(counts[r],positions[r] not in exits,
            min((abs(positions[r][0]-x)+abs(positions[r][1]-y) for x,y in targets),default=0),r)))

    def _recovery_target_order(self,robot,start,candidates,positions,at):
        """Rank safe-yield candidates by blockers on real spatial task paths."""
        flow=self.clock.flow
        base=self._base_recovery_target_order(robot,start,candidates,positions,at)
        if not self._alternative_recovery_active:return base
        limit=min(len(base),self.config.max_local_recovery_attempts*3)
        tasks=[]
        ready=[cargo for cargo in flow.records.values()
               if cargo.state in ("STORED","AT_INBOUND") and at>=cargo.release_time]
        ready.sort(key=lambda cargo:(-max(0,at-(cargo.release_time if cargo.state=="STORED" else cargo.arrival_time)),cargo.cargo_id))
        for cargo in ready[:self.config.max_local_recovery_attempts]:
            if cargo.state=="STORED":
                outlet=next(f for f in flow.map.facilities if f.id==cargo.outbound_port)
                origin=cargo.cell;goal=(outlet.row,outlet.col)
                path=for_task(flow.map,origin,goal,loaded=True,inventory=set(flow.inventory),
                    allowed_facilities=frozenset({outlet.id}),handling_cargo_cell=origin).path()
                if path is not None:tasks.append((origin,set(path)))
            elif cargo.state=="AT_INBOUND":
                source=next(f for f in flow.map.facilities if f.id==cargo.inbound_port)
                outlet=next(f for f in flow.map.facilities if f.id==cargo.outbound_port)
                origin=(source.row,source.col);goal=(outlet.row,outlet.col)
                path=for_task(flow.map,origin,goal,loaded=True,inventory=set(flow.inventory),
                    allowed_facilities=frozenset({source.id,outlet.id})).path()
                if path is not None:tasks.append((origin,set(path)))
        if not tasks:return base
        scored=[];empty_paths={}
        for rank,target in enumerate(base[:limit]):
            future=dict(positions);future[robot]=target
            others={cell for other,cell in positions.items() if other!=robot}
            charge=self._charger_route(robot,target,at,others)
            if charge is None:continue
            protected={other:set(value[0]) for other,value in self.protected.items()}
            protected[robot]=set(charge[3]);best=10**9
            for origin,loaded in tasks:
                for executor in self.robots:
                    cell=future[executor]
                    key=(cell,origin)
                    if key not in empty_paths:
                        allowed=frozenset(f.id for f in flow.map.facilities if (f.row,f.col) in (cell,origin))
                        empty_paths[key]=for_task(flow.map,cell,origin,loaded=False,inventory=set(flow.inventory),allowed_facilities=allowed).path()
                    empty=empty_paths[key]
                    if empty is None:continue
                    blocked={p for other,p in future.items() if other!=executor}
                    blocked.update(*(value for other,value in protected.items() if other!=executor))
                    best=min(best,len((loaded|set(empty))&blocked))
            scored.append((best,rank,target))
        selected=[entry[2] for entry in sorted(scored)]
        return selected+[cell for cell in base if cell not in selected]

    def _base_recovery_target_order(self,robot,start,candidates,positions,at):
        flow=self.clock.flow;routes=set();heads=[]
        for cid in flow.inbound_active.values():
            if cid is None:continue
            cargo=flow.records[cid]
            if at<cargo.release_time:continue
            source=next(f for f in flow.map.facilities if f.id==cargo.inbound_port)
            outlet=next(f for f in flow.map.facilities if f.id==cargo.outbound_port)
            planner=for_task(flow.map,(source.row,source.col),(outlet.row,outlet.col),loaded=True,
                inventory=set(flow.inventory),allowed_facilities=frozenset({source.id,outlet.id}))
            path=planner.path()
            if path is not None:routes.update(path);heads.append((source,outlet))
        if not routes:return self._stored_recovery_target_order(robot,start,candidates,positions,at)
        initial=sorted(candidates,key=lambda cell:(cell in routes,abs(cell[0]-start[0])+abs(cell[1]-start[1]),cell))
        limit=min(len(initial),self.config.max_local_recovery_attempts*3);scored=[]
        for target in initial[:limit]:
            other_positions={cell for r,cell in positions.items() if r!=robot}
            charge=self._charger_route(robot,target,at,other_positions)
            if charge is None:continue
            protected={r:set(value[0]) for r,value in self.protected.items()};protected[robot]=set(charge[3])
            future_positions=dict(positions);future_positions[robot]=target;feasible=0
            for source,outlet in heads:
                origin=(source.row,source.col);goal=(outlet.row,outlet.col)
                for executor in self.robots:
                    other={cell for r,cell in future_positions.items() if r!=executor}
                    avoid=set().union(*(cells for r,cells in protected.items() if r!=executor)) if protected else set()
                    blocked=other|avoid
                    loaded=for_task(flow.map,origin,goal,loaded=True,inventory=set(flow.inventory),allowed_facilities=frozenset({source.id,outlet.id}))
                    loaded.update_blocked(add=blocked)
                    if loaded.path() is None:continue
                    origin_cell=future_positions[executor]
                    allowed=frozenset(f.id for f in flow.map.facilities if (f.row,f.col) in (origin_cell,origin))
                    empty=for_task(flow.map,origin_cell,origin,loaded=False,inventory=set(flow.inventory),allowed_facilities=allowed)
                    empty.update_blocked(add=blocked)
                    if empty.path() is not None:feasible+=1
            scored.append((-feasible,target in routes,abs(target[0]-start[0])+abs(target[1]-start[1]),target))
        chosen=[item[-1] for item in sorted(scored)]
        return chosen+[cell for cell in initial if cell not in chosen]

    def _stored_recovery_target_order(self,robot,start,candidates,positions,at):
        if self.runner.engine.status=="CREATED":return candidates
        flow=self.clock.flow
        ready=[cargo for cargo in flow.records.values() if cargo.state=="STORED" and at>=cargo.release_time]
        if not ready:return candidates
        initial=sorted(candidates,key=lambda cell:(abs(cell[0]-start[0])+abs(cell[1]-start[1]),cell))
        limit=min(len(initial),self.config.max_local_recovery_attempts*3);scored=[]
        for target in initial[:limit]:
            other_positions={cell for r,cell in positions.items() if r!=robot}
            charge=self._charger_route(robot,target,at,other_positions)
            if charge is None:continue
            protected={r:set(value[0]) for r,value in self.protected.items()};protected[robot]=set(charge[3])
            future_positions=dict(positions);future_positions[robot]=target;feasible=0
            for cargo in ready:
                origin=cargo.cell
                outlet=next(f for f in flow.map.facilities if f.id==cargo.outbound_port)
                goal=(outlet.row,outlet.col)
                for executor in self.robots:
                    blocked={cell for r,cell in future_positions.items() if r!=executor}
                    blocked|=set().union(*(cells for r,cells in protected.items() if r!=executor)) if protected else set()
                    loaded=for_task(flow.map,origin,goal,loaded=True,inventory=set(flow.inventory),
                        allowed_facilities=frozenset({outlet.id}),handling_cargo_cell=origin)
                    loaded.update_blocked(add=blocked)
                    if loaded.path() is None:continue
                    cell=future_positions[executor]
                    allowed=frozenset(f.id for f in flow.map.facilities if (f.row,f.col) in (cell,origin))
                    empty=for_task(flow.map,cell,origin,loaded=False,inventory=set(flow.inventory),allowed_facilities=allowed)
                    empty.update_blocked(add=blocked)
                    if empty.path() is not None:feasible+=1
            scored.append((-feasible,abs(target[0]-start[0])+abs(target[1]-start[1]),target))
        chosen=[item[-1] for item in sorted(scored)]
        return chosen+[cell for cell in initial if cell not in chosen]

    def _refresh_carrier_energy(self,world,at,runner):
        floors={};c=self.config
        for cargo in world.flow.records.values():
            if cargo.state!="CARRIED_INBOUND":continue
            protected=self.protected.get(cargo.robot)
            if protected is None:raise ValueError("inbound carrier lacks a protected charger budget")
            floor=c.energy_reserve*c.battery_capacity_wh+protected[1]+energy_for(c.lift_drop_power,c.drop_time)
            if world.meters[cargo.robot].battery.remaining_wh<floor:
                raise ValueError("inbound carrier cannot safely drop and reach charging")
            floors[cargo.robot]=floor
        return floors

    def _offer_inbound(self,robot,cargo,at):
        flow=self.clock.flow;c=self.config
        try:
            direct=at>=cargo.release_time
            if direct:
                outlet=next(f for f in flow.map.facilities if f.id==cargo.outbound_port);target=(outlet.row,outlet.col)
            else:target=cargo.reserved_cell if cargo.reserved_cell is not None else flow._allocation(cargo).cell
            if target is None:return None
            blocked=self._other_occupied(robot,at)
            cache=self._batch_inbound_charger_routes
            key=(robot,target,at,frozenset(blocked))
            if cache is not None and key in cache:route=cache[key]
            else:
                route=self._charger_route(robot,target,at,blocked)
                if cache is not None:cache[key]=route
            if route is None:return None
            charge_wh,_,_,protected=route
            queue_wh=energy_for(c.idle_power,max(0,len(self.robots)-1)*c.charge_target*c.battery_capacity_wh/c.charging_power*3600)
            budget=charge_wh+queue_wh+max(0,c.charge_low-c.energy_reserve)*c.battery_capacity_wh
            avoid=set().union(*(entry[0] for other,entry in self.protected.items() if other!=robot)) if self.protected else set()
            offer=self.tx.propose_inbound_trip(cargo.cargo_id,robot,at,to_charger_wh=budget,waiting_wh=0,charger_reachable=True,extra_blocked=avoid,crossdock=direct)
            proposal,_,actual,arrival,pickup,bound=offer
            if actual!=target or (not direct and arrival>=cargo.release_time):return None
            occupied={item.cell for item in proposal.intervals if item.end>at}
            finish=proposal.trajectory.end_time+c.drop_time+(flow.processing_time if direct else 0)
            for other in self.robots:
                if other==robot or other in self.runner.members or other in self.claims or other in flow.inbound_claims or other in flow.carriers or other in flow.busy_robots:continue
                start=self._position_cell(other,at);anchor=self._other_occupied(other,at);anchor.discard(start)
                blocked=anchor|occupied;blocked.discard(start)
                if getattr(self,"_batch_outbound_anchor_paths",None) is not None:
                    safe=self._charger_route(other,start,finish,blocked,anchor_blocked=anchor)
                else:safe=self._charger_route(other,start,finish,blocked)
                if safe is None:return None
                required=max(self.floors[other],c.energy_reserve*c.battery_capacity_wh+safe[0]+queue_wh)
                if self.clock.meters[other].battery.remaining_wh<required+energy_for(c.idle_power,finish-at):return None
            return proposal,target,arrival,pickup,budget,set(protected),bound,direct
        except ReservationConflict as exc:
            if exc.holder is not None:self._remember_candidate_conflict(robot,cargo.cargo_id,exc)
            return None
        except ValueError:
            return None

    def _auto_preemption_claims(self):
        claims=super()._auto_preemption_claims()
        claims.update((robot,job[0]) for robot,job in self.inbound_jobs.items())
        return claims

    def request_claim_preemption(self,robot,at):
        if robot not in self.inbound_jobs:
            return super().request_claim_preemption(robot,at)
        if (at!=self.clock.flow.time or at!=self.runner.engine.time or self.runner.engine.status not in ("RUNNING","PAUSED")
                or robot not in self.runner.members or robot in self.inbound_preempt_pending):
            raise ValueError("no interruptible inbound approach at this time")
        cid,arrival,_,_,_=self.inbound_jobs[robot];plan=self.clock.table.get(robot)
        if plan is None or self.clock.flow.inbound_claims.get(robot)!=cid:raise ValueError("inbound claim no longer matches approach")
        self.inbound_preempt_pending.add(robot)
        active=[segment for segment in plan.trajectory.segments if segment.start_time<=at<segment.end_time]
        stops=[segment.end_time for segment in plan.trajectory.segments if at<segment.end_time<arrival]
        if not active and at<arrival and self.clock.meters[robot].state in ("WAIT","IDLE"):stops.insert(0,at)
        for stop in stops:
            self.runner.schedule_action(stop,20 if stop==at else 0,
                lambda world,when,runner,r=robot,v=plan.version:self._cancel_inbound_approach(r,when,v,runner),entity=robot,version=plan.version)

    def _cancel_inbound_approach(self,robot,at,version,runner):
        from copy import deepcopy
        if robot not in self.inbound_preempt_pending or robot not in self.inbound_jobs:return False
        old=self.clock.table.get(robot)
        if old is None or old.version!=version:return False
        cid,arrival,_,_,_=self.inbound_jobs[robot];flow=self.clock.flow
        original=deepcopy(flow.__dict__);job=self.inbound_jobs[robot];member=runner.members.pop(robot,None)
        protected=self.protected.pop(robot,None)
        try:
            plan=self.tx.cancel_inbound_claim(cid,robot,at,expected_version=version)
            del self.inbound_jobs[robot]
            self._refresh_idle_energy(self.clock,at,runner)
        except ValueError:
            self.clock.table._plans[robot]=old;flow.__dict__.clear();flow.__dict__.update(original)
            self.inbound_jobs[robot]=job
            if member is not None:runner.members[robot]=member
            if protected is not None:self.protected[robot]=protected
            return False
        except Exception:
            self.clock.table._plans[robot]=old;flow.__dict__.clear();flow.__dict__.update(original)
            self.inbound_jobs[robot]=job
            if member is not None:runner.members[robot]=member
            if protected is not None:self.protected[robot]=protected
            raise
        runner.engine.set_version(robot,plan.version);self.inbound_preempt_pending.remove(robot)
        history=self.paths[robot][-1]
        self.paths[robot][-1]=Trajectory(tuple(segment for segment in history.segments if segment.end_time<=at),history.initial,history.start_time)
        self.inbound_intervals=[entry for entry in self.inbound_intervals if not (entry[0]==cid and entry[1]==robot and entry[3]==arrival)]
        self.cancelled_inbound_claims.append((at,robot,cid))
        return True

    def _attempt_carried_conversion(self,robot,cid,at,version,runner):
        from copy import deepcopy
        self.conversion_pending.pop(robot,None)
        old=self.clock.table.get(robot);flow=self.clock.flow;member=runner.members.get(robot)
        if robot in self.loaded_wait_pending or robot in self.loaded_waiting or robot in self.loaded_holds or robot in self.loaded_replan_pending:return False
        if any(item.pending_drop_until is not None for item in flow.records.values()):return False
        if old is None or old.version!=version or cid not in flow.records:return False
        cargo=flow.records[cid];key=(cid,version,at)
        if key in self.conversion_attempted:return False
        self.conversion_attempted.add(key);count_key=(cid,version)
        if self.conversion_counts.get(count_key,0)>=self.config.max_local_recovery_attempts:return False
        self.conversion_counts[count_key]=self.conversion_counts.get(count_key,0)+1
        if cargo.state!='CARRIED_INBOUND' or cargo.robot!=robot or at<cargo.release_time:return False
        if self.clock.meters[robot].state not in ('IDLE','WAIT'):return False
        size=flow.map.cell_size_meters;point=old.trajectory.position_at(at);start=(int(point[0]//size),int(point[1]//size))
        if point!=((start[0]+.5)*size,(start[1]+.5)*size):return False
        outlet=next(f for f in flow.map.facilities if f.id==cargo.outbound_port);goal=(outlet.row,outlet.col)
        blocked=self._other_occupied(robot,at)
        charge=self._charger_route(robot,goal,at,blocked)
        if charge is None:return False
        queue_wh=energy_for(self.config.idle_power,max(0,len(self.robots)-1)*self.config.charge_target*self.config.battery_capacity_wh/self.config.charging_power*3600)
        budget=charge[0]+queue_wh+max(0,self.config.charge_low-self.config.energy_reserve)*self.config.battery_capacity_wh
        avoid=set().union(*(entry[0] for other,entry in self.protected.items() if other!=robot)) if self.protected else set()
        allowed=frozenset(f.id for f in flow.map.facilities if (f.row,f.col) in (start,goal))
        planner=for_task(flow.map,start,goal,loaded=True,inventory=set(flow.inventory),allowed_facilities=allowed)
        planner.update_blocked(add=blocked|avoid|{cell for cell,owner in flow.reservations.items() if owner!=cid})
        path=planner.path()
        if path is None:return False
        trajectory=self._build(path,at);old_flow=deepcopy(flow.__dict__);old_protected=self.protected.get(robot)
        queue=list(runner.engine._queue);versions=dict(runner.engine.versions)
        try:
            plan=self.tx.convert_carried_to_crossdock(cid,robot,at,trajectory=trajectory,to_charger_wh=budget,waiting_wh=0,charger_reachable=True)
            replacement=MotionExecution(self.clock,robot,minimums=runner.minimums)
            if member is not None:del runner.members[robot]
            runner.add(replacement);self.protected[robot]=(set(charge[3]),budget)
            self._refresh_idle_energy(self.clock,at,runner)
        except ValueError:
            self.clock.table._plans[robot]=old;flow.__dict__.clear();flow.__dict__.update(old_flow)
            runner.engine._queue[:]=queue;runner.engine.versions.clear();runner.engine.versions.update(versions)
            if member is None:runner.members.pop(robot,None)
            else:runner.members[robot]=member
            if old_protected is None:self.protected.pop(robot,None)
            else:self.protected[robot]=old_protected
            return False
        except Exception:
            self.clock.table._plans[robot]=old;flow.__dict__.clear();flow.__dict__.update(old_flow)
            runner.engine._queue[:]=queue;runner.engine.versions.clear();runner.engine.versions.update(versions)
            if member is None:runner.members.pop(robot,None)
            else:runner.members[robot]=member
            if old_protected is None:self.protected.pop(robot,None)
            else:self.protected[robot]=old_protected
            raise
        original=self.paths[robot][-1]
        self.paths[robot][-1]=Trajectory(tuple(segment for segment in original.segments if segment.end_time<=at),original.initial,original.start_time)
        self.paths[robot].append(plan.trajectory)
        self.inbound_intervals=[entry[:-1]+(at,) if entry[0]==cid and entry[1]==robot and entry[-1]==old.trajectory.end_time else entry for entry in self.inbound_intervals]
        self.crossdock_conversions.append((at,robot,cid,plan.trajectory.end_time))
        return True

    def _schedule_carried_conversion(self,world,at,runner,cargo):
        robot=cargo.robot;plan=world.table.get(robot);member=runner.members.get(robot)
        if robot in self.loaded_waiting or robot in self.loaded_holds or robot in self.loaded_replan_pending:return
        if plan is None or not isinstance(member,MotionExecution) or not member.loaded:return
        active=[segment for segment in plan.trajectory.segments if segment.start_time<=at<segment.end_time]
        if active:stop=active[0].end_time
        elif world.meters[robot].state in ('IDLE','WAIT'):stop=at
        else:return
        key=(cargo.cargo_id,plan.version,stop)
        if key in self.conversion_attempted or self.conversion_pending.get(robot)==(plan.version,stop):return
        if self.conversion_counts.get((cargo.cargo_id,plan.version),0)>=self.config.max_local_recovery_attempts:return
        self.conversion_pending[robot]=(plan.version,stop)
        runner.schedule_action(stop,20 if stop==at else 0,
            lambda current,when,shared,r=robot,cid=cargo.cargo_id,v=plan.version:self._attempt_carried_conversion(r,cid,when,v,shared),entity=robot,version=plan.version)

    def _dispatch(self,world,at,runner):
        flow=world.flow;c=self.config
        # Finish already committed outbound work before calculating the next
        # clearance event for a waiting inbound carrier.
        if not any(item.pending_drop_until is not None for item in flow.records.values()):
            self._start_ready_outbound(world,at,runner)
        for robot in tuple(sorted(self.inbound_jobs)):
            if robot in runner.members:continue
            cid,arrival,pickup,budget,direct=self.inbound_jobs[robot];cargo=flow.records[cid];plan=world.table.get(robot)
            if cargo.claimed_inbound_robot!=robot or plan is None:raise ValueError('inbound task lost its claim or reservation')
            if at<arrival:continue
            if robot in self.inbound_preempt_pending:
                if self._cancel_inbound_approach(robot,at,plan.version,runner):continue
                self.inbound_preempt_pending.discard(robot)
            if not direct and at>=cargo.release_time:
                self.tx.cancel_inbound_claim(cid,robot,at,expected_version=plan.version)
                self.inbound_jobs.pop(robot);self.protected.pop(robot,None)
                original=self.paths[robot][-1]
                self.paths[robot][-1]=Trajectory(tuple(s for s in original.segments if s.end_time<=arrival),original.initial,original.start_time)
                continue
            remaining=tuple(s for s in plan.trajectory.segments if s.start_time>=pickup)
            future=Trajectory(remaining,plan.trajectory.position_at(at),at)
            if direct:
                self.tx.begin_crossdock_lift(cid,robot,at,trajectory=future,to_charger_wh=budget,waiting_wh=0,charger_reachable=True)
            else:
                self.tx.begin_inbound_lift(cid,robot,at,trajectory=future,to_charger_wh=budget,waiting_wh=0,charger_reachable=True)
            self.inbound_jobs.pop(robot)
            runner.add(OperationExecution(self.tx,cid,robot,minimums=runner.minimums,to_charger_wh=budget,waiting_wh=0,charger_reachable=True))
        for cargo in sorted(flow.records.values(),key=lambda item:item.cargo_id):
            if cargo.state!='CARRIED_INBOUND' or cargo.robot in self.loaded_holds:continue
            if cargo.robot in runner.members:
                if at>=cargo.release_time:self._schedule_carried_conversion(world,at,runner,cargo)
                continue
            plan=world.table.get(cargo.robot)
            if at>=cargo.release_time and plan is not None and self._attempt_carried_conversion(cargo.robot,cargo.cargo_id,at,plan.version,runner):continue
            budget=self.protected[cargo.robot][1]
            unresolved=bool(self.claims or self.inbound_jobs) or any(item.state in ("CARRIED_OUTBOUND","AT_OUTBOUND") or item.pending_robot is not None or item.pending_outbound_robot is not None or item.pending_drop_until is not None for item in flow.records.values())
            if unresolved:
                deadline=runner.engine.next_time
                if deadline is None:raise ValueError("inbound carrier waits for unresolved outbound occupancy without a future event")
                waiting=energy_for(c.idle_power,max(0,deadline-at));drop=energy_for(c.lift_drop_power,c.drop_time)
                if not world.meters[cargo.robot].battery.can_accept(drop,budget,waiting,c.energy_reserve,charger_reachable=True):
                    raise ValueError("inbound carrier cannot safely wait for outbound clearance")
                world.meters[cargo.robot].transition("WAIT",at)
                continue
            try:
                self.tx.begin_storage_drop(cargo.cargo_id,cargo.robot,at,to_charger_wh=budget,waiting_wh=0,charger_reachable=True)
            except StorageDropBlocked as exc:
                reason=str(exc)
                if runner.members:
                    deadline=runner.engine.next_time
                    if deadline is None:raise ValueError("storage drop blocked without a future clearance event") from exc
                    waiting=energy_for(c.idle_power,max(0,deadline-at));drop=energy_for(c.lift_drop_power,c.drop_time)
                    if not world.meters[cargo.robot].battery.can_accept(drop,budget,waiting,c.energy_reserve,charger_reachable=True):
                        raise ValueError("storage drop cannot safely wait for traffic clearance") from exc
                    world.meters[cargo.robot].transition("WAIT",at)
                    continue
                count=self.auto_storage_retarget_attempts.get(cargo.cargo_id,0)
                if count>=c.max_local_recovery_attempts:
                    raise ValueError("bounded automatic storage retarget attempts exhausted: "+reason) from exc
                self.auto_storage_retarget_attempts[cargo.cargo_id]=count+1
                try:self.request_inbound_retarget(cargo.robot,at)
                except ValueError as error:
                    raise ValueError("storage drop blocked and safe retarget unavailable: "+str(error)) from error
                continue
            runner.add(OperationExecution(self.tx,cargo.cargo_id,cargo.robot,minimums=runner.minimums,to_charger_wh=budget,waiting_wh=0,charger_reachable=True))
        # Keep outbound starts and new assignments out of the protected drop
        # interval; the completed inventory is revalidated before dispatch.
        if any(item.pending_drop_until is not None for item in flow.records.values()):return
        super()._dispatch(world,at,runner)
        if runner.engine.status=="STALLED":
            released=sorted(item.cargo_id for item in flow.records.values() if item.state=="AT_INBOUND" and at>=item.release_time)
            if released:runner.engine.failure="no safe released inbound cross-dock plan found for: "+",".join(released)

    def _additional_offers(self,world,at,free):
        flow=world.flow;c=self.config;tasks=[];edges=[];offers={}
        heads=[flow.records[cid] for cid in flow.inbound_active.values() if cid is not None and flow.records[cid].claimed_inbound_robot is None and flow.records[cid].pending_inbound_robot is None]
        total=sum(row.count("S") for row in flow.map.grid)
        busy_outbound=self._unavailable_outbound_ports(flow)
        from collections import OrderedDict
        # Candidate preflight is synchronous and does not mutate reservations.
        # Reuse the proven outbound anchor/incremental cache for inbound
        # candidates, retaining each candidate's full envelope and energy checks.
        self._batch_inbound_charger_routes={};self._batch_outbound_coverage=OrderedDict()
        self._batch_outbound_anchor_paths={};self._batch_outbound_occupied={};self._batch_outbound_dynamic_planners=OrderedDict()
        try:
            with flow.allocation_batch(self._preflight_allocations),self.tx.preflight_path_batch():
                for cargo in heads:
                    wait=at-cargo.arrival_time
                    score=task_priority(kind="OUTBOUND" if at>=cargo.release_time else "INBOUND",wait_seconds=wait,queue_length=len(flow.queues[cargo.inbound_port])+1,inventory_fraction=len(flow.inventory)/total,unblocks=0,weights=self.weights)
                    tasks.append(WaitingTask(cargo.cargo_id,score.points,wait))
                    if at>=cargo.release_time and cargo.outbound_port in busy_outbound:continue
                    for robot in free:
                        offer=self._offer_inbound(robot,cargo,at)
                        if offer is not None:
                            offers[(robot,cargo.cargo_id)]=offer
                            edges.append(FeasibleEdge(robot,cargo.cargo_id,offer[0].trajectory.end_time-at+c.drop_time))
        finally:
            self._batch_inbound_charger_routes=None;self._batch_outbound_coverage=None
            self._batch_outbound_anchor_paths=None;self._batch_outbound_occupied=None;self._batch_outbound_dynamic_planners=None
        return tuple(tasks),tuple(edges),offers

    def _commit_additional_offer(self,world,at,runner,robot,cid,offer):
        proposal,target,arrival,pickup,budget,protected,bound,direct=offer
        plan=self.tx.commit_inbound_trip(proposal,at)
        self.inbound_jobs[robot]=(cid,arrival,pickup,budget,direct);self.protected[robot]=(protected,budget)
        (self.crossdock_assignments if direct else self.inbound_assignments).append((at,robot,cid,target));self.paths[robot].append(plan.trajectory)
        self.inbound_intervals.append((cid,robot,at,arrival,pickup,plan.trajectory.end_time))
        self._recovery_attempted.clear();self._reposition_states.clear();self._reposition_attempts=0
        self._reset_alternative_recovery()
        runner.add(MotionExecution(world,robot,minimums=runner.minimums,end_at=arrival))

    def _on_no_task_edges(self,world,at,runner):
        flow=world.flow
        if runner.members or self.claims or flow.inbound_claims or flow.carriers or flow.busy_robots:return False
        for cid in sorted(x for x in flow.inbound_active.values() if x is not None):
            cargo=flow.records[cid]
            if cargo.reserved_cell is not None or at>=cargo.release_time:continue
            try:result=flow._allocation(cargo)
            except ValueError:continue
            if result.cell is None and result.reason.startswith("no candidate passed"):
                flow.reject_if_no_storage(cid,at)
                runner.schedule_action(at,20,lambda current,when,shared:None)
                return True
        return super()._on_no_task_edges(world,at,runner)
