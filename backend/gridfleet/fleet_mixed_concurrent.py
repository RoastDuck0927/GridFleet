"""Restricted automatic fleet integration for optimized inbound and outbound.

Storage and released cross-dock tasks use real atomic claims. General mixed
traffic recovery and all in-transit conversions remain incomplete; this is not
complete M4 dispatch.
"""
from gridfleet.assignment import FeasibleEdge,WaitingTask
from gridfleet.energy import energy_for
from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
from gridfleet.motion import Trajectory
from gridfleet.motion_execution import MotionExecution
from gridfleet.operation_execution import OperationExecution
from gridfleet.priority import task_priority


class FleetMixedConcurrentDispatcher(FleetInitialConcurrentDispatcher):
    def __init__(self,initialized):
        self.inbound_jobs={};self.inbound_assignments=[];self.crossdock_assignments=[];self.inbound_intervals=[]
        super().__init__(initialized,allow_inbound=True)

    def _offer_inbound(self,robot,cargo,at):
        flow=self.clock.flow;c=self.config
        try:
            direct=at>=cargo.release_time
            if direct:
                outlet=next(f for f in flow.map.facilities if f.id==cargo.outbound_port);target=(outlet.row,outlet.col)
            else:target=cargo.reserved_cell if cargo.reserved_cell is not None else flow._allocation(cargo).cell
            if target is None:return None
            route=self._charger_route(robot,target,at,self._other_occupied(robot,at))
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
                start=self._position_cell(other,at);blocked=self._other_occupied(other,at)|occupied;blocked.discard(start)
                safe=self._charger_route(other,start,finish,blocked)
                if safe is None:return None
                required=max(self.floors[other],c.energy_reserve*c.battery_capacity_wh+safe[0]+queue_wh)
                if self.clock.meters[other].battery.remaining_wh<required+energy_for(c.idle_power,finish-at):return None
            return proposal,target,arrival,pickup,budget,set(protected),bound,direct
        except ValueError:
            return None

    def _dispatch(self,world,at,runner):
        flow=world.flow;c=self.config
        for robot in tuple(sorted(self.inbound_jobs)):
            if robot in runner.members:continue
            cid,arrival,pickup,budget,direct=self.inbound_jobs[robot];cargo=flow.records[cid];plan=world.table.get(robot)
            if cargo.claimed_inbound_robot!=robot or plan is None:raise ValueError('inbound task lost its claim or reservation')
            if at<arrival:continue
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
            if cargo.state!='CARRIED_INBOUND' or cargo.robot in runner.members:continue
            budget=self.protected[cargo.robot][1]
            self.tx.begin_storage_drop(cargo.cargo_id,cargo.robot,at,to_charger_wh=budget,waiting_wh=0,charger_reachable=True)
            runner.add(OperationExecution(self.tx,cargo.cargo_id,cargo.robot,minimums=runner.minimums,to_charger_wh=budget,waiting_wh=0,charger_reachable=True))
        super()._dispatch(world,at,runner)
        if runner.engine.status=="STALLED":
            released=sorted(item.cargo_id for item in flow.records.values() if item.state=="AT_INBOUND" and at>=item.release_time)
            if released:runner.engine.failure="no safe released inbound cross-dock plan found for: "+",".join(released)

    def _additional_offers(self,world,at,free):
        flow=world.flow;c=self.config;tasks=[];edges=[];offers={}
        heads=[flow.records[cid] for cid in flow.inbound_active.values() if cid is not None and flow.records[cid].claimed_inbound_robot is None and flow.records[cid].pending_inbound_robot is None]
        total=sum(row.count("S") for row in flow.map.grid)
        for cargo in heads:
            wait=at-cargo.arrival_time
            score=task_priority(kind="OUTBOUND" if at>=cargo.release_time else "INBOUND",wait_seconds=wait,queue_length=len(flow.queues[cargo.inbound_port])+1,inventory_fraction=len(flow.inventory)/total,unblocks=0,weights=self.weights)
            tasks.append(WaitingTask(cargo.cargo_id,score.points,wait))
            for robot in free:
                offer=self._offer_inbound(robot,cargo,at)
                if offer is not None:
                    offers[(robot,cargo.cargo_id)]=offer
                    edges.append(FeasibleEdge(robot,cargo.cargo_id,offer[0].trajectory.end_time-at+c.drop_time))
        return tuple(tasks),tuple(edges),offers

    def _commit_additional_offer(self,world,at,runner,robot,cid,offer):
        proposal,target,arrival,pickup,budget,protected,bound,direct=offer
        plan=self.tx.commit_inbound_trip(proposal,at)
        self.inbound_jobs[robot]=(cid,arrival,pickup,budget,direct);self.protected[robot]=(protected,budget)
        (self.crossdock_assignments if direct else self.inbound_assignments).append((at,robot,cid,target));self.paths[robot].append(plan.trajectory)
        self.inbound_intervals.append((cid,robot,at,arrival,pickup,plan.trajectory.end_time))
        self._recovery_attempted.clear();self._reposition_states.clear();self._reposition_attempts=0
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
        return False
