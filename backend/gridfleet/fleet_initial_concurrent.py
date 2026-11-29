"""Restricted concurrent initial-outbound dispatcher with protected return routes.

Only initial inventory is supported; robots must start above the low-SOC
threshold. Idle-blocker relocation and actual multi-robot charging are not
implemented. Conservative static protection can report STALLED.
"""
from gridfleet.assignment import FeasibleEdge,WaitingTask,Task,fair_hungarian,nearest
from gridfleet.dstar import for_task
from gridfleet.energy import energy_for,trajectory_energy,charge_required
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
    def __init__(self,initialized):
        if not isinstance(initialized,InitializedWorld):raise ValueError('optimized initialized world required')
        low={r for r,m in initialized.clock.meters.items() if charge_required(m.battery,m.config.charge_low)}
        super().__init__(initialized,allow_low_soc=bool(low))
        self.claims={};self.protected={};self.task_intervals=[];self.charge_runner=None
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
        self.charge_pending=set(low)
        self.runner.add_floor_provider(self._refresh_idle_energy)
        if low:self.charge_runner=FleetChargingRunner(self.clock,tuple(sorted(low)),runner=self.runner)
    def _position_cell(self,robot,at):
        p=self.clock.table.get(robot).trajectory.position_at(at);size=self.clock.flow.map.cell_size_meters
        return (int(p[0]//size),int(p[1]//size))
    def _other_occupied(self,robot,at):
        return {item.cell for other in self.robots if other!=robot for item in self.clock.table.get(other).intervals if item.end>at}
    def _charger_route(self,robot,start,at,blocked):
        c=self.config;choices=[]
        for station in self.clock.flow.map.facilities:
            if station.type!='CHARGING':continue
            goal=(station.row,station.col)
            allowed=frozenset(f.id for f in self.clock.flow.map.facilities if (f.row,f.col) in (start,goal))
            planner=for_task(self.clock.flow.map,start,goal,loaded=False,inventory=set(self.clock.flow.inventory),allowed_facilities=allowed)
            planner.update_blocked(add=blocked);path=planner.path()
            if path is None:continue
            tr=self._build(path,at);wh=trajectory_energy(tr,move_power_w=c.empty_power,idle_power_w=c.idle_power)
            try:
                intervals=coverage(tr,self.clock.flow.map.rows,self.clock.flow.map.cols,cell_size=self.clock.flow.map.cell_size_meters,
                    half_row=c.robot_length/2+c.safety_margin,half_col=c.robot_width/2+c.safety_margin,time_buffer=c.time_safety_buffer)
            except ValueError:continue
            protected=frozenset(item.cell for item in intervals)
            if protected & blocked:continue
            choices.append((wh,station.id,path,protected))
        return None if not choices else min(choices)
    def _offer(self,robot,cargo,at):
        flow=self.clock.flow;c=self.config;outlet=next(f for f in flow.map.facilities if f.id==cargo.outbound_port)
        goal=(outlet.row,outlet.col);blocked=self._other_occupied(robot,at)
        route=self._charger_route(robot,goal,at,blocked)
        if route is None:return None
        charge_wh,station,path,protected_cells=route
        # A conservative full-target charging wait for each other vehicle.
        queue_wh=energy_for(c.idle_power,max(0,len(self.robots)-1)*c.charge_target*c.battery_capacity_wh/c.charging_power*3600)
        extra_reserve=max(0,c.charge_low-c.energy_reserve)*c.battery_capacity_wh
        budget=charge_wh+queue_wh+extra_reserve
        avoid=set().union(*(entry[0] for other,entry in self.protected.items() if other!=robot)) if self.protected else set()
        try:proposal,arrival,pickup,bound=self.tx.propose_outbound_trip(cargo.cargo_id,robot,at,to_charger_wh=budget,waiting_wh=0,charger_reachable=True,extra_blocked=avoid)
        except ValueError:return None
        # Other currently idle robots must be able to wait through this task
        # and still reach a charger while avoiding this entire reserved route.
        occupied_by_proposal={item.cell for item in proposal.intervals if item.end>at}
        finish=proposal.trajectory.end_time+c.drop_time+self.clock.flow.processing_time
        for other in self.robots:
            if other==robot or other in self.runner.members or other in self.claims or other in flow.carriers or other in flow.busy_robots:continue
            start=self._position_cell(other,at)
            other_blocked=self._other_occupied(other,at)|occupied_by_proposal
            other_blocked.discard(start)
            safe=self._charger_route(other,start,finish,other_blocked)
            if safe is None:return None
            other_wh=safe[0]+queue_wh
            required=max(self.floors[other],c.energy_reserve*c.battery_capacity_wh+other_wh)
            if self.clock.meters[other].battery.remaining_wh<required+energy_for(c.idle_power,finish-at):return None
        return proposal,arrival,pickup,budget,set(protected_cells),bound
    def _refresh_idle_energy(self,world,at,runner):
        c=self.config;floors={}
        queue_wh=energy_for(c.idle_power,max(0,len(self.robots)-1)*c.charge_target*c.battery_capacity_wh/c.charging_power*3600)
        for robot in self.robots:
            if self.charge_pending:
                if self.charge_runner is None or (robot in self.charge_pending and self.charge_runner.phase[robot]!='DONE'):continue
                start=self._cell(robot,at);blocked=set();size=world.flow.map.cell_size_meters
                stations={s.cell for s in self.charge_runner.coordinator.stations.values()}
                for other in self.robots:
                    if other==robot:continue
                    plan=world.table.get(other);p=plan.trajectory.position_at(at)
                    cell=(int(p[0]//size),int(p[1]//size))
                    if abs(plan.trajectory.velocity_at(at))<=1e-10 and cell not in stations:blocked.add(cell)
                route=self._charger_route(robot,start,at,blocked)
                if route is None:raise ValueError('charged idle robot has no safe charger route')
                remaining=sum(self.charge_runner.phase[r]!='DONE' for r in self.charge_pending)
                from gridfleet.motion import MotionProfile
                step=MotionProfile.build(size,c.acceleration,c.deceleration,c.max_speed).duration+c.direction_change_time
                wait=remaining*(2*world.flow.map.rows*world.flow.map.cols*step+c.charge_target*c.battery_capacity_wh/c.charging_power*3600)
                floor=max(c.charge_low*c.battery_capacity_wh,c.energy_reserve*c.battery_capacity_wh+route[0]+queue_wh)
                if world.meters[robot].battery.remaining_wh<floor+energy_for(c.idle_power,wait):
                    raise ValueError('charged idle robot cannot safely wait for the fleet')
                floors[robot]=floor;continue
            if robot in runner.members or robot in self.claims or robot in world.flow.carriers or robot in world.flow.busy_robots or robot in world.flow.outbound_claims or robot in world.flow.charging_robots or robot in world.flow.charging_requests:continue
            start=self._cell(robot,at);blocked=set();wait_until=at
            for other in self.robots:
                if other==robot:continue
                plan=world.table.get(other);size=world.flow.map.cell_size_meters
                endpoint=plan.trajectory.position_at(max(at,plan.trajectory.end_time))
                blocked.add((int(endpoint[0]//size),int(endpoint[1]//size)))
                if other in runner.members or other in self.claims or other in world.flow.carriers or other in world.flow.busy_robots:
                    wait_until=max(wait_until,plan.trajectory.end_time+c.drop_time+world.flow.processing_time)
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
    def _dispatch(self,world,at,runner):
        flow=world.flow;c=self.config
        if self.charge_pending:
            if any(self.charge_runner.phase[r]!='DONE' for r in self.charge_pending):return
            self.charge_pending.clear()
        # Finished approaches become actual protected lifts, only after the
        # real robot is at the claimed source and stock is still present.
        for robot in tuple(sorted(self.claims)):
            if robot in runner.members:continue
            cid,arrival,pickup,budget=self.claims[robot];cargo=flow.records[cid]
            plan=world.table.get(robot)
            if cargo.claimed_outbound_robot!=robot or plan is None:raise ValueError('claimed task lost its reservation')
            if at<arrival:continue
            remaining=tuple(s for s in plan.trajectory.segments if s.start_time>=pickup)
            future=Trajectory(remaining,plan.trajectory.position_at(at),at)
            self.tx.begin_outbound_lift(cid,robot,at,trajectory=future,to_charger_wh=budget,waiting_wh=0,charger_reachable=True)
            del self.claims[robot]
            runner.add(OperationExecution(self.tx,cid,robot,minimums=runner.minimums,to_charger_wh=budget,waiting_wh=0,charger_reachable=True))
        # A carrier may unload independently at its own available port.
        for cargo in sorted(flow.records.values(),key=lambda item:item.cargo_id):
            if cargo.state!='CARRIED_OUTBOUND' or cargo.robot in runner.members:continue
            robot=cargo.robot;budget=self.protected[robot][1]
            self.tx.begin_delivery_drop(cargo.cargo_id,robot,at,to_charger_wh=budget,waiting_wh=0,charger_reachable=True)
            runner.add(OperationExecution(self.tx,cargo.cargo_id,robot,minimums=runner.minimums,to_charger_wh=budget,waiting_wh=0,charger_reachable=True))
        while True:
            free=tuple(r for r in self.robots if r not in runner.members and r not in self.claims and r not in flow.carriers and r not in flow.busy_robots and r not in flow.charging_robots and r not in flow.outbound_claims)
            ready=[x for x in flow.records.values() if x.state=='STORED' and x.claimed_outbound_robot is None and x.pending_outbound_robot is None and at>=x.release_time]
            if not free or not ready:break
            total=sum(row.count('S') for row in flow.map.grid);tasks=[];edges=[];offers={}
            for cargo in ready:
                score=task_priority(kind='OUTBOUND',wait_seconds=at-cargo.release_time,queue_length=0,
                    inventory_fraction=len(flow.inventory)/total,unblocks=SerialInitialDispatcher._unblocks(self,flow,cargo),weights=self.weights)
                tasks.append(WaitingTask(cargo.cargo_id,score.points,at-cargo.release_time))
                for robot in free:
                    offer=self._offer(robot,cargo,at)
                    if offer is not None:
                        offers[(robot,cargo.cargo_id)]=offer
                        edges.append(FeasibleEdge(robot,cargo.cargo_id,offer[0].trajectory.end_time-at+c.drop_time))
            if not edges:break
            if c.assignment=='nearest':matching=nearest(free,tuple(Task(t.id,t.priority) for t in tasks),tuple(edges))
            else:matching=fair_hungarian(free,tuple(tasks),tuple(edges))
            scores={t.id:(t.wait_seconds,t.priority) for t in tasks}
            robot,cid=min(matching,key=lambda pair:(0 if scores[pair[1]][0]>=300 else 1,
                -scores[pair[1]][0] if scores[pair[1]][0]>=300 else 0,-scores[pair[1]][1],pair[1],pair[0]))
            proposal,arrival,pickup,budget,protected,bound=offers[(robot,cid)]
            plan=self.tx.commit_outbound_trip(proposal,at)
            self.claims[robot]=(cid,arrival,pickup,budget);self.protected[robot]=(protected,budget)
            self.assignments.append((at,robot,cid));self.paths[robot].append(plan.trajectory)
            self.task_intervals.append((cid,robot,at,arrival,pickup,plan.trajectory.end_time))
            runner.add(MotionExecution(world,robot,minimums=runner.minimums,end_at=arrival))
        remaining=[item for item in flow.records.values() if item.state not in ('DEPARTED','REJECTED')]
        if remaining and not runner.members and not self.claims and not any(item.state=='AT_OUTBOUND' for item in remaining):
            future=[item.release_time for item in remaining if item.state=='STORED' and item.release_time>at]
            if future:self._check_safe_wait(at,min(future));return
            if runner.engine.next_time==at:return
            runner.engine.stall('no safe concurrent task; charging, blocker or protected-route recovery unavailable')
