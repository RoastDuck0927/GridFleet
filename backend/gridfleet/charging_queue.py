"""FIFO charging-station approach grants for a single-writer world.

A grant reserves the real approach trajectory. The station becomes physically
occupied only when the granted robot arrives; it remains occupied until the
existing charging coordinator verifies actual exit clearance.
"""
from collections import deque
from gridfleet.charging import ChargingCoordinator
from gridfleet.world_transactions import WorldTransactions

class ChargingQueue:
    def __init__(self,transactions: WorldTransactions,coordinator: ChargingCoordinator):
        if not isinstance(transactions,WorldTransactions) or not isinstance(coordinator,ChargingCoordinator):
            raise ValueError('world transactions and charging coordinator required')
        if transactions.clock.flow is not coordinator.flow or transactions.clock.table is not coordinator.table or any(transactions.clock.meters.get(r) is not m for r,m in coordinator.meters.items()):
            raise ValueError('charging queue components do not share a world')
        self.tx=transactions;self.coordinator=coordinator;self._runner=None
        self.queues={station:deque() for station in coordinator.stations}
    @property
    def grants(self):return self.coordinator.flow.charging_grants
    def request(self,robot,station_id,at):
        self.tx.clock._check_clocks(at);self.tx.clock._check_inventory(at)
        self.coordinator._check(robot,at)
        if station_id not in self.queues or robot in self.coordinator.flow.charging_robots or robot in self.grants.values() or any(robot in q for q in self.queues.values()):
            raise ValueError('invalid or duplicate charging request')
        meter=self.coordinator.meters[robot]
        if meter.state not in ('IDLE','WAIT'):raise ValueError('charging requester must be stopped and idle')
        plan=self.coordinator.table.get(robot)
        if plan is None or abs(plan.trajectory.velocity_at(at))>1e-10:raise ValueError('charging requester is moving')
        self.queues[station_id].append(robot);self.coordinator.flow.charging_requests[robot]=station_id
        try:self.coordinator.flow.validate()
        except Exception:
            self.queues[station_id].pop();del self.coordinator.flow.charging_requests[robot]
            raise
    def cancel_waiting(self,robot,station_id,at):
        self.tx.clock._check_clocks(at);self.coordinator._check(robot,at)
        if station_id not in self.queues or robot not in self.queues[station_id]:raise ValueError('no waiting charging request')
        index=self.queues[station_id].index(robot)
        self.queues[station_id].remove(robot);del self.coordinator.flow.charging_requests[robot]
        try:self.coordinator.flow.validate()
        except Exception:
            self.queues[station_id].insert(index,robot);self.coordinator.flow.charging_requests[robot]=station_id
            raise
    def grant_next(self,station_id,at):
        clock=self.tx.clock;clock._check_clocks(at);clock._check_inventory(at);clock.flow.validate()
        if station_id not in self.queues or not self.queues[station_id]:raise ValueError('charging queue is empty')
        station=self.coordinator.stations[station_id]
        if station.occupant is not None or station_id in self.grants:raise ValueError('charging station is already occupied or granted')
        robot=self.queues[station_id][0];self.coordinator._check(robot,at)
        blocked=set();size=clock.flow.map.cell_size_meters
        for other in clock.table.robot_ids()-{robot}:
            plan=clock.table.get(other);position=plan.trajectory.position_at(at)
            if abs(plan.trajectory.velocity_at(at))<=1e-10:
                blocked.add((int(position[0]//size),int(position[1]//size)))
        old=clock.table.get(robot)
        try:
            self.grants[station_id]=robot;clock.flow.charging_grant_versions[station_id]=old.version+1
            plan=self.tx.plan_empty_trip(robot,station.cell,at,to_charger_wh=0,waiting_wh=0,charger_reachable=True,extra_blocked=blocked,charging_request_station=station_id)
            self.queues[station_id].popleft()
            return robot,plan
        except Exception:
            self.grants.pop(station_id,None);clock.flow.charging_grant_versions.pop(station_id,None)
            if old is not None:clock.table._plans[robot]=old
            raise
    def arrive(self,robot,station_id,at):
        self.tx.clock._check_clocks(at);self.tx.clock._check_inventory(at)
        plan=self.tx.clock.table.get(robot)
        if self.grants.get(station_id)!=robot or plan is None or plan.version!=self.coordinator.flow.charging_grant_versions.get(station_id):
            raise ValueError('robot does not hold a current station grant')
        flow=self.coordinator.flow;station=self.coordinator.stations[station_id]
        version=flow.charging_grant_versions[station_id]
        del flow.charging_requests[robot];del self.grants[station_id];del flow.charging_grant_versions[station_id]
        try:
            self.coordinator.enter(robot,station_id,at);flow.validate()
        except Exception:
            if station.occupant==robot:station.occupant=None
            flow.charging_robots.pop(robot,None);flow.charging_requests[robot]=station_id;self.grants[station_id]=robot;flow.charging_grant_versions[station_id]=version
            raise

    def waiting_minimums(self,at,base):
        """Conservatively retain energy for each requested vehicle to reach its station.

        Actual queue waiting consumes energy in the shared clock; an advance
        that would cross this floor is rejected instead of stranding a vehicle.
        """
        from gridfleet.dstar import for_task
        from gridfleet.energy import energy_for,trajectory_energy
        from gridfleet.motion import MotionProfile,build_trajectory
        from gridfleet.occupancy import coverage
        from gridfleet.charging_clearance import verified_granted_approaches
        clock=self.tx.clock;clock._check_clocks(at);clock.flow.validate()
        if not isinstance(base,dict) or set(base)!=set(clock.meters):raise ValueError('energy floor required for every robot')
        result=dict(base);size=clock.flow.map.cell_size_meters
        for robot,station_id in clock.flow.charging_requests.items():
            meter=clock.meters[robot];config=meter.config;plan=clock.table.get(robot)
            reserve=config.energy_reserve*meter.battery.capacity_wh
            if clock.flow.charging_grants.get(station_id)==robot:
                seconds=max(0,plan.trajectory.end_time-at)
                needed=energy_for(max(config.empty_power,config.idle_power),seconds)
            else:
                position=plan.trajectory.position_at(at);start=(int(position[0]//size),int(position[1]//size))
                center=((start[0]+.5)*size,(start[1]+.5)*size)
                if position!=center or abs(plan.trajectory.velocity_at(at))>1e-10:raise ValueError('waiting charging robot must be stopped')
                station=self.coordinator.stations[station_id];goal=station.cell
                allowed=frozenset(f.id for f in clock.flow.map.facilities if (f.row,f.col) in (start,goal))
                occupied={}
                for other in clock.table.robot_ids()-{robot}:
                    other_plan=clock.table.get(other)
                    if abs(other_plan.trajectory.velocity_at(at))<=1e-10:
                        occupied[other]={item.cell for item in other_plan.intervals if item.start<=at<item.end and item.cell!=goal}
                def route(blocked):
                    planner=for_task(clock.flow.map,start,goal,loaded=False,inventory=set(clock.flow.inventory),allowed_facilities=allowed)
                    planner.update_blocked(add=blocked);path=planner.path()
                    if path is None:return None,'waiting robot has no safe path to its requested charger'
                    trip=build_trajectory(path,cell_size=size,acceleration=config.acceleration,deceleration=config.deceleration,
                        max_speed=config.max_speed,direction_change_time=config.direction_change_time,start_time=at)
                    footprint=coverage(trip,clock.flow.map.rows,clock.flow.map.cols,cell_size=size,
                        half_row=config.robot_length/2+config.safety_margin,half_col=config.robot_width/2+config.safety_margin,time_buffer=config.time_safety_buffer)
                    if any(item.cell in blocked for item in footprint):return None,'waiting charger path intersects a stationary vehicle'
                    return trip,None
                trajectory,reason=route(set().union(*occupied.values()))
                wait=0
                if trajectory is None:
                    # A temporarily stopped vehicle may already hold a real,
                    # versioned trajectory to this station. Forecast clearance
                    # only until its verified finish; all other blockers remain.
                    active=verified_granted_approaches(clock,self._runner,self.coordinator.stations,at)
                    holder=clock.flow.charging_grants.get(station_id)
                    if holder not in occupied or holder not in active or active[holder][0]!=station_id:
                        raise ValueError(reason)
                    trajectory,_=route(set().union(*(cells for other,cells in occupied.items() if other!=holder)))
                    if trajectory is None:raise ValueError(reason)
                    ahead=list(self.queues[station_id]).index(robot)
                    step=MotionProfile.build(size,config.acceleration,config.deceleration,config.max_speed).duration+config.direction_change_time
                    service=2*clock.flow.map.rows*clock.flow.map.cols*step+config.charge_target*config.battery_capacity_wh/config.charging_power*3600
                    wait=active[holder][1]-at+(ahead+1)*service
                needed=trajectory_energy(trajectory,move_power_w=config.empty_power,idle_power_w=config.idle_power)+energy_for(config.idle_power,wait)
            result[robot]=max(result[robot],reserve+needed)
            if meter.battery.remaining_wh<result[robot]:raise ValueError('waiting robot cannot safely reach charger')
        return result

    def bind_runner(self,runner,*,base_minimums):
        """Keep queue safety floors synchronized at every shared event batch."""
        from gridfleet.shared_execution import SharedExecution
        if not isinstance(runner,SharedExecution) or runner.clock is not self.tx.clock or runner.engine.status not in ('CREATED','RUNNING','PAUSED'):
            raise ValueError('active shared runner for this charging world required')
        if getattr(runner,'_charging_queue',None) is not None:raise ValueError('runner already has a charging queue')
        base=dict(base_minimums);self._runner=runner
        try:runner.add_floor_provider(lambda world,at,shared:self.waiting_minimums(at,base))
        except Exception:
            self._runner=None
            raise
        runner._charging_queue=self
