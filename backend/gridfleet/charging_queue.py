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
        self.tx=transactions;self.coordinator=coordinator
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
