"""Single-writer coordination of charging resource and cargo ownership."""
from gridfleet.energy import ChargingStation,EnergyMeter
from gridfleet.flow import CargoFlow
from gridfleet.reservations import ReservationTable

class ChargingCoordinator:
    def __init__(self,flow: CargoFlow,table: ReservationTable,meters: dict[str,EnergyMeter],stations: dict[str,ChargingStation]):
        if not isinstance(flow,CargoFlow) or not isinstance(table,ReservationTable) or table.warehouse_map!=flow.map:
            raise ValueError('invalid charging world')
        if set(meters)!=set(table.robot_ids()) or any(not isinstance(m,EnergyMeter) or m.robot_id!=rid for rid,m in meters.items()):
            raise ValueError('energy meters must match registered robots')
        if any(not isinstance(station,ChargingStation) or station.id!=sid or station.map!=flow.map for sid,station in stations.items()):
            raise ValueError('invalid charging stations')
        self.flow=flow;self.table=table;self.meters=dict(meters);self.stations=dict(stations)

    def _check(self,robot,at):
        self.flow.validate()
        if robot not in self.meters:raise ValueError('unknown robot')
        meter=self.meters[robot]
        if self.flow.time!=at or self.table.now!=at or meter.time!=at:
            raise ValueError('charging component clocks differ')
        if robot in self.flow.carriers or robot in self.flow.busy_robots:
            raise ValueError('charging requires an empty, non-operating robot')
        return meter

    def enter(self,robot,station_id,at):
        meter=self._check(robot,at)
        if meter.state not in ('IDLE','WAIT') or robot in self.flow.charging_robots or station_id in self.flow.charging_robots.values():
            raise ValueError('robot or charging station is unavailable')
        self.stations[station_id].enter(robot,loaded=False,table=self.table,at=at)
        self.flow.charging_robots[robot]=station_id

    def start(self,robot,station_id,at):
        meter=self._check(robot,at);station=self.stations[station_id]
        if self.flow.charging_robots.get(robot)!=station_id:raise ValueError('charging ownership mismatch')
        meter.transition('CHARGING',at,station=station,loaded=False,table=self.table)

    def stop(self,robot,at,*,exit_budget):
        meter=self._check(robot,at)
        if meter.state!='CHARGING':raise ValueError('robot is not charging')
        meter.transition('IDLE',at,exit_budget=exit_budget)

    def release_after_exit(self,robot,station_id,at,*,exit_budget):
        meter=self._check(robot,at);station=self.stations[station_id]
        if self.flow.charging_robots.get(robot)!=station_id:raise ValueError('charging ownership mismatch')
        station.release_after_exit(robot,meter,table=self.table,at=at,loaded=False,**exit_budget)
        del self.flow.charging_robots[robot]
