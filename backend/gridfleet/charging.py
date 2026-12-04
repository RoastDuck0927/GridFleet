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
        self._scheduled={};self._session_versions={}

    def _check(self,robot,at):
        self.flow.validate()
        if robot not in self.meters:raise ValueError('unknown robot')
        meter=self.meters[robot]
        if self.flow.time!=at or self.table.now!=at or meter.time!=at:
            raise ValueError('charging component clocks differ')
        if robot in self.flow.carriers or robot in self.flow.busy_robots or robot in self.flow.outbound_claims or robot in self.flow.inbound_claims:
            raise ValueError('charging requires an empty, non-operating robot')
        return meter

    def enter(self,robot,station_id,at):
        meter=self._check(robot,at)
        if meter.state not in ('IDLE','WAIT') or robot in self.flow.charging_robots or robot in self.flow.charging_requests or station_id in self.flow.charging_robots.values() or station_id in self.flow.charging_grants:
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
        scheduled=self._scheduled.pop(robot,None)
        if scheduled is not None:
            runner,key,version=scheduled;runner.engine.set_version(key,version+1)
            self._session_versions[robot]=version+1

    def release_after_exit(self,robot,station_id,at,*,exit_budget):
        meter=self._check(robot,at);station=self.stations[station_id]
        if self.flow.charging_robots.get(robot)!=station_id:raise ValueError('charging ownership mismatch')
        station.release_after_exit(robot,meter,table=self.table,at=at,loaded=False,**exit_budget)
        del self.flow.charging_robots[robot]

    def plan_exit(self,robot,station_id,target,at,*,exit_budget):
        """Stop charging and reserve an empty path without releasing the berth."""
        from math import isfinite
        from gridfleet.dstar import for_task
        from gridfleet.energy import trajectory_energy
        from gridfleet.motion import build_trajectory
        meter=self._check(robot,at);station=self.stations[station_id];config=meter.config
        required={'task_wh','to_charger_wh','waiting_wh','reserve_fraction','charger_reachable'}
        if not isinstance(exit_budget,dict) or set(exit_budget)!=required or exit_budget['reserve_fraction']<config.energy_reserve:
            raise ValueError('exit requires the full safe energy budget')
        if self.table.time_buffer<config.time_safety_buffer or self.table.half_row<config.robot_length/2+config.safety_margin or self.table.half_col<config.robot_width/2+config.safety_margin:
            raise ValueError('reservation safety envelope does not match scenario')
        if self.flow.charging_robots.get(robot)!=station_id or station.occupant!=robot or meter.state not in ('CHARGING','IDLE') or meter._station is not station:
            raise ValueError('robot must own its occupied charging station')
        if not isinstance(target,tuple) or len(target)!=2 or any(type(x) is not int for x in target) or not (0<=target[0]<self.flow.map.rows and 0<=target[1]<self.flow.map.cols) or self.flow.map.grid[target[0]][target[1]] not in 'AS':
            raise ValueError('exit target must be a traversable non-facility cell')
        path=for_task(self.flow.map,station.cell,target,loaded=False,inventory=set(self.flow.inventory),allowed_facilities=frozenset({station_id})).path()
        if path is None:raise ValueError('no charging exit path')
        trajectory=build_trajectory(path,cell_size=self.flow.map.cell_size_meters,acceleration=config.acceleration,
            deceleration=config.deceleration,max_speed=config.max_speed,direction_change_time=config.direction_change_time,start_time=at)
        cost=trajectory_energy(trajectory,move_power_w=config.empty_power,idle_power_w=config.idle_power)
        total=dict(exit_budget);total['task_wh']+=cost
        if not meter.battery.can_accept(**total):raise ValueError('insufficient energy for safe charging exit')
        forbidden={(r,c) for r,row in enumerate(self.flow.map.grid) for c,k in enumerate(row)
                   if k=='X' or (k in 'IOC' and (r,c)!=station.cell)}
        proposal=self.table.propose_at_stop(robot,trajectory,at,blocked_cells=forbidden)
        endings=[item.end for item in proposal.intervals if item.cell==station.cell and item.end>at]
        if not endings or any(not isfinite(x) for x in endings):raise ValueError('exit does not clear the station')
        clearance=max(endings);old=self.table.get(robot)
        previous=(meter.battery,meter.time,meter.state,meter.state_since,meter._station,meter._charge_table)
        try:
            plan=self.table.commit_proposal(proposal,blocked_cells=forbidden)
            if meter.state=='CHARGING':self.stop(robot,at,exit_budget=total)
            return plan,clearance
        except Exception:
            self.table._plans[robot]=old
            meter.battery,meter.time,meter.state,meter.state_since,meter._station,meter._charge_table=previous
            raise

    def schedule_charge(self,runner,robot,station_id,at,*,target_soc,exit_budget):
        """Start physical charging and schedule its real target-time event."""
        from gridfleet.shared_execution import SharedExecution
        if not isinstance(runner,SharedExecution) or runner.clock.flow is not self.flow or runner.clock.table is not self.table or runner.clock.meters.get(robot) is not self.meters.get(robot) or runner.engine.status not in ('CREATED','RUNNING','PAUSED') or runner.engine.time!=at or robot in runner.members:
            raise ValueError('charging requires the synchronized shared runner')
        meter=self._check(robot,at);station=self.stations[station_id]
        if robot in self._scheduled:raise ValueError('robot already has a scheduled charge session')
        key='charge-session:'+robot
        if key in runner.clock.meters or (key in runner.engine.versions and robot not in self._session_versions):raise ValueError('charging event namespace conflict')
        duration=meter.battery.charge_time_to(target_soc,station.power_w)
        if not isinstance(exit_budget,dict) or set(exit_budget)!={'task_wh','to_charger_wh','waiting_wh','reserve_fraction','charger_reachable'}:
            raise ValueError('complete exit energy budget required')
        # Validate against the target battery before occupying the station,
        # and recheck the actual battery at the completion event.
        from gridfleet.energy import Battery
        if exit_budget['reserve_fraction']<meter.config.energy_reserve or not Battery(meter.battery.capacity_wh,target_soc*meter.battery.capacity_wh).can_accept(**exit_budget):
            raise ValueError('target charge cannot satisfy the exit budget')
        old=(meter.battery,meter.time,meter.state,meter.state_since,meter._station,meter._charge_table)
        entered=False
        try:
            if self.flow.charging_robots.get(robot)!=station_id or station.occupant!=robot:
                self.enter(robot,station_id,at);entered=True
            self.start(robot,station_id,at)
            version=self._session_versions.get(robot,0)+1
            runner.engine.set_version(key,version);self._session_versions[robot]=version
            self._scheduled[robot]=(runner,key,version)
            def finish(world,when,shared):self.stop(robot,when,exit_budget=exit_budget)
            return runner.schedule_action(at+duration,0,finish,entity=key,version=version,
                event_kind='CHARGE_COMPLETE',event_payload={'robotId':robot,'stationId':station_id,'targetSoc':target_soc})
        except Exception:
            self._scheduled.pop(robot,None)
            if entered:
                station.occupant=None;self.flow.charging_robots.pop(robot,None)
            meter.battery,meter.time,meter.state,meter.state_since,meter._station,meter._charge_table=old
            raise
