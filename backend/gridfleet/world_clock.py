"""Atomic logical clock and fleet-energy advancement for a single writer."""
from math import isfinite
from gridfleet.energy import EnergyMeter
from gridfleet.flow import CargoFlow
from gridfleet.inventory_time import InventoryTimeline
from gridfleet.motion import validate_kinematics
from gridfleet.reservations import ReservationTable

class WorldClock:
    def __init__(self,flow: CargoFlow,table: ReservationTable,meters: dict[str,EnergyMeter],
                 inventory: InventoryTimeline | None = None):
        if not isinstance(flow,CargoFlow) or not isinstance(table,ReservationTable) or not isinstance(meters,dict):
            raise ValueError('invalid world clock components')
        if inventory is not None and not isinstance(inventory,InventoryTimeline):raise ValueError('invalid inventory clock')
        if set(meters)!=set(table.robot_ids()) or any(not isinstance(x,EnergyMeter) for x in meters.values()):
            raise ValueError('energy meters must correspond to reserved robots')
        if len({id(x) for x in meters.values()})!=len(meters):raise ValueError('duplicate energy meter')
        if table.warehouse_map!=flow.map:raise ValueError('map mismatch')
        if inventory is not None and inventory.map!=flow.map:raise ValueError('inventory map mismatch')
        self.flow=flow;self.table=table;self.meters=dict(meters);self.inventory=inventory
        self._check_clocks(flow.time);self._check_inventory(flow.time)

    def _check_inventory(self,at):
        if self.inventory is None:return
        active={item.cell:item.cargo_id for item in self.inventory.intervals if item.start<=at<item.end}
        if active!=self.flow.inventory:raise ValueError('inventory timeline and world state disagree')

    def _check_clocks(self,at):
        if set(self.meters)!=set(self.table.robot_ids()) or self.table.now!=at or any(m.time!=at for m in self.meters.values()) or (self.inventory is not None and self.inventory.now!=at):
            raise ValueError('world component clocks differ')

    def advance(self,before: float,after: float,*,minimums: dict[str,float]):
        if any(isinstance(x,bool) or not isinstance(x,(int,float)) or not isfinite(x) for x in (before,after)) or before!=self.flow.time or after<before:
            raise ValueError('invalid logical time advance')
        self._check_clocks(before);self.flow.validate();self._check_inventory(before)
        if self.inventory is not None and any(before<item.start<after for item in self.inventory.intervals):
            raise ValueError('cannot skip a planned inventory change')
        if not isinstance(minimums,dict) or set(minimums)!=set(self.meters):
            raise ValueError('a current energy safety minimum is required for every robot')
        if not (set(self.flow.outbound_claims)|set(self.flow.inbound_claims)|set(self.flow.charging_requests))<=set(self.meters):raise ValueError('claimed or charging-requested robot has no energy meter')
        claims={item.claimed_outbound_robot:item for item in self.flow.records.values() if item.claimed_outbound_robot is not None}
        inbound_claims={item.claimed_inbound_robot:item for item in self.flow.records.values() if item.claimed_inbound_robot is not None}
        pending_lifts={item.pending_outbound_robot:item for item in self.flow.records.values() if item.pending_outbound_robot is not None}
        pending_inbounds={item.pending_inbound_robot:item for item in self.flow.records.values() if item.pending_inbound_robot is not None}
        pending_crossdock={item.pending_robot:item for item in self.flow.records.values() if item.pending_robot is not None}
        pending_drops={item.robot:item for item in self.flow.records.values() if item.pending_drop_until is not None}
        pending_deliveries={item.robot:item for item in self.flow.records.values() if item.pending_delivery_until is not None}
        distances={robot:0.0 for robot in self.meters}
        for robot,meter in self.meters.items():
            plan=self.table.get(robot)
            if plan is None or plan.effective_time>before:
                raise ValueError('robot has no current committed trajectory')
            validate_kinematics(plan.trajectory,meter.config)
            if self.table.half_row<meter.config.robot_length/2+meter.config.safety_margin or self.table.half_col<meter.config.robot_width/2+meter.config.safety_margin:
                raise ValueError('reservation baseline is smaller than robot safety envelope')
            for station,granted in self.flow.charging_grants.items():
                if granted==robot and plan.version!=self.flow.charging_grant_versions[station]:
                    raise ValueError('charging approach reservation version is stale')
            if robot in inbound_claims and plan.version!=inbound_claims[robot].claimed_inbound_version:
                raise ValueError("inbound claim reservation version is stale")
            if robot in claims and plan.version!=claims[robot].claimed_outbound_version:
                raise ValueError('outbound claim reservation version is stale')
            if robot in pending_crossdock:
                item=pending_crossdock[robot]
                if meter.state!='LIFT' or plan.version!=item.pending_plan_version or plan.locked_until<item.pending_until or after>item.pending_until:
                    raise ValueError('pending cross-dock lift must complete at its protected event')
            if robot in pending_inbounds:
                item=pending_inbounds[robot]
                if meter.state!='LIFT' or plan.version!=item.pending_inbound_version or plan.locked_until<item.pending_inbound_until or after>item.pending_inbound_until:
                    raise ValueError('pending inbound lift must complete at its protected event')
            if robot in pending_lifts:
                item=pending_lifts[robot]
                if meter.state!='LIFT' or plan.version!=item.pending_outbound_version or plan.locked_until<item.pending_outbound_until or after>item.pending_outbound_until:
                    raise ValueError('pending outbound lift must complete at its protected event')
            if robot in pending_drops:
                item=pending_drops[robot]
                if meter.state!='DROP' or plan.version!=item.pending_drop_version or plan.locked_until<item.pending_drop_until or after>item.pending_drop_until:
                    raise ValueError('pending storage drop must complete at its protected event')
            if robot in pending_deliveries:
                item=pending_deliveries[robot]
                if meter.state!='DROP' or plan.version!=item.pending_delivery_version or plan.locked_until<item.pending_delivery_until or after>item.pending_delivery_until:
                    raise ValueError('pending outbound delivery must complete at its protected event')
            carrier=robot in self.flow.carriers
            if meter.state=='CHARGING' and (meter._station is None or self.flow.charging_robots.get(robot)!=meter._station.id):
                raise ValueError('charging energy state disagrees with world occupancy')
            if robot in self.flow.charging_robots and meter.state in ('LIFT','DROP','LOADED_MOVE'):
                raise ValueError('charging robot cannot carry or handle cargo')
            if meter.state in ('LIFT','DROP') and (plan.effective_time>meter.state_since or plan.locked_until<after):
                raise ValueError('atomic operation does not have a protected reservation')
            if carrier:
                required_row=max(meter.config.robot_length,meter.config.pallet_length)/2+meter.config.safety_margin
                required_col=max(meter.config.robot_width,meter.config.pallet_width)/2+meter.config.safety_margin
                if plan.half_row<required_row or plan.half_col<required_col:
                    raise ValueError('loaded robot lacks a cargo-sized safety envelope')
            if after>before:
                active=[segment for segment in plan.trajectory.segments if segment.start_time<after and segment.end_time>before]
                moving=meter.state in ('EMPTY_MOVE','LOADED_MOVE')
                if moving:
                    if robot in self.flow.busy_robots or (meter.state=='LOADED_MOVE')!=carrier:
                        raise ValueError('motion load or atomic operation state mismatch')
                    if len(active)!=1 or active[0].start_time>before or active[0].end_time<after:
                        raise ValueError('motion energy state does not cover the whole trajectory segment')
                    p0=plan.trajectory.position_at(before);p1=plan.trajectory.position_at(after)
                    distances[robot]=sum(abs(a-b) for a,b in zip(p0,p1))
                elif active:
                    raise ValueError('stationary energy state conflicts with planned motion')
        # Preflight every energy ledger before any component clock moves.
        prepared={robot:meter.preview_at(after,minimum_remaining_wh=minimums[robot]) for robot,meter in self.meters.items()}
        previous={robot:meter._accounting_snapshot() for robot,meter in self.meters.items()}
        try:
            self.flow.advance_to(after);self.table.advance_to(after)
            if self.inventory is not None:self.inventory.advance_to(after)
            for robot,meter in self.meters.items():meter._commit_preview(prepared[robot],after,distance_m=distances[robot])
        except Exception:
            # A clock advance is the only mutation in this block. Restore every
            # component if an unexpected failure occurs before completion.
            self.flow.time=before;self.table.now=before
            if self.inventory is not None:self.inventory.now=before
            for robot,meter in self.meters.items():meter._restore_accounting(previous[robot])
            raise
