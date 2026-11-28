"""Atomic logical clock and fleet-energy advancement for a single writer."""
from math import isfinite
from gridfleet.energy import EnergyMeter
from gridfleet.flow import CargoFlow
from gridfleet.inventory_time import InventoryTimeline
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
        if (table.rows,table.cols,table.cell_size)!=(flow.map.rows,flow.map.cols,flow.map.cell_size_meters):raise ValueError('map mismatch')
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
        # Preflight every energy ledger before any component clock moves.
        prepared={robot:meter.preview_at(after,minimum_remaining_wh=minimums[robot]) for robot,meter in self.meters.items()}
        previous={robot:(meter.battery,meter.time) for robot,meter in self.meters.items()}
        try:
            self.flow.advance_to(after);self.table.advance_to(after)
            if self.inventory is not None:self.inventory.advance_to(after)
            for robot,meter in self.meters.items():meter.battery=prepared[robot];meter.time=float(after)
        except Exception:
            # A clock advance is the only mutation in this block. Restore every
            # component if an unexpected failure occurs before completion.
            self.flow.time=before;self.table.now=before
            if self.inventory is not None:self.inventory.now=before
            for robot,meter in self.meters.items():meter.battery,meter.time=previous[robot]
            raise
