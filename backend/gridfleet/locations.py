"""Cargo-location ledger and its consistency checks, with no implicit transitions."""
from dataclasses import dataclass
from enum import Enum

from gridfleet.world import WorldState


class LocationKind(str, Enum):
    NOT_ARRIVED = 'NOT_ARRIVED'
    EXTERNAL_QUEUE = 'EXTERNAL_QUEUE'
    INBOUND = 'INBOUND'
    STORED = 'STORED'
    CARRIED = 'CARRIED'
    OUTBOUND = 'OUTBOUND'
    DEPARTED = 'DEPARTED'
    REJECTED = 'REJECTED'


@dataclass(frozen=True)
class CargoLocation:
    kind: LocationKind
    resource: str | tuple[int, int] | None = None


def validate_ledger(world: WorldState, locations: dict[str, CargoLocation]) -> None:
    """Require exactly one recorded location for every cargo, consistent with indexes."""
    world.validate()
    if set(locations) != world.cargo_ids:
        raise ValueError('ledger must contain exactly the known cargo IDs')
    inventory = {cargo: cell for cell, cargo in world.inventory.items()}
    carriers = {cargo: robot for robot, cargo in world.carriers.items()}
    facilities = {f.id: f.type for f in world.warehouse_map.facilities}
    occupied_inbound, occupied_outbound = set(), set()
    for cargo, loc in locations.items():
        if not isinstance(loc, CargoLocation) or not isinstance(loc.kind, LocationKind):
            raise ValueError(f'invalid location for {cargo}')
        if loc.kind == LocationKind.STORED:
            if cargo not in inventory or loc.resource != inventory[cargo]:
                raise ValueError(f'inventory mismatch for {cargo}')
        elif cargo in inventory:
            raise ValueError(f'{cargo} appears in inventory and elsewhere')
        if loc.kind == LocationKind.CARRIED:
            if cargo not in carriers or loc.resource != carriers[cargo]:
                raise ValueError(f'carrier mismatch for {cargo}')
        elif cargo in carriers:
            raise ValueError(f'{cargo} appears on a carrier and elsewhere')
        if loc.kind in (LocationKind.INBOUND, LocationKind.EXTERNAL_QUEUE):
            if not isinstance(loc.resource, str) or facilities.get(loc.resource) != 'INBOUND':
                raise ValueError(f'invalid inbound port for {cargo}')
            if loc.kind == LocationKind.INBOUND:
                if loc.resource in occupied_inbound:
                    raise ValueError(f'inbound port occupied twice: {loc.resource}')
                occupied_inbound.add(loc.resource)
        elif loc.kind == LocationKind.OUTBOUND:
            if not isinstance(loc.resource, str) or facilities.get(loc.resource) != 'OUTBOUND':
                raise ValueError(f'invalid outbound port for {cargo}')
            if loc.resource in occupied_outbound:
                raise ValueError(f'outbound port occupied twice: {loc.resource}')
            occupied_outbound.add(loc.resource)
        elif loc.kind in (LocationKind.NOT_ARRIVED, LocationKind.DEPARTED, LocationKind.REJECTED):
            if loc.resource is not None:
                raise ValueError(f'unexpected resource for {cargo}')
    for cell, cargo in world.reservations.items():
        if locations[cargo].kind not in (LocationKind.EXTERNAL_QUEUE, LocationKind.INBOUND, LocationKind.CARRIED):
            raise ValueError(f'invalid reservation for {cargo} at {cell}')
