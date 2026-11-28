"""Domain state and explicit invariant checks; transitions are added in M2+."""
from dataclasses import dataclass, field
from math import isfinite

from gridfleet.map import WarehouseMap


@dataclass
class WorldState:
    warehouse_map: WarehouseMap
    cargo_ids: set[str]
    inventory: dict[tuple[int, int], str] = field(default_factory=dict)
    reservations: dict[tuple[int, int], str] = field(default_factory=dict)
    carriers: dict[str, str] = field(default_factory=dict)  # robot ID -> cargo ID
    energy_wh: dict[str, float] = field(default_factory=dict)
    battery_capacity_wh: float = 500.0
    time: float = 0.0

    def validate(self) -> None:
        self.warehouse_map.validate()
        if not isfinite(self.time) or self.time < 0:
            raise ValueError("time must be finite and nonnegative")
        if not isfinite(self.battery_capacity_wh) or self.battery_capacity_wh <= 0:
            raise ValueError("battery capacity must be finite and positive")
        if any(not isfinite(v) or v < 0 or v > self.battery_capacity_wh for v in self.energy_wh.values()):
            raise ValueError("robot energy outside capacity")
        for pos in self.inventory.keys() | self.reservations.keys():
            r, c = pos
            if not (0 <= r < self.warehouse_map.rows and 0 <= c < self.warehouse_map.cols) or self.warehouse_map.grid[r][c] != "S":
                raise ValueError(f"inventory or reservation outside STORAGE: {pos}")
        if self.inventory.keys() & self.reservations.keys():
            raise ValueError("inventory and reservation overlap")
        inventory = list(self.inventory.values())
        carried = list(self.carriers.values())
        reserved = list(self.reservations.values())
        if len(set(inventory + carried)) != len(inventory + carried):
            raise ValueError("cargo occurs at multiple physical locations")
        if len(set(reserved)) != len(reserved) or set(reserved) & set(inventory):
            raise ValueError("duplicate or already stored reservation")
        if not set(inventory + carried + reserved) <= self.cargo_ids:
            raise ValueError("unknown cargo")
