"""Configuration values are immutable once a scenario is created."""
from dataclasses import dataclass
from math import isfinite


@dataclass(frozen=True)
class ScenarioConfig:
    seed: int = 42
    robot_count: int = 30
    assignment: str = 'hungarian'
    battery_capacity_wh: float = 500.0
    charge_low: float = 0.2
    charge_target: float = 0.9
    energy_reserve: float = 0.05

    def __post_init__(self):
        if type(self.seed) is not int or type(self.robot_count) is not int or self.robot_count <= 0:
            raise ValueError('seed must be integer and robot_count positive integer')
        if self.assignment not in ('hungarian', 'nearest'):
            raise ValueError('unknown assignment strategy')
        vals = (self.battery_capacity_wh, self.charge_low, self.charge_target, self.energy_reserve)
        if any(isinstance(x, bool) or not isinstance(x, (int, float)) or not isfinite(x) for x in vals):
            raise ValueError('energy parameters must be finite numbers')
        if self.battery_capacity_wh <= 0 or not 0 <= self.charge_low < self.charge_target <= 1 or not 0 <= self.energy_reserve < 1:
            raise ValueError('invalid energy configuration')
