"""Immutable, validated scenario parameters (physical values in SI units)."""
from dataclasses import dataclass, fields
from math import isfinite


@dataclass(frozen=True)
class ScenarioConfig:
    seed: int = 42
    robot_count: int = 30
    assignment: str = 'hungarian'
    max_speed: float = 2.0
    acceleration: float = 0.5
    deceleration: float = 0.5
    direction_change_time: float = 1.0
    lift_time: float = 2.0
    drop_time: float = 2.0
    robot_length: float = 0.70
    robot_width: float = 0.70
    robot_height: float = 0.18
    pallet_length: float = 0.85
    pallet_width: float = 0.85
    pallet_clearance: float = 0.25
    cargo_total_height: float = 1.2
    lift_height: float = 0.08
    safety_margin: float = 0.05
    battery_capacity_wh: float = 500.0
    initial_soc: float = 1.0
    empty_power: float = 100.0
    loaded_power: float = 150.0
    idle_power: float = 10.0
    lift_drop_power: float = 200.0
    charging_power: float = 500.0
    charge_low: float = 0.2
    charge_target: float = 0.9
    energy_reserve: float = 0.05
    storage_candidate_batch: int = 20
    deadlock_wait: float = 10.0
    preempt_min_wait: float = 300.0
    preempt_min_gain: int = 500
    preempt_cooldown: float = 30.0
    max_local_recovery_attempts: int = 10
    recovery_fallback_attempts: int = 80
    initial_avoid_radius: int = 5
    outbound_processing_time: float = 2.0
    inbound_queue_capacity: int | None = None
    inbound_queue_capacities: tuple[tuple[str,int | None], ...] = ()
    time_safety_buffer: float = 0.01

    def __post_init__(self):
        integer_fields = ('robot_count', 'storage_candidate_batch', 'max_local_recovery_attempts', 'initial_avoid_radius')
        if type(self.seed) is not int or any(type(getattr(self, n)) is not int or getattr(self, n) <= 0 for n in integer_fields):
            raise ValueError('seed must be integer and counts positive integers')
        if type(self.recovery_fallback_attempts) is not int or self.recovery_fallback_attempts<0:
            raise ValueError('fallback recovery attempts must be a nonnegative integer')
        if type(self.preempt_min_gain) is not int or not 1<=self.preempt_min_gain<=10000:
            raise ValueError('preemption gain must be an integer in [1,10000]')
        if self.inbound_queue_capacity is not None and (type(self.inbound_queue_capacity) is not int or self.inbound_queue_capacity < 0):
            raise ValueError('inbound queue capacity must be nonnegative or unlimited')
        if not isinstance(self.inbound_queue_capacities,tuple):
            raise ValueError('per-port queue capacities must be immutable')
        seen=set()
        for entry in self.inbound_queue_capacities:
            if not isinstance(entry,tuple) or len(entry)!=2:
                raise ValueError('invalid per-port queue capacity')
            port,value=entry
            if not isinstance(port,str) or not port or port.strip()!=port or port in seen or (value is not None and (type(value) is not int or value<0)):
                raise ValueError('invalid or duplicate per-port queue capacity')
            seen.add(port)
        if self.assignment not in ('hungarian', 'nearest'):
            raise ValueError('unknown assignment strategy')
        excluded = set(integer_fields) | {'seed', 'assignment', 'preempt_min_gain', 'inbound_queue_capacity', 'inbound_queue_capacities', 'recovery_fallback_attempts'}
        for item in fields(self):
            if item.name in excluded:
                continue
            value = getattr(self, item.name)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not isfinite(value):
                raise ValueError(f'{item.name} must be finite')
        strictly_positive = ('max_speed', 'acceleration', 'deceleration', 'robot_length', 'robot_width',
                             'robot_height', 'pallet_length', 'pallet_width', 'pallet_clearance',
                             'cargo_total_height', 'battery_capacity_wh', 'charging_power', 'time_safety_buffer')
        if any(getattr(self, n) <= 0 for n in strictly_positive):
            raise ValueError('physical dimensions, speeds, capacity and safety buffer must be positive')
        nonnegative = ('direction_change_time', 'lift_time', 'drop_time', 'lift_height', 'safety_margin',
                       'empty_power', 'loaded_power', 'idle_power', 'lift_drop_power', 'deadlock_wait', 'preempt_min_wait', 'preempt_cooldown', 'outbound_processing_time')
        if any(getattr(self, n) < 0 for n in nonnegative):
            raise ValueError('time, power and margin parameters must be nonnegative')
        if not 0 <= self.charge_low < self.charge_target <= 1 or not 0 <= self.energy_reserve < 1 or not 0 <= self.initial_soc <= 1:
            raise ValueError('invalid energy configuration')
        if self.robot_height + self.safety_margin > self.pallet_clearance:
            raise ValueError('robot and safety margin cannot pass below configured pallet clearance')

    def queue_capacities(self, port_ids):
        ports=set(port_ids); overrides=dict(self.inbound_queue_capacities)
        if not set(overrides)<=ports:raise ValueError('queue capacity references unknown inbound port')
        return {port:overrides.get(port,self.inbound_queue_capacity) for port in ports}
