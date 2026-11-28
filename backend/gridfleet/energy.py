"""Wh accounting and conservative task energy budgeting."""
from dataclasses import dataclass
from math import isfinite


def _finite(value,name):
    if isinstance(value,bool) or not isinstance(value,(int,float)) or not isfinite(value):
        raise ValueError(f'{name} must be finite')
    return float(value)


def energy_for(power_w, duration_s):
    power=_finite(power_w,'power'); duration=_finite(duration_s,'duration')
    if power<0 or duration<0: raise ValueError('power and duration must be nonnegative')
    result=power*duration/3600
    if not isfinite(result): raise ValueError('energy calculation overflow')
    return result

@dataclass(frozen=True)
class Battery:
    capacity_wh: float
    remaining_wh: float

    def __post_init__(self):
        capacity=_finite(self.capacity_wh,'capacity'); remaining=_finite(self.remaining_wh,'remaining')
        if capacity<=0 or not 0<=remaining<=capacity: raise ValueError('energy outside capacity')

    @property
    def soc(self): return self.remaining_wh/self.capacity_wh

    def consume(self, energy_wh):
        amount=_finite(energy_wh,'energy')
        if amount<0 or amount>self.remaining_wh: raise ValueError('insufficient energy or invalid consumption')
        return Battery(self.capacity_wh,self.remaining_wh-amount)

    def charge(self, power_w, duration_s):
        added=energy_for(power_w,duration_s)
        if self.remaining_wh+added>self.capacity_wh: raise ValueError('charge exceeds battery capacity')
        return Battery(self.capacity_wh,self.remaining_wh+added)

    def charge_time_to(self, target_soc, power_w):
        target=_finite(target_soc,'target_soc'); power=_finite(power_w,'power')
        if not self.soc<=target<=1 or power<=0: raise ValueError('invalid charge target or power')
        return (target*self.capacity_wh-self.remaining_wh)/power*3600

    def can_accept(self, task_wh, to_charger_wh, waiting_wh, reserve_fraction, *, charger_reachable):
        if type(charger_reachable) is not bool: raise ValueError('charger_reachable must be boolean')
        values=[_finite(task_wh,'task'),_finite(to_charger_wh,'charger'),_finite(waiting_wh,'waiting')]
        reserve=_finite(reserve_fraction,'reserve')
        if min(values)<0 or not 0<=reserve<1: raise ValueError('invalid energy budget')
        return charger_reachable and self.remaining_wh>=sum(values)+reserve*self.capacity_wh

class ChargingStation:
    """Single-occupant charging resource; routing and waiting are separate."""
    def __init__(self, station_id: str, power_w: float):
        if not isinstance(station_id,str) or not station_id.strip(): raise ValueError('invalid station ID')
        power=_finite(power_w,'power')
        if power<=0: raise ValueError('charging power must be positive')
        self.id=station_id; self.power_w=power; self.occupant=None

    def enter(self, robot_id: str, *, loaded: bool):
        if not isinstance(robot_id,str) or not robot_id or type(loaded) is not bool:
            raise ValueError('invalid robot or load status')
        if loaded or self.occupant is not None: raise ValueError('station unavailable or robot loaded')
        self.occupant=robot_id

    def charge(self, robot_id: str, battery: Battery, duration_s: float) -> Battery:
        if self.occupant != robot_id: raise ValueError('robot does not occupy station')
        return battery.charge(self.power_w,duration_s)

    def leave(self, robot_id: str, battery: Battery, *, task_wh: float, to_charger_wh: float,
              waiting_wh: float, reserve_fraction: float, charger_reachable: bool):
        if self.occupant != robot_id: raise ValueError('robot does not occupy station')
        if not battery.can_accept(task_wh,to_charger_wh,waiting_wh,reserve_fraction,
                                  charger_reachable=charger_reachable):
            raise ValueError('insufficient energy for safe exit')
        self.occupant=None
