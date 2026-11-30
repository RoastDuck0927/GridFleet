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
    """Single-occupant charging resource; release only after physical exit."""
    def __init__(self, station_id: str, power_w: float, *, warehouse_map):
        from gridfleet.map import WarehouseMap
        if not isinstance(station_id,str) or not station_id.strip() or not isinstance(warehouse_map,WarehouseMap):raise ValueError('invalid station or map')
        warehouse_map.validate()
        facility=next((f for f in warehouse_map.facilities if f.id==station_id and f.type=='CHARGING'),None)
        if facility is None:raise ValueError('unknown charging facility')
        power=_finite(power_w,'power')
        if power<=0:raise ValueError('charging power must be positive')
        self.id=station_id;self.power_w=power;self.cell=(facility.row,facility.col);self.map=warehouse_map;self.occupant=None

    def enter(self,robot_id: str,*,loaded: bool,table,at: float):
        from gridfleet.reservations import ReservationTable
        if not isinstance(robot_id,str) or not robot_id or type(loaded) is not bool or not isinstance(table,ReservationTable):
            raise ValueError('invalid robot, table or load status')
        if loaded or self.occupant is not None or table.now!=at or table.warehouse_map!=self.map:raise ValueError('station unavailable, loaded or map/clock mismatch')
        plan=table.get(robot_id)
        center=((self.cell[0]+.5)*table.cell_size,(self.cell[1]+.5)*table.cell_size)
        if plan is None or plan.trajectory.position_at(at)!=center or abs(plan.trajectory.velocity_at(at))>1e-10:
            raise ValueError('robot is not stopped at the charging station')
        self.occupant=robot_id

    def release_after_exit(self,robot_id: str,meter,*,table,at: float,loaded: bool,task_wh: float,
                           to_charger_wh: float,waiting_wh: float,reserve_fraction: float,charger_reachable: bool):
        from gridfleet.reservations import ReservationTable
        if self.occupant!=robot_id or not isinstance(meter,EnergyMeter) or meter.robot_id!=robot_id or meter.time!=at or meter.state=='CHARGING' or not isinstance(table,ReservationTable) or table.now!=at or loaded is not False or table.warehouse_map!=self.map:
            raise ValueError('station owner, energy, load, map or logical time mismatch')
        plan=table.get(robot_id)
        if plan is None or any(x.cell==self.cell and x.start<=at<x.end for x in plan.intervals):
            raise ValueError('robot envelope has not cleared the charging station')
        if not meter.battery.can_accept(task_wh,to_charger_wh,waiting_wh,reserve_fraction,charger_reachable=charger_reachable):
            raise ValueError('insufficient energy for safe exit')
        self.occupant=None

def trajectory_energy(trajectory, *, move_power_w, idle_power_w, operation_power_w=0, operation_seconds=0):
    """Integrate a trajectory's actual straight motion and stationary gaps."""
    from gridfleet.motion import Trajectory
    if not isinstance(trajectory,Trajectory):raise ValueError('invalid trajectory')
    move=sum(s.profile.duration for s in trajectory.segments)
    total=trajectory.end_time-trajectory.start_time
    if total < move-1e-9:raise ValueError('overlapping trajectory segments')
    return (energy_for(move_power_w,move)+energy_for(idle_power_w,max(0,total-move))+
            energy_for(operation_power_w,operation_seconds))

@dataclass(frozen=True)
class ChargerOption:
    id: str
    travel_seconds: float
    wait_seconds: float
    charging_power: float
    reachable: bool

@dataclass(frozen=True)
class ChargerChoice:
    id: str
    travel_energy_wh: float
    waiting_energy_wh: float
    charge_seconds: float
    total_seconds: float


def select_charger(battery: Battery, options: tuple[ChargerOption,...], *,
                   empty_power_w: float, idle_power_w: float,
                   reserve_fraction: float, target_soc: float):
    reserve=_finite(reserve_fraction,'reserve_fraction'); target=_finite(target_soc,'target_soc')
    if not 0<=reserve<1 or not 0<=target<=1:raise ValueError('invalid reserve or target')
    if len({option.id for option in options})!=len(options):raise ValueError('duplicate charger ID')
    candidates=[]
    for option in options:
        if not isinstance(option.id,str) or not option.id or type(option.reachable) is not bool:
            raise ValueError('invalid charger')
        # The path may contain stops; using the larger state power is a safe
        # upper bound without requiring a detailed trajectory from the caller.
        empty=_finite(empty_power_w,'empty_power_w'); idle=_finite(idle_power_w,'idle_power_w')
        if empty<0 or idle<0:raise ValueError('powers must be nonnegative')
        travel=energy_for(max(empty,idle),option.travel_seconds)
        waiting=energy_for(idle_power_w,option.wait_seconds)
        power=_finite(option.charging_power,'charging_power')
        if power<=0:raise ValueError('charging power must be positive')
        if not option.reachable or battery.remaining_wh<travel+waiting+reserve*battery.capacity_wh:
            continue
        remaining=battery.remaining_wh-travel-waiting
        desired=max(0.0,target*battery.capacity_wh-remaining)
        charge=desired/power*3600
        total=option.travel_seconds+option.wait_seconds+charge
        if not isfinite(total):raise ValueError('charging time overflow')
        candidates.append(ChargerChoice(option.id,travel,waiting,charge,total))
    return min(candidates,key=lambda x:(x.total_seconds,x.id)) if candidates else None


def charge_required(battery: Battery, threshold: float = .2) -> bool:
    value=_finite(threshold,'threshold')
    if not 0<=value<=1:raise ValueError('invalid charge threshold')
    return battery.soc<=value

@dataclass(frozen=True)
class ChargerRoute:
    station_id: str
    path: tuple[tuple[int,int], ...]
    trajectory: object
    travel_energy_wh: float
    waiting_energy_wh: float
    charge_seconds: float
    total_seconds: float


def choose_charger_route(warehouse_map, start, battery: Battery, config, *, start_time: float,
                         estimated_waits: dict[str,float]):
    """Estimate reachable charger routes from actual empty-robot paths.

    The result must still be traffic-reserved, with the waiting and energy
    budget rechecked during execution; a path estimate is not a reservation.
    """
    from gridfleet.config import ScenarioConfig
    from gridfleet.dstar import for_task
    from gridfleet.motion import build_trajectory
    if not isinstance(battery,Battery) or not isinstance(config,ScenarioConfig) or battery.capacity_wh!=config.battery_capacity_wh:
        raise ValueError('battery and robot configuration do not match')
    warehouse_map.validate()
    start_time=_finite(start_time,'start_time')
    if start_time<0:raise ValueError('start_time must be nonnegative')
    stations={f.id:f for f in warehouse_map.facilities if f.type=='CHARGING'}
    if set(estimated_waits)!=set(stations):raise ValueError('waiting estimates must cover charging stations')
    for wait in estimated_waits.values():
        if isinstance(wait,bool) or not isinstance(wait,(int,float)) or not isfinite(wait) or wait<0:
            raise ValueError('invalid estimated waiting time')
    start_facilities={f.id for f in warehouse_map.facilities if (f.row,f.col)==start}
    candidates=[]
    for station in stations.values():
        goal=(station.row,station.col)
        planner=for_task(warehouse_map,start,goal,loaded=False,inventory=set(),
                         allowed_facilities=frozenset(start_facilities|{station.id}))
        path=planner.path()
        if path is None:continue
        trajectory=build_trajectory(path,cell_size=warehouse_map.cell_size_meters,acceleration=config.acceleration,
             deceleration=config.deceleration,max_speed=config.max_speed,direction_change_time=config.direction_change_time,start_time=start_time)
        travel=trajectory_energy(trajectory,move_power_w=config.empty_power,idle_power_w=config.idle_power)
        waiting=energy_for(config.idle_power,estimated_waits[station.id])
        if battery.remaining_wh<travel+waiting+config.energy_reserve*battery.capacity_wh:continue
        arrival_energy=battery.remaining_wh-travel-waiting
        charge=max(0.0,config.charge_target*battery.capacity_wh-arrival_energy)/config.charging_power*3600
        total=(trajectory.end_time-start_time)+estimated_waits[station.id]+charge
        if not isfinite(total):raise ValueError('charging estimate overflow')
        candidates.append(ChargerRoute(station.id,path,trajectory,travel,waiting,charge,total))
    return min(candidates,key=lambda x:(x.total_seconds,x.station_id)) if candidates else None

class EnergyMeter:
    """Logical-time power integration; station scheduling remains external."""
    def __init__(self,battery: Battery,config,*,initial_time: float = 0,robot_id: str | None = None):
        from gridfleet.config import ScenarioConfig
        if not isinstance(battery,Battery) or not isinstance(config,ScenarioConfig) or battery.capacity_wh!=config.battery_capacity_wh:
            raise ValueError('battery and energy configuration do not match')
        at=_finite(initial_time,'initial_time')
        if at<0:raise ValueError('initial time must be nonnegative')
        if robot_id is not None and (not isinstance(robot_id,str) or not robot_id):raise ValueError('invalid robot ID')
        self.battery=battery;self.config=config;self.time=at;self.state='IDLE';self.state_since=at;self.robot_id=robot_id;self._station=None;self._charge_table=None
        self.state_seconds={};self.consumed_wh=0.0;self.charged_wh=0.0
        self.empty_distance_m=0.0;self.loaded_distance_m=0.0;self.distance_complete=True

    def _accounting_snapshot(self):
        return (self.battery,self.time,dict(self.state_seconds),self.consumed_wh,self.charged_wh,
                self.empty_distance_m,self.loaded_distance_m,self.distance_complete)
    def _restore_accounting(self,snapshot):
        (self.battery,self.time,seconds,self.consumed_wh,self.charged_wh,
         self.empty_distance_m,self.loaded_distance_m,self.distance_complete)=snapshot
        self.state_seconds.clear();self.state_seconds.update(seconds)
    def _commit_preview(self,result,at,*,distance_m=None):
        duration=at-self.time;seconds=self.state_seconds.get(self.state,0.0)+duration
        delta=result.remaining_wh-self.battery.remaining_wh
        used=self.consumed_wh+max(0.0,-delta);charged=self.charged_wh+max(0.0,delta)
        if distance_m is not None and (isinstance(distance_m,bool) or not isinstance(distance_m,(int,float)) or not isfinite(distance_m) or distance_m<0):
            raise ValueError('invalid executed distance')
        moving=self.state in ('EMPTY_MOVE','LOADED_MOVE')
        if not moving and distance_m not in (None,0):raise ValueError('stationary state cannot accumulate distance')
        empty=self.empty_distance_m+((distance_m or 0.0) if self.state=='EMPTY_MOVE' else 0.0)
        loaded=self.loaded_distance_m+((distance_m or 0.0) if self.state=='LOADED_MOVE' else 0.0)
        complete=self.distance_complete and not (moving and duration>0 and distance_m is None)
        if duration<0 or not all(isfinite(x) for x in (seconds,used,charged,empty,loaded)):
            raise ValueError('energy accounting overflow or nonmonotonic time')
        self.state_seconds[self.state]=seconds;self.consumed_wh=used;self.charged_wh=charged
        self.empty_distance_m=empty;self.loaded_distance_m=loaded;self.distance_complete=complete
        self.battery=result;self.time=float(at)

    def preview_at(self,at: float,*,minimum_remaining_wh: float = 0):
        now=_finite(at,'time');minimum=_finite(minimum_remaining_wh,'minimum_remaining_wh')
        if now<self.time or not 0<=minimum<=self.battery.capacity_wh:
            raise ValueError('invalid time or safety minimum')
        duration=now-self.time
        powers={'IDLE':self.config.idle_power,'WAIT':self.config.idle_power,'TURN':self.config.idle_power,
                'EMPTY_MOVE':self.config.empty_power,'LOADED_MOVE':self.config.loaded_power,
                'LIFT':self.config.lift_drop_power,'DROP':self.config.lift_drop_power}
        if self.state=='CHARGING':
            if self._station is None or self._station.occupant!=self.robot_id or self._charge_table is None or self._charge_table.now!=self.time:
                raise ValueError('charging station ownership or clock is inconsistent')
            plan=self._charge_table.get(self.robot_id)
            center=((self._station.cell[0]+.5)*self._charge_table.cell_size,(self._station.cell[1]+.5)*self._charge_table.cell_size)
            if plan is None or plan.trajectory.position_at(self.time)!=center or plan.trajectory.position_at(now)!=center or any(s.start_time<now and s.end_time>self.time for s in plan.trajectory.segments):
                raise ValueError('robot cannot charge while moving or outside the station')
            next_battery=self.battery.charge(self._station.power_w,duration)
        else:
            consumed=energy_for(powers[self.state],duration)
            next_battery=self.battery.consume(consumed)
        if next_battery.remaining_wh<minimum:
            raise ValueError('energy would cross the current safety minimum')
        return next_battery

    def advance_to(self,at: float,*,minimum_remaining_wh: float = 0):
        result=self.preview_at(at,minimum_remaining_wh=minimum_remaining_wh)
        self._commit_preview(result,at)
        return result

    def transition(self,state: str,at: float,*,minimum_remaining_wh: float = 0,
                   station: ChargingStation | None = None, loaded: bool | None = None,
                   table=None, exit_budget: dict | None = None):
        if state not in ('IDLE','WAIT','TURN','EMPTY_MOVE','LOADED_MOVE','LIFT','DROP','CHARGING'):
            raise ValueError('unknown energy state')
        entering=state=='CHARGING' and self.state!='CHARGING'
        leaving=self.state=='CHARGING' and state!='CHARGING'
        if self._station is not None and self._station.occupant==self.robot_id and state in ('LOADED_MOVE','LIFT','DROP'):
            raise ValueError('occupied charging station requires an empty robot')
        if entering:
            from gridfleet.reservations import ReservationTable
            if not self.robot_id or not isinstance(station,ChargingStation) or station.occupant!=self.robot_id or loaded is not False or not isinstance(table,ReservationTable) or table.warehouse_map!=station.map or table.now!=at:
                raise ValueError('charging requires an occupied station, matching reservation and an empty robot')
            if self._station is not None and self._station is not station and self._station.occupant==self.robot_id:
                raise ValueError('previous charging station is still occupied')
        if leaving and (not isinstance(exit_budget,dict) or set(exit_budget)!={'task_wh','to_charger_wh','waiting_wh','reserve_fraction','charger_reachable'}):
            raise ValueError('safe charging exit requires an explicit energy budget')
        result=self.preview_at(at,minimum_remaining_wh=minimum_remaining_wh)
        if leaving and not result.can_accept(**exit_budget):
            raise ValueError('unsafe energy budget for leaving charge state')
        previous_state=self.state
        self._commit_preview(result,at)
        if state!=previous_state:self.state_since=float(at)
        self.state=state
        if entering:self._station=station;self._charge_table=table
        if leaving:self._charge_table=None
        # A stopped charging session still occupies the station until the
        # independently reserved trajectory has physically cleared it.


def advance_energy_batch(meters: dict[str,EnergyMeter], at: float, *, minimums: dict[str,float] | None = None):
    """Preview every vehicle before advancing any energy ledger."""
    if not isinstance(meters,dict) or any(not isinstance(k,str) or not k or not isinstance(v,EnergyMeter) for k,v in meters.items()):
        raise ValueError('invalid energy meters')
    if len({id(v) for v in meters.values()})!=len(meters):raise ValueError('duplicate energy meter')
    if len({v.time for v in meters.values()})>1:raise ValueError('energy clocks are not synchronized')
    floors={} if minimums is None else minimums
    if not isinstance(floors,dict) or not set(floors)<=set(meters):raise ValueError('invalid energy minimums')
    now=_finite(at,'time')
    if now<0:raise ValueError('time must be nonnegative')
    prepared={key:meter.preview_at(now,minimum_remaining_wh=floors.get(key,0)) for key,meter in meters.items()}
    snapshots={key:meter._accounting_snapshot() for key,meter in meters.items()}
    try:
        for key,meter in meters.items():meter._commit_preview(prepared[key],now)
    except Exception:
        for key,meter in meters.items():meter._restore_accounting(snapshots[key])
        raise
    return prepared
