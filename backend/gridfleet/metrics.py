"""Metrics derived from actual cargo records; no synthetic samples."""
from dataclasses import dataclass
from gridfleet.flow import CargoFlow

@dataclass(frozen=True)
class CargoReport:
    planned_inbound: int
    rejected_inbound: int
    inbound_rejection_rate: float | None
    planned_outbound: int
    completed_outbound: int
    outbound_completion_rate: float | None
    failed_outbound: int
    unfinished_outbound: int
    completed_crossdock: int
    inbound_response_samples: int
    mean_inbound_response_s: float | None
    outbound_response_samples: int
    mean_outbound_response_s: float | None
    failure_reasons: tuple[tuple[str,str], ...]
    p95_inbound_response_s: float | None
    p95_outbound_response_s: float | None


def percentile95(values):
    """Linear interpolation at rank 0.95*(n-1), or None without samples."""
    from math import floor,isfinite
    samples=tuple(values)
    if any(isinstance(x,bool) or not isinstance(x,(int,float)) or not isfinite(x) for x in samples):
        raise ValueError('percentile samples must be finite')
    ordered=sorted(samples)
    if not ordered:return None
    index=.95*(len(ordered)-1);left=floor(index);fraction=index-left
    if left==len(ordered)-1:return float(ordered[left])
    return ordered[left]+fraction*(ordered[left+1]-ordered[left])


def cargo_report(flow: CargoFlow) -> CargoReport:
    flow.validate()
    records=tuple(flow.records.values())
    incoming=[x for x in records if x.arrival_time is not None]
    rejected=[x for x in incoming if x.state=='REJECTED']
    completed=[x for x in records if x.state=='DEPARTED']
    unfinished=[x for x in records if x.state not in ('REJECTED','DEPARTED')]
    inbound_responses=[x.stored_at-x.arrival_time for x in incoming if x.stored_at is not None]
    outbound_responses=[x.departed_time-x.release_time for x in completed]
    crossdock=[x for x in completed if x.arrival_time is not None and x.stored_at is None]
    return CargoReport(len(incoming),len(rejected),len(rejected)/len(incoming) if incoming else None,
                       len(records),len(completed),len(completed)/len(records) if records else None,
                       len(rejected),len(unfinished),len(crossdock),len(inbound_responses),
                       sum(inbound_responses)/len(inbound_responses) if inbound_responses else None,
                       len(outbound_responses),sum(outbound_responses)/len(outbound_responses) if outbound_responses else None,
                       tuple(sorted((x.cargo_id,x.reason or 'unspecified') for x in rejected)),
                       percentile95(inbound_responses),percentile95(outbound_responses))

class TimeWeightedMetric:
    """Integrate a piecewise constant measurement over logical time."""
    def __init__(self, initial_value: float = 0, *, initial_time: float = 0):
        from math import isfinite
        if any(isinstance(x,bool) or not isinstance(x,(int,float)) or not isfinite(x) for x in (initial_value,initial_time)) or initial_time<0:
            raise ValueError('invalid initial metric state')
        self.start_time=float(initial_time);self.last_time=float(initial_time)
        self.value=float(initial_value);self.integral=0.0

    def update(self, at: float, value: float):
        from math import isfinite
        if any(isinstance(x,bool) or not isinstance(x,(int,float)) or not isfinite(x) for x in (at,value)) or at<self.last_time:
            raise ValueError('metric time must be finite and monotonic')
        new_integral=self.integral+self.value*(at-self.last_time)
        if not isfinite(new_integral):raise ValueError('metric integral overflow')
        self.integral=new_integral;self.last_time=float(at);self.value=float(value)

    def mean(self, at: float):
        from math import isfinite
        if isinstance(at,bool) or not isinstance(at,(int,float)) or not isfinite(at) or at<self.last_time:
            raise ValueError('metric end time must be finite and monotonic')
        elapsed=at-self.start_time
        if elapsed==0:return None
        total=self.integral+self.value*(at-self.last_time)
        if not isfinite(total):raise ValueError('metric integral overflow')
        return total/elapsed

@dataclass(frozen=True)
class UnfinishedCargo:
    cargo_id: str
    state: str
    arrival_time: float | None
    release_time: float
    cell: tuple[int,int] | None
    reserved_cell: tuple[int,int] | None
    robot: str | None
    pending_robot: str | None
    pending_inbound_robot: str | None
    pending_outbound_robot: str | None
    claimed_outbound_robot: str | None
    claimed_inbound_robot: str | None
    pending_drop_until: float | None
    pending_delivery_until: float | None
    reason: str | None

@dataclass(frozen=True)
class RunStatusReport:
    """A synchronized snapshot of real engine and unfinished cargo state."""
    status: str
    logical_seconds: float
    next_event_at: float | None
    engine_reason: str | None
    cargo: CargoReport
    unfinished: tuple[UnfinishedCargo,...]


def run_status_report(runner) -> RunStatusReport:
    from gridfleet.shared_execution import SharedExecution
    if not isinstance(runner,SharedExecution):raise ValueError('shared execution required')
    world=runner.clock;engine=runner.engine
    world._check_clocks(engine.time);world._check_inventory(engine.time)
    report=cargo_report(world.flow)
    unfinished=tuple(UnfinishedCargo(x.cargo_id,x.state,x.arrival_time,x.release_time,x.cell,x.reserved_cell,x.robot,
                                     x.pending_robot,x.pending_inbound_robot,x.pending_outbound_robot,x.claimed_outbound_robot,x.claimed_inbound_robot,
                                     x.pending_drop_until,x.pending_delivery_until,x.reason)
                     for x in sorted(world.flow.records.values(),key=lambda x:x.cargo_id)
                     if x.state not in ('REJECTED','DEPARTED'))
    return RunStatusReport(engine.status,engine.time,engine.next_time,engine.failure,report,unfinished)

@dataclass(frozen=True)
class RobotResourceReport:
    robot_id: str
    current_state: str
    remaining_wh: float
    consumed_wh: float
    charged_wh: float
    state_seconds: tuple[tuple[str,float], ...]
    empty_distance_m: float | None
    loaded_distance_m: float | None
    total_distance_m: float | None
    distance_complete: bool
    observed_seconds: float
    productive_seconds: float
    productive_utilization: float | None
    empty_motion_fraction: float | None
    waiting_fraction: float | None
    charging_fraction: float | None


def fleet_resource_report(world):
    """Report recorded energy, durations and verified executed distances."""
    from gridfleet.world_clock import WorldClock
    if not isinstance(world,WorldClock):raise ValueError('world clock required')
    world._check_clocks(world.flow.time);world._check_inventory(world.flow.time);world.flow.validate()
    result=[]
    for robot,meter in sorted(world.meters.items()):
        empty=meter.empty_distance_m if meter.distance_complete else None
        loaded=meter.loaded_distance_m if meter.distance_complete else None
        total=empty+loaded if meter.distance_complete else None
        seconds=meter.state_seconds;observed=sum(seconds.values())
        productive=sum(seconds.get(state,0.0) for state in ('LOADED_MOVE','LIFT','DROP'))
        fraction=lambda state:seconds.get(state,0.0)/observed if observed>0 else None
        result.append(RobotResourceReport(robot,meter.state,meter.battery.remaining_wh,meter.consumed_wh,meter.charged_wh,
                                         tuple(sorted(seconds.items())),empty,loaded,total,meter.distance_complete,
                                         observed,productive,productive/observed if observed>0 else None,
                                         fraction('EMPTY_MOVE'),fraction('WAIT'),fraction('CHARGING')))
    return tuple(result)

@dataclass(frozen=True)
class InventoryResourceReport:
    current_count: int
    peak_count: int
    pallet_seconds: float
    mean_count: float | None


def inventory_resource_report(world):
    """Integrate actual stationary inventory intervals through the current time."""
    from math import isfinite
    from gridfleet.world_clock import WorldClock
    if not isinstance(world,WorldClock):raise ValueError('world clock required')
    world._check_clocks(world.flow.time);world._check_inventory(world.flow.time);world.flow.validate()
    if world.inventory is None:return None
    now=world.flow.time;events={};area=0.0
    for item in world.inventory.intervals:
        if item.start>now:continue
        end=min(now,item.end)
        if end>item.start:area+=end-item.start
        events[item.start]=events.get(item.start,0)+1
        if item.end<=now:events[item.end]=events.get(item.end,0)-1
    if not isfinite(area):raise ValueError('inventory integral overflow')
    count=0;peak=0
    for at in sorted(events):
        count+=events[at];peak=max(peak,count)
    if count!=len(world.flow.inventory):raise ValueError('inventory interval count differs from world')
    return InventoryResourceReport(count,peak,area,area/now if now>0 else None)

@dataclass(frozen=True)
class RunPerformanceReport:
    logical_seconds: float
    makespan_seconds: float | None
    completed_outbound: int
    completed_per_hour: float | None
    inventory: InventoryResourceReport | None


def run_performance_report(runner):
    """Report throughput and inventory from real completed records and time."""
    from gridfleet.shared_execution import SharedExecution
    if not isinstance(runner,SharedExecution):raise ValueError('shared execution required')
    status=run_status_report(runner);elapsed=status.logical_seconds;completed=status.cargo.completed_outbound
    return RunPerformanceReport(elapsed,elapsed if status.status=='COMPLETED' and status.cargo.unfinished_outbound==0 else None,completed,
                                completed*3600/elapsed if elapsed>0 else None,inventory_resource_report(runner.clock))
