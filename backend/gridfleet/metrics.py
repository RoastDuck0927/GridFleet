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
                       tuple(sorted((x.cargo_id,x.reason or 'unspecified') for x in rejected)))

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
