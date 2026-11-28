"""Observable business priority score; safety charging is handled separately."""
from dataclasses import dataclass
from math import isfinite

@dataclass(frozen=True)
class PriorityWeights:
    type: float = .25
    wait: float = .30
    queue: float = .15
    storage: float = .10
    unblock: float = .20

    def __post_init__(self):
        values=(self.type,self.wait,self.queue,self.storage,self.unblock)
        if any(isinstance(x,bool) or not isinstance(x,(int,float)) or not isfinite(x) or x<0 for x in values) or abs(sum(values)-1)>1e-9:
            raise ValueError('priority weights must be nonnegative and sum to one')

@dataclass(frozen=True)
class PriorityScore:
    type_component: float
    wait_component: float
    queue_component: float
    storage_component: float
    unblock_component: float
    value: float
    points: int


def task_priority(*, kind: str, wait_seconds: float, queue_length: int,
                  inventory_fraction: float, unblocks: int, weights: PriorityWeights = PriorityWeights()) -> PriorityScore:
    if not isinstance(weights,PriorityWeights):raise ValueError('invalid priority weights')
    if kind not in ('INBOUND','OUTBOUND'):
        raise ValueError('special task types need a separate priority rule')
    if any(isinstance(x,bool) or not isinstance(x,(int,float)) or not isfinite(x) for x in (wait_seconds,inventory_fraction)):
        raise ValueError('wait and inventory fraction must be finite')
    if wait_seconds<0 or not 0<=inventory_fraction<=1 or type(queue_length) is not int or queue_length<0 or type(unblocks) is not int or unblocks<0:
        raise ValueError('invalid priority inputs')
    t=1.0 if kind=='OUTBOUND' else .5
    w=min(wait_seconds/300,1.0)
    q=min(queue_length/10,1.0)
    pressure=inventory_fraction if kind=='OUTBOUND' else 1-inventory_fraction
    u=min(unblocks/5,1.0) if kind=='OUTBOUND' else 0.0
    value=weights.type*t+weights.wait*w+weights.queue*q+weights.storage*pressure+weights.unblock*u
    return PriorityScore(t,w,q,pressure,u,value,round(value*10000))
