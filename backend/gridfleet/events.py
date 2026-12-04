"""Deterministic single-writer logical event queue; not a complete simulator."""
from dataclasses import dataclass, field
from heapq import heappop, heappush
from itertools import count
from math import isfinite
from typing import Any, Callable

@dataclass(order=True, frozen=True)
class Event:
    time: float
    priority: int
    sequence: int
    kind: str = field(compare=False)
    entity: str | None = field(default=None,compare=False)
    version: int | None = field(default=None,compare=False)
    payload: Any = field(default=None,compare=False)

class EventEngine:
    def __init__(self, handler: Callable, *, advance: Callable | None = None,
                 after_batch: Callable | None = None, max_same_time: int = 100000):
        if type(max_same_time) is not int or max_same_time<=0:raise ValueError('invalid same-time limit')
        self.handler=handler; self.advance=advance; self.after_batch=after_batch; self.max_same_time=max_same_time
        self.time=0.0; self.status='CREATED'; self.failure=None
        self._counter=count(); self._queue=[]; self.versions={}; self.processed=[]

    def schedule(self,time,priority,kind,*,entity=None,version=None,payload=None):
        if self.status in ('COMPLETED','STALLED','STOPPED','FAILED'):
            raise ValueError('cannot schedule after termination')
        if isinstance(time,bool) or not isinstance(time,(int,float)) or not isfinite(time) or time<self.time:
            raise ValueError('event time must be finite and not in the past')
        if type(priority) is not int or not isinstance(kind,str) or not kind:
            raise ValueError('invalid event priority or kind')
        if version is not None and (not isinstance(entity,str) or not entity or type(version) is not int or version<0):
            raise ValueError('versioned event needs entity and nonnegative integer version')
        event=Event(float(time),priority,next(self._counter),kind,entity,version,payload)
        heappush(self._queue,event);return event

    def set_version(self,entity,version):
        if not isinstance(entity,str) or not entity or type(version) is not int or version<0 or version<self.versions.get(entity,0):
            raise ValueError('version must be nonnegative and monotonic')
        self.versions[entity]=version

    def start(self):
        if self.status!='CREATED':raise ValueError('cannot start from current state')
        self.status='RUNNING'
    def pause(self):
        if self.status!='RUNNING':raise ValueError('not running')
        self.status='PAUSED'
    def resume(self):
        if self.status!='PAUSED':raise ValueError('not paused')
        self.status='RUNNING'
    def stop(self,*,allow_created=False):
        if type(allow_created) is not bool or (self.status not in ('RUNNING','PAUSED') and not (allow_created and self.status=='CREATED')):
            raise ValueError('cannot stop')
        self.status='STOPPED'
    def _discard_stale_heads(self):
        while self._queue:
            event=self._queue[0]
            if event.version is None or self.versions.get(event.entity)==event.version:break
            heappop(self._queue)

    def finish(self, *, all_terminal: bool):
        self._discard_stale_heads()
        if self.status not in ('RUNNING','PAUSED') or type(all_terminal) is not bool:
            raise ValueError('invalid completion request')
        if not all_terminal or self._queue:
            raise ValueError('cannot complete while tasks or future events remain')
        self.status='COMPLETED'

    def stall(self, reason: str):
        self._discard_stale_heads()
        if self.status not in ('RUNNING','PAUSED') or not isinstance(reason,str) or not reason.strip():
            raise ValueError('invalid stall request')
        if self._queue:raise ValueError('cannot stall while future events are pending')
        self.failure=reason;self.status='STALLED'

    @property
    def next_time(self):
        self._discard_stale_heads()
        return self._queue[0].time if self._queue else None

    def step(self):
        if self.status not in ('RUNNING','PAUSED'):raise ValueError('engine is not runnable')
        self._discard_stale_heads()
        if not self._queue:return 0
        target=self._queue[0].time
        try:
            if self.advance and target>self.time:self.advance(self.time,target)
            self.time=target; count_at_time=0
            while True:
                while self._queue and self._queue[0].time==target and self.status in ('RUNNING','PAUSED'):
                    if count_at_time>=self.max_same_time:raise RuntimeError('same-time event limit exceeded')
                    event=heappop(self._queue);count_at_time+=1
                    if event.version is not None and self.versions.get(event.entity)!=event.version:
                        continue
                    self.handler(event,self);self.processed.append(event)
                if self.after_batch and self.status in ('RUNNING','PAUSED'):
                    self.after_batch(target,self)
                if self.status not in ('RUNNING','PAUSED') or not self._queue or self._queue[0].time!=target:
                    break
            return count_at_time
        except Exception as exc:
            self.status='FAILED';self.failure=f'{type(exc).__name__}: {exc}'
            raise
