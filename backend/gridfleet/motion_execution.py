"""Event-driven execution of one already reserved trajectory.

This primitive does not assign jobs or plan paths.  Other vehicles retain
independent plans and their energy states must already be configured by the
single-writer caller.
"""
from gridfleet.events import EventEngine
from gridfleet.world_clock import WorldClock

class MotionExecution:
    def __init__(self,clock: WorldClock,robot: str,*,minimums: dict[str,float],end_at: float | None = None):
        if not isinstance(clock,WorldClock) or robot not in clock.meters:
            raise ValueError('invalid world clock or robot')
        if not isinstance(minimums,dict) or set(minimums)!=set(clock.meters):
            raise ValueError('energy floor required for every robot')
        now=clock.flow.time;clock._check_clocks(now);clock._check_inventory(now);clock.flow.validate()
        plan=clock.table.get(robot);meter=clock.meters[robot]
        if plan is None or plan.effective_time>now or plan.locked_until>now or meter.state not in ('IDLE','WAIT'):
            raise ValueError('robot is unavailable for trajectory execution')
        if robot in clock.flow.busy_robots or any(item.robot==robot and (item.pending_drop_until is not None or item.pending_delivery_until is not None) for item in clock.flow.records.values()):
            raise ValueError('robot cannot move during a cargo operation')
        if robot in clock.flow.charging_robots:
            from math import isfinite
            station=meter._station
            if station is None or station.id!=clock.flow.charging_robots[robot] or station.occupant!=robot or robot in clock.flow.carriers:
                raise ValueError('charging exit ownership mismatch')
            coverage=[item for item in plan.intervals if item.cell==station.cell and item.end>now]
            if not coverage or any(not isfinite(item.end) for item in coverage):
                raise ValueError('charging exit must clear the occupied station')
        if any(s.start_time<now<s.end_time for s in plan.trajectory.segments):
            raise ValueError('execution cannot begin within a motion segment')
        self.clock=clock;self.robot=robot;self.version=plan.version;self.minimums=dict(minimums)
        self.loaded=robot in clock.flow.carriers
        self.engine=EventEngine(self._handle,advance=self._advance);self.engine.time=now
        finish=max(now,plan.trajectory.end_time) if end_at is None else end_at
        from math import isfinite
        if isinstance(finish,bool) or not isinstance(finish,(int,float)) or not isfinite(finish) or finish<now or finish>max(now,plan.trajectory.end_time) or abs(plan.trajectory.velocity_at(finish))>1e-10:
            raise ValueError('execution end must be a full stop on the reserved trajectory')
        if any(s.start_time<finish<s.end_time for s in plan.trajectory.segments):
            raise ValueError('execution cannot end within a motion segment')
        segments=[s for s in plan.trajectory.segments if s.end_time>now and s.start_time<finish]
        for segment in segments:
            if segment.start_time<now:raise ValueError('segment starts before execution')
            self.engine.schedule(segment.start_time,1,'MOVE',entity=robot,version=plan.version)
            self.engine.schedule(segment.end_time,0,'WAIT',entity=robot,version=plan.version)
        self.engine.schedule(finish,2,'FINISH',entity=robot,version=plan.version)
        self.engine.set_version(robot,plan.version)

    def _current(self):
        plan=self.clock.table.get(self.robot)
        if plan is None or plan.version!=self.version:
            raise ValueError('trajectory reservation changed during execution')
        if (self.robot in self.clock.flow.carriers)!=self.loaded:
            raise ValueError('load changed during trajectory execution')

    def _advance(self,before,after):
        self._current();self.clock.advance(before,after,minimums=self.minimums)

    def _handle(self,event,engine):
        self._current();meter=self.clock.meters[self.robot]
        if event.kind=='MOVE':meter.transition('LOADED_MOVE' if self.loaded else 'EMPTY_MOVE',event.time)
        elif event.kind=='WAIT':meter.transition('WAIT',event.time)
        elif event.kind=='FINISH':meter.transition('IDLE',event.time)
        else:raise ValueError('unknown trajectory event')

    def run(self):
        if self.engine.status=='CREATED':self.engine.start()
        if self.engine.status!='RUNNING':raise ValueError('trajectory execution is not running')
        while self.engine.status=='RUNNING' and self.engine.next_time is not None:self.engine.step()
        if self.engine.status=='RUNNING':self.engine.finish(all_terminal=True)
        return self.clock.flow.time

class FleetMotionExecution:
    """Run several independently reserved trajectories on one event clock.

    This does not select tasks, resolve conflicts, or start cargo operations.
    The reservation table must already contain compatible trajectories.
    """
    def __init__(self,clock: WorldClock,robots,*,minimums: dict[str,float]):
        if not isinstance(robots,(tuple,list)) or not robots or len(robots)!=len(set(robots)):
            raise ValueError('nonempty distinct robot list required')
        self.clock=clock;self.minimums=dict(minimums)
        self.members={robot:MotionExecution(clock,robot,minimums=minimums) for robot in sorted(robots)}
        self.engine=EventEngine(self._handle,advance=self._advance);self.engine.time=clock.flow.time
        for robot,member in self.members.items():
            self.engine.set_version(robot,member.version)
            for event in sorted(member.engine._queue):
                self.engine.schedule(event.time,event.priority,event.kind,entity=robot,version=member.version)
    def _advance(self,before,after):
        for member in self.members.values():member._current()
        self.clock.advance(before,after,minimums=self.minimums)
    def _handle(self,event,engine):
        self.members[event.entity]._handle(event,engine)
    def run(self):
        if self.engine.status=='CREATED':self.engine.start()
        if self.engine.status!='RUNNING':raise ValueError('fleet motion execution is not running')
        while self.engine.status=='RUNNING' and self.engine.next_time is not None:self.engine.step()
        if self.engine.status=='RUNNING':self.engine.finish(all_terminal=True)
        return self.clock.flow.time
