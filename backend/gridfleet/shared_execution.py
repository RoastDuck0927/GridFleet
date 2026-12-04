"""One event clock for pre-checked vehicle motion and cargo operations."""
from gridfleet.events import EventEngine
from gridfleet.motion_execution import MotionExecution
from gridfleet.operation_execution import OperationExecution
from gridfleet.world_clock import WorldClock

class RecordedEventDetail:
    """Immutable JSON-compatible detail attached to an actual engine event."""
    def __init__(self,kind,payload):
        import json
        if not isinstance(kind,str) or not kind or not isinstance(payload,dict):raise ValueError('invalid event detail')
        try:self._encoded=json.dumps(payload,ensure_ascii=False,sort_keys=True,separators=(',',':'),allow_nan=False)
        except (TypeError,ValueError) as exc:raise ValueError('invalid event detail') from exc
        self.kind=kind
    @property
    def details(self):
        import json
        return {'kind':self.kind,'payload':json.loads(self._encoded)}


class RecordedWorldAction:
    """A real callback paired with immutable JSON-compatible event details."""
    def __init__(self,action,kind,payload):
        import json
        if not callable(action) or not isinstance(kind,str) or not kind or not isinstance(payload,dict):
            raise ValueError('invalid recorded world action')
        try:self._encoded=json.dumps(payload,ensure_ascii=False,sort_keys=True,separators=(',',':'),allow_nan=False)
        except (TypeError,ValueError) as exc:raise ValueError('invalid recorded action payload') from exc
        self.action=action;self.kind=kind
    def __call__(self,world,at,runner):return self.action(world,at,runner)
    @property
    def details(self):
        import json
        return {'kind':self.kind,'payload':json.loads(self._encoded)}

class SharedExecution:
    def __init__(self,clock: WorldClock,executions,*,minimums: dict[str,float],continue_after_lift=False):
        if not isinstance(clock,WorldClock) or not isinstance(executions,(tuple,list)):
            raise ValueError('world clock and execution list required')
        if type(continue_after_lift) is not bool or not isinstance(minimums,dict) or set(minimums)!=set(clock.meters):
            raise ValueError('invalid continuation or energy floors')
        clock._check_clocks(clock.flow.time);clock._check_inventory(clock.flow.time);clock.flow.validate()
        self.clock=clock;self.minimums=dict(minimums);self._base_minimums=dict(minimums);self._floor_providers=[];self.continue_after_lift=continue_after_lift
        self.members={};self.after_batch=[];self.batch_finalizers=[]
        self.engine=EventEngine(self._handle,advance=self._advance,after_batch=self._after_batch);self.engine.time=clock.flow.time
        for member in executions:self._add(member)
    def _add(self,member):
        if not isinstance(member,(MotionExecution,OperationExecution)) or member.clock is not self.clock or member.minimums!=self.minimums or member.engine.status!='CREATED' or member.engine.time!=self.engine.time or member.robot in self.members:
            raise ValueError('execution must be fresh, synchronized and unique per robot')
        self.members[member.robot]=member;self.engine.set_version(member.robot,member.version)
        for event in sorted(member.engine._queue):
            detail={'robotId':member.robot,'reservationVersion':member.version}
            if isinstance(member,OperationExecution):detail['cargoId']=member.cargo_id
            else:
                detail['loaded']=member.loaded
                detail['cargoId']=self.clock.flow.carriers.get(member.robot) if member.loaded else None
            self.engine.schedule(event.time,event.priority,event.kind,entity=member.robot,version=member.version,
                                 payload=RecordedEventDetail(event.kind,detail))
    def _advance(self,before,after):
        for member in self.members.values():
            if isinstance(member,MotionExecution):member._current()
        self.clock.advance(before,after,minimums=self.minimums)
    def _handle(self,event,engine):
        if event.kind=='WORLD_ACTION':
            event.payload(self.clock,event.time,self)
            self.clock._check_clocks(event.time);self.clock.flow.validate();self.clock._check_inventory(event.time)
            return
        member=self.members[event.entity];member._handle(event,engine)
        if isinstance(member,OperationExecution):
            del self.members[event.entity]
            if self.continue_after_lift and event.kind in ('INBOUND_LIFT','OUTBOUND_LIFT','CROSSDOCK_LIFT'):
                self._add(MotionExecution(self.clock,event.entity,minimums=self.minimums))
        elif event.kind=='FINISH':
            del self.members[event.entity]
    def _after_batch(self,at,engine):
        for action in tuple(self.after_batch):action(self.clock,at,self)
        for action in tuple(self.batch_finalizers):action(self.clock,at,self)
        self._refresh_floors(at)
        self.clock._check_clocks(at);self.clock.flow.validate();self.clock._check_inventory(at)
    def _refresh_floors(self,at):
        from math import isfinite
        floors=dict(self._base_minimums)
        for provider in tuple(self._floor_providers):
            proposed=provider(self.clock,at,self)
            if not isinstance(proposed,dict) or not set(proposed)<=set(floors):raise ValueError('invalid energy floor provider result')
            for robot,value in proposed.items():
                if isinstance(value,bool) or not isinstance(value,(int,float)) or not isfinite(value) or not 0<=value<=self.clock.meters[robot].battery.capacity_wh:
                    raise ValueError('invalid provided energy floor')
                floors[robot]=max(floors[robot],value)
        self.minimums.clear();self.minimums.update(floors)
    def add_floor_provider(self,provider):
        if not callable(provider) or self.engine.status not in ('CREATED','RUNNING','PAUSED'):
            raise ValueError('invalid energy floor provider')
        self._floor_providers.append(provider)
        try:self._refresh_floors(self.engine.time)
        except Exception:
            self._floor_providers.pop();raise
    def add_after_batch(self,action):
        if not callable(action) or self.engine.status not in ('CREATED','RUNNING','PAUSED'):
            raise ValueError('invalid batch action')
        self.after_batch.append(action)
    def add_batch_finalizer(self,action):
        if not callable(action) or self.engine.status not in ('CREATED','RUNNING','PAUSED'):
            raise ValueError('invalid batch finalizer')
        self.batch_finalizers.append(action)
    def schedule_action(self,at,priority,action,*,entity=None,version=None,event_kind=None,event_payload=None):
        if not callable(action):raise ValueError('world action must be callable')
        if event_kind is not None:action=RecordedWorldAction(action,event_kind,event_payload)
        elif event_payload is not None:raise ValueError('recorded payload requires an event kind')
        return self.engine.schedule(at,priority,'WORLD_ACTION',entity=entity,version=version,payload=action)
    def add(self,member):
        if self.engine.status not in ('CREATED','RUNNING','PAUSED'):
            raise ValueError('cannot add work to a terminated execution')
        self._add(member)
    def delay_loaded_at_stop(self,tx,robot,at,delay,*,to_charger_wh,waiting_wh,charger_reachable):
        """Replace a carrier execution with a checked bounded wait and route."""
        from gridfleet.world_transactions import WorldTransactions
        if (not isinstance(tx,WorldTransactions) or tx.clock is not self.clock
                or at!=self.engine.time or self.engine.status not in ("RUNNING","PAUSED")):
            raise ValueError("invalid shared carrier delay request")
        member=self.members.get(robot)
        if not isinstance(member,MotionExecution) or not member.loaded:
            raise ValueError("carrier motion execution required")
        member._current()
        old=self.clock.table.get(robot)
        finish=next(event.time for event in member.engine._queue if event.kind=="FINISH")
        if finish<old.trajectory.end_time:
            raise ValueError("partial motion execution cannot be delayed")
        saved_queue=list(self.engine._queue);saved_versions=dict(self.engine.versions)
        meter=self.clock.meters[robot];saved_accounting=meter._accounting_snapshot();saved_state=(meter.state,meter.state_since)
        try:
            plan=tx.delay_carried_route_at_stop(robot,at,delay,to_charger_wh=to_charger_wh,
                waiting_wh=waiting_wh,charger_reachable=charger_reachable)
            replacement=MotionExecution(self.clock,robot,minimums=self.minimums)
            del self.members[robot];self._add(replacement)
            meter.transition("WAIT",at)
            return plan
        except Exception:
            meter._restore_accounting(saved_accounting);meter.state,meter.state_since=saved_state
            if old is not None:self.clock.table._plans[robot]=old
            self.engine._queue[:]=saved_queue;self.engine.versions.clear();self.engine.versions.update(saved_versions)
            self.members[robot]=member
            raise

    def replan_loaded_at_stop(self,tx,robot,at,*,to_charger_wh,waiting_wh,charger_reachable,extra_blocked=frozenset()):
        """Replace a loaded execution only after a safe real-stop route commits."""
        from gridfleet.world_transactions import WorldTransactions
        if (not isinstance(tx,WorldTransactions) or tx.clock is not self.clock
                or at!=self.engine.time or self.engine.status not in ("RUNNING","PAUSED")):
            raise ValueError("invalid shared carrier replan request")
        member=self.members.get(robot)
        if not isinstance(member,MotionExecution) or not member.loaded:
            raise ValueError("carrier motion execution required")
        member._current();old=self.clock.table.get(robot)
        finish=next(event.time for event in member.engine._queue if event.kind=="FINISH")
        if finish<old.trajectory.end_time:raise ValueError("partial motion execution cannot be replanned")
        saved_queue=list(self.engine._queue);saved_versions=dict(self.engine.versions)
        meter=self.clock.meters[robot];saved_accounting=meter._accounting_snapshot();saved_state=(meter.state,meter.state_since)
        try:
            plan=tx.replan_carried_at_stop(robot,at,to_charger_wh=to_charger_wh,waiting_wh=waiting_wh,
                charger_reachable=charger_reachable,extra_blocked=extra_blocked)
            replacement=MotionExecution(self.clock,robot,minimums=self.minimums)
            del self.members[robot];self._add(replacement)
            return plan
        except Exception:
            self.clock.table._plans[robot]=old;self.engine._queue[:]=saved_queue
            self.engine.versions.clear();self.engine.versions.update(saved_versions);self.members[robot]=member
            meter._restore_accounting(saved_accounting);meter.state,meter.state_since=saved_state
            raise

    def start(self):
        self.engine.start()
    def step(self):
        return self.engine.step()
    def finish(self):
        self.engine.finish(all_terminal=not self.members)
    def run(self):
        if self.engine.status=='CREATED':self.engine.start()
        if self.engine.status!='RUNNING':raise ValueError('shared execution is not running')
        while self.engine.status=='RUNNING' and self.engine.next_time is not None:self.engine.step()
        if self.engine.status=='RUNNING':self.finish()
        return self.clock.flow.time
