"""Single-writer, event-boundary control for the actual fleet simulation."""
from dataclasses import asdict
from time import monotonic

from gridfleet.fleet_mixed_concurrent import FleetMixedConcurrentDispatcher
from gridfleet.headless import make_report
from gridfleet.initialize import initialize
from gridfleet.journal import RunJournal
from gridfleet.scenario import Scenario
from gridfleet.traffic_view import live_reservations


class LiveExecution:
    """All methods must be called by the same owner; no shared mutable world."""
    def __init__(self,scenario):
        if not isinstance(scenario,Scenario):raise ValueError('frozen scenario required')
        self.started=monotonic();self.scenario=scenario
        self.world=initialize(scenario);self.fleet=FleetMixedConcurrentDispatcher(self.world)
        self.journal=RunJournal(scenario,self.fleet.runner);self.final=None

    @property
    def engine(self):return self.fleet.runner.engine

    def start(self):self.engine.start()
    def pause(self):self.engine.pause()
    def resume(self):self.engine.resume()
    def stop(self,*,allow_created=False):
        self.engine.stop(allow_created=allow_created);self._finish()

    def _terminal_if_no_events(self):
        engine=self.engine
        if engine.status in ('RUNNING','PAUSED') and engine.next_time is None:
            if all(item.state in ('DEPARTED','REJECTED') for item in self.world.flow.records.values()):
                engine.finish(all_terminal=True)
            else:engine.stall('initial orders are not terminal and no future event remains')
            self._finish()

    def _step_or_record_failure(self):
        try:self.engine.step()
        except Exception as exc:
            if self.engine.status!='FAILED':raise
            try:self._finish()
            except Exception as verification:
                raise ValueError(f'{self.engine.failure}; failed state could not be verified: {type(verification).__name__}: {verification}') from exc

    def advance(self,*,snapshot=True):
        if type(snapshot) is not bool:raise ValueError('snapshot flag must be boolean')
        if self.engine.status!='RUNNING':raise ValueError('execution is not running')
        self._terminal_if_no_events()
        if self.engine.status=='RUNNING':
            self._step_or_record_failure();self._terminal_if_no_events()
        return self.snapshot() if snapshot else None

    def step(self):
        if self.engine.status!='PAUSED':raise ValueError('execution is not paused')
        self._terminal_if_no_events()
        if self.engine.status=='PAUSED':
            self._step_or_record_failure();self._terminal_if_no_events()
        return self.snapshot()

    def _finish(self):
        if self.final is not None:return
        report=make_report(self.scenario,self.world,self.fleet,monotonic()-self.started)
        self.final=(report,self.journal.finish())

    def snapshot(self):
        clock=self.world.clock;at=self.engine.time
        return {'runId':self.journal.run_id,'scenarioHash':self.scenario.content_hash,
                'engineStatus':self.engine.status,'time':at,'nextEventTime':self.engine.next_time,'lastSeq':len(self.engine.processed)-1,
                'cargo':{cid:asdict(cargo) for cid,cargo in sorted(clock.flow.records.items())},
                'robots':{robot:{'state':meter.state,'position':clock.table.get(robot).trajectory.position_at(at),
                                 'remainingWh':meter.battery.remaining_wh,'trajectoryVersion':clock.table.get(robot).version,
                                 'trajectory':asdict(clock.table.get(robot).trajectory)}
                          for robot,meter in sorted(clock.meters.items())},
                'inboundPorts':dict(clock.flow.inbound_active),'outboundPorts':dict(clock.flow.outbound_active),
                'queues':{port:list(queue) for port,queue in clock.flow.queues.items()},'carriers':dict(clock.flow.carriers),
                'reservations':[{'cell':cell,'cargo':cid} for cell,cid in sorted(clock.flow.reservations.items())],
                'trafficReservations':live_reservations(clock.table)}
