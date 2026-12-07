"""Serialize live commands and engine mutations onto one owner thread."""
from concurrent.futures import Future
import json
from math import isfinite
from queue import Empty, Queue
import threading
from time import monotonic

from gridfleet.live_execution import LiveExecution
from gridfleet.run_archive import RunArchive


class LiveWorker:
    def __init__(self,scenario,archive_root):
        self.scenario=scenario;self.archive=RunArchive(archive_root)
        self.ready=Future();self.commands=Queue();self.lock=threading.Lock()
        self.responses={};self.published=None;self.failure=None;self.closed=False;self._batch_started_at=None;self._batch_serial=0
        self.thread=threading.Thread(target=self._work,daemon=True,name='gridfleet-engine')
        self.thread.start()

    def _publish(self,execution,mode,speed):
        snapshot=execution.snapshot();snapshot['playback']={'mode':mode,'speed':speed if mode=='REALTIME' else None}
        encoded=json.dumps(snapshot,ensure_ascii=False,allow_nan=False)
        with self.lock:self.published=encoded

    def snapshot(self):
        with self.lock:
            if self.failure:raise ValueError(self.failure)
            if self.published is None:raise ValueError('simulation is initializing')
            return json.loads(self.published)

    def batch_activity(self):
        """Batch identity and actual wall time, or None between batches."""
        with self.lock:
            return None if self._batch_started_at is None else (self._batch_serial,max(0.0,monotonic()-self._batch_started_at))

    def _run_batch(self,action,*args,**kwargs):
        with self.lock:
            self._batch_serial+=1;self._batch_started_at=monotonic()
        try:return action(*args,**kwargs)
        finally:
            with self.lock:self._batch_started_at=None

    def command(self,command_id,action,*,speed=None):
        if not isinstance(command_id,str) or not command_id or len(command_id)>128:
            raise ValueError('valid commandId required')
        if action not in ('start','pause','resume','stop','step','setSpeed','headless','_reset_stop'):
            raise ValueError('unknown command')
        if action=='setSpeed' and (isinstance(speed,bool) or not isinstance(speed,(int,float))
                                   or not isfinite(speed) or not .1<=speed<=1000):
            raise ValueError('speed must be between 0.1 and 1000')
        if action!='setSpeed' and speed is not None:raise ValueError('speed is only valid for setSpeed')
        with self.lock:
            prior=self.responses.get(command_id)
            if prior is not None:
                if prior[0]!=(action,speed):raise ValueError('commandId already used for another command')
                return prior[1]
            if self.closed or self.failure:raise ValueError(self.failure or "run is terminal")
            future=Future();self.responses[command_id]=((action,speed),future)
            self.commands.put((action,speed,future))
        return future

    def _close(self,reason):
        with self.lock:self.closed=True
        while True:
            try:_,_,future=self.commands.get_nowait();future.set_exception(ValueError(reason))
            except Empty:break

    def _work(self):
        speed=1.;mode='REALTIME';last_publish=monotonic()
        try:
            execution=LiveExecution(self.scenario);self._publish(execution,mode,speed);self.ready.set_result(execution.journal.run_id)
        except Exception as exc:
            with self.lock:self.failure=f'{type(exc).__name__}: {exc}'
            self.ready.set_exception(exc);self._close(self.failure);return
        anchor_wall=monotonic();anchor_sim=execution.engine.time;archived=False
        while True:
            try:
                engine=execution.engine
                if execution.final is not None and not archived:
                    self.archive.store(*execution.final);archived=True
                    self._close("run is terminal");return
                timeout=None
                if engine.status=='RUNNING':
                    target=engine.next_time
                    timeout=0 if target is None or mode=='HEADLESS' else max(0,anchor_wall+(target-anchor_sim)/speed-monotonic())
                try:action,new_speed,future=self.commands.get(timeout=timeout)
                except Empty:
                    self._run_batch(execution.advance,snapshot=False);now=monotonic()
                    if mode!='HEADLESS' or execution.final is not None or now-last_publish>=1:
                        self._publish(execution,mode,speed);last_publish=now
                    continue
                try:
                    if action=='start':execution.start()
                    elif action=='pause':execution.pause()
                    elif action=='resume':execution.resume()
                    elif action=='stop':execution.stop()
                    elif action=='_reset_stop':execution.stop(allow_created=True)
                    elif action=='step':self._run_batch(execution.step)
                    elif action=='setSpeed':speed=float(new_speed);mode='REALTIME'
                    elif action=='headless':mode='HEADLESS'
                    if execution.final is not None and not archived:
                        self.archive.store(*execution.final);archived=True
                    anchor_wall=monotonic();anchor_sim=engine.time
                    self._publish(execution,mode,speed);last_publish=monotonic()
                    future.set_result({'actualState':engine.status,'seq':len(engine.processed)-1,
                                       'simTime':engine.time,'mode':mode,'speed':speed if mode=='REALTIME' else None})
                    if archived:self._close('run is terminal');return
                except Exception as exc:
                    future.set_exception(exc)
                    if engine.status in ('COMPLETED','STALLED','STOPPED','FAILED') and not archived:raise
            except Exception as exc:
                with self.lock:self.failure=f'{type(exc).__name__}: {exc}'
                self._close(self.failure);return
