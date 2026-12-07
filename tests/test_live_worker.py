"""Exercise one-owner commands, real pacing, and archive persistence."""
import tempfile
import time
import unittest

from gridfleet.config import ScenarioConfig
from gridfleet.live_worker import LiveWorker
from gridfleet.run_archive import RunArchive
from gridfleet.scenario import Scenario
from gridfleet.workload import Inbound,Outbound,Workload
from test_fleet_mixed import MAP

class WorkerTests(unittest.TestCase):
    def test_commands_are_idempotent_and_only_step_while_paused(self):
        scenario=Scenario.create(MAP,Workload((Inbound('new',0,'in1'),),
            (Outbound('initial',0,'out1'),Outbound('new',200,'out2')),('initial',)),ScenarioConfig(robot_count=2,seed=1))
        with tempfile.TemporaryDirectory() as directory:
            worker=LiveWorker(scenario,directory);run_id=worker.ready.result(timeout=15)
            start=worker.command('1','start');self.assertEqual(start.result(timeout=15)['actualState'],'RUNNING')
            self.assertIs(worker.command('1','start'),start)
            with self.assertRaises(ValueError):worker.command('1','pause')
            paused=worker.command('2','pause').result(timeout=15);self.assertEqual(paused['actualState'],'PAUSED')
            before=worker.snapshot();time.sleep(.05);self.assertEqual(before,worker.snapshot())
            stepped=worker.command('3','step').result(timeout=15)
            self.assertGreaterEqual(stepped['simTime'],before['time']);self.assertEqual(stepped['actualState'],'PAUSED')
            worker.command('4','setSpeed',speed=10).result(timeout=15)
            stopped=worker.command('5','stop').result(timeout=15);self.assertEqual(stopped['actualState'],'STOPPED')
            worker.thread.join(timeout=5);self.assertFalse(worker.thread.is_alive())
            self.assertEqual(RunArchive(directory).load(run_id)[0]['status']['status'],'STOPPED')
            self.assertEqual(worker.command('5','stop').result(timeout=1),stopped)
            with self.assertRaises(ValueError):worker.command('6','resume')

    def test_different_speeds_preserve_actual_event_order_and_results(self):
        from gridfleet.headless import run_headless
        scenario=Scenario.create(MAP,Workload((Inbound('new',0,'in1'),),
            (Outbound('initial',0,'out1'),Outbound('new',200,'out2')),('initial',)),ScenarioConfig(robot_count=2,seed=1))
        expected=run_headless(scenario,record_journal=True);expected_log=expected.pop('journal');expected.pop('wallSeconds')
        with tempfile.TemporaryDirectory() as directory:
            for speed in (500,1000,None):
                worker=LiveWorker(scenario,directory);run_id=worker.ready.result(timeout=15)
                if speed is None:
                    self.assertEqual(worker.command('mode','headless').result(timeout=15)['mode'],'HEADLESS')
                    self.assertEqual(worker.snapshot()['playback']['mode'],'HEADLESS')
                else:worker.command('speed','setSpeed',speed=speed).result(timeout=15)
                worker.command('start','start').result(timeout=15)
                worker.thread.join(timeout=30);self.assertFalse(worker.thread.is_alive())
                report,journal=RunArchive(directory).load(run_id);report.pop('wallSeconds')
                import json
                self.assertEqual(report,json.loads(json.dumps(expected)))
                self.assertEqual(journal['payload']['events'],json.loads(json.dumps(expected_log['payload']['events'])))

    def test_batch_activity_tracks_real_worker_and_queued_pause(self):
        from threading import Event
        from unittest.mock import patch
        from gridfleet.live_execution import LiveExecution
        scenario=Scenario.create(MAP,Workload((Inbound('new',0,'in1'),),
            (Outbound('initial',0,'out1'),Outbound('new',200,'out2')),('initial',)),ScenarioConfig(robot_count=2,seed=1))
        entered=Event();release=Event();original=LiveExecution.advance
        def controlled(execution,*args,**kwargs):
            entered.set()
            if not release.wait(15):raise RuntimeError('test batch did not release')
            return original(execution,*args,**kwargs)
        with tempfile.TemporaryDirectory() as directory,patch.object(LiveExecution,'advance',controlled):
            worker=LiveWorker(scenario,directory)
            try:
                worker.ready.result(timeout=15);self.assertIsNone(worker.batch_activity())
                worker.command('headless','headless').result(timeout=15)
                worker.command('start','start').result(timeout=15)
                self.assertTrue(entered.wait(15));time.sleep(.03)
                first_batch,elapsed=worker.batch_activity();self.assertGreaterEqual(elapsed,.02)
                paused=worker.command('pause','pause');self.assertFalse(paused.done())
                release.set();self.assertEqual(paused.result(timeout=15)['actualState'],'PAUSED')
                self.assertIsNone(worker.batch_activity())
                entered.clear();release.clear();worker.command('resume','resume').result(timeout=15)
                self.assertTrue(entered.wait(15));self.assertNotEqual(worker.batch_activity()[0],first_batch)
                paused_again=worker.command('pause-again','pause');release.set()
                self.assertEqual(paused_again.result(timeout=15)['actualState'],'PAUSED')
                self.assertIsNone(worker.batch_activity())
                worker.command('stop','stop').result(timeout=15);worker.thread.join(timeout=15)
            finally:release.set()

    def test_terminal_archive_failure_is_reported_and_worker_exits(self):
        from unittest.mock import patch
        scenario=Scenario.create(MAP,Workload((),(),()),ScenarioConfig(robot_count=1))
        with tempfile.TemporaryDirectory() as directory,patch.object(RunArchive,'store',side_effect=ValueError('injected storage failure')):
            worker=LiveWorker(scenario,directory);worker.ready.result(timeout=15)
            worker.command('start','start').result(timeout=15)
            worker.thread.join(timeout=15);self.assertFalse(worker.thread.is_alive())
            with self.assertRaisesRegex(ValueError,'storage failure'):worker.snapshot()
            with self.assertRaisesRegex(ValueError,'storage failure'):worker.command('next','start')

    def test_natural_completion_archives_without_commands(self):
        scenario=Scenario.create(MAP,Workload((),(),()),ScenarioConfig(robot_count=1))
        with tempfile.TemporaryDirectory() as directory:
            worker=LiveWorker(scenario,directory);run_id=worker.ready.result(timeout=15)
            worker.command('start','start').result(timeout=15)
            worker.thread.join(timeout=15);self.assertFalse(worker.thread.is_alive())
            self.assertEqual(worker.snapshot()['engineStatus'],'COMPLETED')
            self.assertEqual(RunArchive(directory).load(run_id)[0]['status']['status'],'COMPLETED')
