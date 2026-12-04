"""Event-boundary control is tested against independent real headless runs."""
import json
import tempfile
import unittest

from gridfleet.config import ScenarioConfig
from gridfleet.headless import run_headless
from gridfleet.live_execution import LiveExecution
from gridfleet.run_archive import RunArchive
from gridfleet.scenario import Scenario
from gridfleet.workload import Inbound,Outbound,Workload
from test_fleet_mixed import MAP


class LiveExecutionTests(unittest.TestCase):
    def scenario(self):
        return Scenario.create(MAP,Workload((Inbound('new',0,'in1'),),
            (Outbound('initial',0,'out1'),Outbound('new',200,'out2')),('initial',)),ScenarioConfig(robot_count=2,seed=1))

    def test_pause_step_resume_matches_headless(self):
        scenario=self.scenario();expected=run_headless(scenario,record_journal=True)
        expected_journal=expected.pop('journal');expected.pop('wallSeconds')
        live=LiveExecution(scenario);live.start();live.advance();live.pause()
        paused=live.snapshot()
        from math import isfinite
        expected_reservations=[{'robot':robot,'cell':list(item.cell),'start':item.start,
            'end':item.end if isfinite(item.end) else None} for robot in sorted(live.world.clock.table.robot_ids())
            for item in live.world.clock.table.get(robot).intervals]
        self.assertEqual(paused['trafficReservations'],expected_reservations)
        json.dumps(paused,allow_nan=False)
        with self.assertRaises(ValueError):live.advance()
        self.assertEqual(live.snapshot(),paused)
        live.step();self.assertEqual(live.engine.status,'PAUSED')
        live.resume()
        while live.engine.status=='RUNNING':live.advance()
        report,journal=live.final;report.pop('wallSeconds')
        self.assertEqual(report,expected)
        self.assertEqual(journal['payload']['events'],expected_journal['payload']['events'])
        with tempfile.TemporaryDirectory() as directory:
            archive=RunArchive(directory);run_id=archive.store(report,journal)
            self.assertEqual(archive.load(run_id)[0]['status']['status'],'COMPLETED')

    def test_stop_retains_actual_unfinished_state_and_is_archivable(self):
        live=LiveExecution(self.scenario());live.start();live.advance();before=live.snapshot();live.stop()
        self.assertEqual(live.engine.status,'STOPPED');self.assertEqual(live.engine.time,before['time'])
        report,journal=live.final
        self.assertEqual(report['status']['status'],'STOPPED');self.assertTrue(report['status']['unfinished'])
        with tempfile.TemporaryDirectory() as directory:
            archive=RunArchive(directory);run_id=archive.store(report,journal)
            self.assertEqual(archive.load(run_id)[1]['payload']['status'],'STOPPED')
        with self.assertRaises(ValueError):live.resume()

    def test_invalid_commands_are_rejected(self):
        live=LiveExecution(self.scenario())
        for action in (live.pause,live.resume,live.stop,live.step,live.advance):
            with self.assertRaises(ValueError):action()
        live.start()
        with self.assertRaises(ValueError):live.start()
        with self.assertRaises(ValueError):live.step()
