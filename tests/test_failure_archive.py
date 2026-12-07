"""Real engine failures are archived only when world invariants still hold."""
import tempfile,time,unittest
from unittest.mock import patch
from fastapi.testclient import TestClient
from gridfleet.api import create_app
from gridfleet.config import ScenarioConfig
from gridfleet.fleet_mixed_concurrent import FleetMixedConcurrentDispatcher
from gridfleet.headless import run_headless
from gridfleet.journal import open_journal
from gridfleet.live_execution import LiveExecution
from gridfleet.run_archive import RunArchive
from gridfleet.scenario import Scenario
from gridfleet.workload import Inbound,Outbound,Workload
from test_fleet_mixed import MAP

def scenario():
    return Scenario.create(MAP,Workload((Inbound('new',0,'in1'),),
        (Outbound('initial',0,'out1'),Outbound('new',200,'out2')),('initial',)),ScenarioConfig(robot_count=2,seed=1))

def inject_failure(fleet):
    def fail(clock,at,runner):raise ValueError('no charger safely reachable with conservative waiting energy')
    fleet.runner.add_after_batch(fail)

class FailureArchiveTests(unittest.TestCase):
    def test_headless_preserves_consistent_failed_state_and_reason(self):
        class FailingFleet(FleetMixedConcurrentDispatcher):
            def __init__(self,world):super().__init__(world);inject_failure(self)
        with patch('gridfleet.headless.FleetMixedConcurrentDispatcher',FailingFleet):report=run_headless(scenario(),record_journal=True)
        journal=report.pop('journal');self.assertEqual(report['status']['status'],'FAILED')
        self.assertIn('no charger safely reachable',report['status']['engine_reason'])
        self.assertEqual(report['status']['cargo']['planned_outbound'],2)
        self.assertEqual(open_journal(journal).seek(report['status']['logical_seconds'])['engineStatus'],'FAILED')
        with tempfile.TemporaryDirectory() as directory:
            archive=RunArchive(directory);ident=archive.store(report,journal)
            self.assertEqual(archive.load(ident)[0]['status']['status'],'FAILED')

    def test_live_failed_state_archived_but_corrupt_world_rejected(self):
        live=LiveExecution(scenario());inject_failure(live.fleet);live.start();live.advance()
        self.assertEqual(live.engine.status,'FAILED');self.assertIsNotNone(live.final)
        self.assertIn('no charger safely reachable',live.final[0]['status']['engine_reason'])
        broken=LiveExecution(scenario())
        def corrupt(clock,at,runner):clock.flow.time+=1;raise ValueError('injected state corruption')
        broken.fleet.runner.add_after_batch(corrupt);broken.start()
        with self.assertRaisesRegex(ValueError,'failed state could not be verified'):broken.advance()
        self.assertIsNone(broken.final)

    def test_live_api_archives_real_engine_failure(self):
        from dataclasses import asdict
        class FailingLive(LiveExecution):
            def __init__(self,value):super().__init__(value);inject_failure(self.fleet)
        with tempfile.TemporaryDirectory() as directory,patch('gridfleet.live_worker.LiveExecution',FailingLive):
            with TestClient(create_app(directory)) as client:
                work=scenario().workload
                created=client.post('/api/runs',json={'map':MAP.to_dict(),'workload':asdict(work),'config':{'robot_count':2,'seed':1}})
                self.assertEqual(created.status_code,200,created.text);ident=created.json()['runId']
                for action in ('headless','start'):
                    result=client.post(f'/api/runs/{ident}/commands',json={'commandId':action,'command':action})
                    self.assertEqual(result.status_code,200,result.text)
                deadline=time.monotonic()+10
                while time.monotonic()<deadline:
                    saved=client.get(f'/api/runs/{ident}/report')
                    if saved.status_code==200:break
                    time.sleep(.05)
                self.assertEqual(saved.status_code,200,saved.text);self.assertEqual(saved.json()['status']['status'],'FAILED')
                self.assertIn('no charger safely reachable',saved.json()['status']['engine_reason'])
