"""Exercise the real FastAPI archive and reconnectable replay endpoints."""
import tempfile
import unittest

from fastapi.testclient import TestClient
from gridfleet.api import create_app
from gridfleet.config import ScenarioConfig
from gridfleet.headless import run_headless
from gridfleet.journal import open_journal
from gridfleet.run_archive import RunArchive
from gridfleet.scenario import Scenario
from gridfleet.workload import Inbound,Outbound,Workload
from test_fleet_mixed import MAP


class ArchiveApiTests(unittest.TestCase):
    def test_http_and_websocket_reconnect_match_actual_record(self):
        scenario=Scenario.create(MAP,Workload((Inbound('new',0,'in1'),),
            (Outbound('initial',0,'out1'),Outbound('new',200,'out2')),('initial',)),ScenarioConfig(robot_count=2,seed=1))
        report=run_headless(scenario,record_journal=True);envelope=report.pop('journal')
        with tempfile.TemporaryDirectory() as directory:
            run_id=RunArchive(directory).store(report,envelope);reference=open_journal(envelope)
            with TestClient(create_app(directory)) as client:
                listing=client.get('/api/runs').json();self.assertEqual(listing['runs'][0]['run_id'],run_id)
                self.assertEqual(client.get(f'/api/runs/{run_id}').json()['scenarioHash'],scenario.content_hash)
                self.assertEqual(client.get(f'/api/runs/{run_id}/report').json()['status']['status'],'COMPLETED')
                at=reference.duration/2
                self.assertEqual(client.get(f'/api/runs/{run_id}/replay',params={'time':at}).json(),
                    __import__('json').loads(__import__('json').dumps(reference.seek(at))))
                heat=client.get(f'/api/runs/{run_id}/heatmap');self.assertEqual(heat.status_code,200,heat.text)
                self.assertEqual(heat.json()['metric'],'robot_center_seconds')
                self.assertAlmostEqual(heat.json()['robotSeconds'],2*reference.duration,places=7)
                events=[];after=-1
                while True:
                    page=client.get(f'/api/runs/{run_id}/events',params={'after':after,'limit':3}).json()
                    events.extend(page['events']);after=page['nextAfter']
                    if not page['hasMore']:break
                self.assertEqual(events,envelope['payload']['events'])
                import json
                for query in ('new','MOVE','R-0001','no-such-event'):
                    found=[];after=-1
                    while True:
                        page=client.get(f'/api/runs/{run_id}/events',params={'after':after,'limit':2,'search':query}).json()
                        found.extend(page['events']);after=page['nextAfter']
                        if not page['hasMore']:break
                    expected=[e for e in events if query.casefold() in json.dumps(e,ensure_ascii=False,sort_keys=True).casefold()]
                    self.assertEqual(found,expected)
                self.assertEqual(client.get(f'/api/runs/{run_id}/events',params={'search':'x'*129}).status_code,422)
                self.assertEqual(client.get(f'/api/runs/{run_id}/events',params={'after':10**30}).json()['events'],[])
                for _ in range(2):
                    with client.websocket_connect(f'/ws/runs/{run_id}') as socket:
                        initial=socket.receive_json();self.assertEqual(initial['simTime'],0)
                        socket.send_json({'type':'SEEK','time':at});snapshot=socket.receive_json()
                        self.assertEqual(snapshot['payload'],client.get(f'/api/runs/{run_id}/replay',params={'time':at}).json())
                        self.assertEqual(snapshot['seq'],sum(event['time']<=at for event in events)-1)
                        socket.send_json({'type':'SEEK','time':reference.duration+1})
                        self.assertEqual(socket.receive_json()['type'],'ERROR')
                invalid=client.get('/api/runs/invalid/report');self.assertEqual(invalid.status_code,400)
                self.assertIn('requestId',invalid.json())
                self.assertEqual(client.get(f'/api/runs/{run_id}/events',params={'limit':1001}).status_code,422)

    def test_loopback_server_with_real_http_and_websocket(self):
        import json
        import socket
        import subprocess
        import sys
        import time
        from urllib.error import URLError
        from urllib.request import urlopen
        from websockets.sync.client import connect
        scenario=Scenario.create(MAP,Workload((),(),()),ScenarioConfig(robot_count=1))
        report=run_headless(scenario,record_journal=True);envelope=report.pop('journal')
        with tempfile.TemporaryDirectory() as directory:
            run_id=RunArchive(directory).store(report,envelope)
            with socket.socket() as listener:
                listener.bind(('127.0.0.1',0));port=listener.getsockname()[1]
            process=subprocess.Popen([sys.executable,'-m','gridfleet','serve','--archive',directory,'--port',str(port)],
                                     stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
            try:
                deadline=time.monotonic()+15
                while True:
                    try:
                        with urlopen(f'http://127.0.0.1:{port}/api/runs',timeout=1) as response:
                            listing=json.load(response)
                        break
                    except (OSError,URLError):
                        if process.poll() is not None or time.monotonic()>deadline:raise
                        time.sleep(.1)
                self.assertEqual(listing['runs'][0]['run_id'],run_id)
                with connect(f'ws://127.0.0.1:{port}/ws/runs/{run_id}',open_timeout=5) as websocket:
                    message=json.loads(websocket.recv(timeout=5))
                    self.assertEqual(message['type'],'SNAPSHOT');self.assertEqual(message['runId'],run_id)
                    websocket.send(json.dumps({'type':'SEEK','time':0}))
                    self.assertEqual(json.loads(websocket.recv(timeout=5))['payload']['engineStatus'],'COMPLETED')
            finally:
                process.terminate()
                try:process.wait(timeout=10)
                except subprocess.TimeoutExpired:process.kill();process.wait()

    def test_corrupted_archive_is_rejected_by_http(self):
        scenario=Scenario.create(MAP,Workload((),(),()),ScenarioConfig(robot_count=1))
        report=run_headless(scenario,record_journal=True);envelope=report.pop('journal')
        with tempfile.TemporaryDirectory() as directory:
            archive=RunArchive(directory);run_id=archive.store(report,envelope)
            path=archive.files/f'{run_id}.journal.json';path.write_bytes(path.read_bytes()+b' ')
            with TestClient(create_app(directory)) as client:
                response=client.get(f'/api/runs/{run_id}/replay',params={'time':0})
                self.assertEqual(response.status_code,400);self.assertIn('checksum',response.json()['message'])
