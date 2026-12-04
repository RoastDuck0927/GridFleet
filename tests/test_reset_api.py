"""Reset must archive real state and create an independent identical scenario."""
from dataclasses import asdict
import tempfile
import time
import unittest
from fastapi.testclient import TestClient
from gridfleet.api import create_app
from gridfleet.workload import Inbound,Outbound,Workload
from test_fleet_mixed import MAP

class ResetTests(unittest.TestCase):
    def test_real_network_reset_retains_old_run(self):
        import socket
        import subprocess
        import sys
        import httpx
        work=Workload((Inbound('new',0,'in1'),),(Outbound('initial',0,'out1'),Outbound('new',200,'out2')),('initial',))
        with tempfile.TemporaryDirectory() as directory:
            with socket.socket() as sock:
                sock.bind(('127.0.0.1',0));port=sock.getsockname()[1]
            process=subprocess.Popen([sys.executable,'-m','gridfleet','serve','--archive',directory,'--port',str(port)],
                                     stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
            base=f'http://127.0.0.1:{port}';deadline=time.monotonic()+15
            try:
                with httpx.Client(timeout=15,trust_env=False) as client:
                    while True:
                        try:client.get(base+'/api/live').raise_for_status();break
                        except httpx.TransportError:
                            if process.poll() is not None or time.monotonic()>deadline:raise
                            time.sleep(.1)
                    response=client.post(base+'/api/runs',json={'map':MAP.to_dict(),'workload':asdict(work),'config':{'robot_count':2,'seed':1}})
                    response.raise_for_status();run_id=response.json()['runId']
                    response=client.post(f'{base}/api/runs/{run_id}/commands',json={'commandId':'reset','command':'reset'})
                    response.raise_for_status();result=response.json();deadline=time.monotonic()+30
                    while result['state']=='PENDING' and time.monotonic()<deadline:
                        time.sleep(.02);result=client.get(f'{base}/api/runs/{run_id}/commands/reset').json()
                    self.assertEqual(result['state'],'ACKNOWLEDGED');self.assertNotEqual(result['newRunId'],run_id)
                    self.assertEqual(client.get(f'{base}/api/runs/{run_id}/report').json()['status']['status'],'STOPPED')
            finally:
                process.terminate()
                try:process.wait(timeout=10)
                except subprocess.TimeoutExpired:process.kill();process.wait()

    def test_created_running_and_terminal_reset_are_idempotent(self):
        work=Workload((Inbound('new',0,'in1'),),(Outbound('initial',0,'out1'),Outbound('new',200,'out2')),('initial',))
        payload={'map':MAP.to_dict(),'workload':asdict(work),'config':{'robot_count':2,'seed':1}}
        with tempfile.TemporaryDirectory() as directory,TestClient(create_app(directory)) as client:
            created=client.post('/api/runs',json=payload);self.assertEqual(created.status_code,200,created.text)
            first=created.json()['runId'];scenario_hash=created.json()['scenarioHash']
            original=client.get(f'/api/runs/{first}/snapshot').json()
            def command(run_id,command_id,action):
                response=client.post(f'/api/runs/{run_id}/commands',json={'commandId':command_id,'command':action})
                self.assertEqual(response.status_code,200,response.text);data=response.json();deadline=time.monotonic()+30
                while data['state']=='PENDING' and time.monotonic()<deadline:
                    time.sleep(.02);response=client.get(f'/api/runs/{run_id}/commands/{command_id}')
                    self.assertEqual(response.status_code,200,response.text);data=response.json()
                self.assertEqual(data['state'],'ACKNOWLEDGED');return data
            initial=command(first,'reset-1','reset');second=initial['newRunId']
            self.assertNotEqual(first,second);self.assertEqual(initial['scenarioHash'],scenario_hash)
            restored=client.get(f'/api/runs/{second}/snapshot').json()
            for key in ('cargo','robots','inboundPorts','outboundPorts','queues','carriers','reservations'):
                self.assertEqual(restored[key],original[key])
            self.assertEqual(client.get(f'/api/runs/{first}/events').json()['events'],[])
            self.assertEqual(client.get(f'/api/runs/{first}/report').json()['status']['status'],'STOPPED')
            self.assertEqual(client.get(f'/api/runs/{first}/report').json()['status']['logical_seconds'],0)
            self.assertEqual(command(first,'reset-1','reset')['newRunId'],second)
            self.assertEqual(client.post(f'/api/runs/{first}/commands',json={'commandId':'reset-1','command':'start'}).status_code,400)
            self.assertEqual(command(second,'start','start')['actualState'],'RUNNING')
            self.assertEqual(client.post(f'/api/runs/{second}/commands',json={'commandId':'start','command':'reset'}).status_code,400)
            running=command(second,'reset-2','reset');third=running['newRunId']
            self.assertEqual(client.get(f'/api/runs/{second}/report').json()['status']['status'],'STOPPED')
            self.assertEqual(client.get(f'/api/runs/{third}/snapshot').json()['engineStatus'],'CREATED')
            command(third,'start-3','start');command(third,'stop-3','stop')
            terminal=command(third,'reset-3','reset');fourth=terminal['newRunId']
            self.assertEqual(client.get(f'/api/runs/{third}/report').json()['status']['status'],'STOPPED')
            self.assertEqual(client.get(f'/api/runs/{fourth}/snapshot').json()['scenarioHash'],scenario_hash)
            self.assertEqual(len(client.get('/api/runs').json()['runs']),3)
            self.assertEqual(client.post(f'/api/runs/{fourth}/commands',json={'commandId':[],'command':'start'}).status_code,400)
            self.assertEqual(client.post(f'/api/runs/{fourth}/commands',json={'commandId':'private','command':'_reset_stop'}).status_code,400)
            command(fourth,'cleanup-start','start');command(fourth,'cleanup-stop','stop')
