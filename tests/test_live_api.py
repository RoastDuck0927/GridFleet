"""Drive actual live simulation through HTTP and WebSocket APIs."""
from dataclasses import asdict
import json
import tempfile
import time
import unittest

from fastapi.testclient import TestClient
from gridfleet.api import create_app
from gridfleet.workload import Inbound,Outbound,Workload
from test_fleet_mixed import MAP

class LiveApiTests(unittest.TestCase):
    def test_real_control_and_reconnect_then_archive(self):
        work=Workload((Inbound('new',0,'in1'),),
            (Outbound('initial',0,'out1'),Outbound('new',200,'out2')),('initial',))
        data={'map':MAP.to_dict(),'workload':asdict(work),'config':{'robot_count':2,'seed':1}}
        with tempfile.TemporaryDirectory() as directory:
            with TestClient(create_app(directory)) as client:
                created=client.post('/api/runs',json=data);self.assertEqual(created.status_code,200,created.text)
                run_id=created.json()['runId']
                frozen=client.get(f'/api/runs/{run_id}/scenario');self.assertEqual(frozen.status_code,200)
                self.assertEqual(frozen.json()['map'],data['map']);self.assertEqual(frozen.json()['workload'],json.loads(json.dumps(data['workload'])))
                self.assertEqual(client.get(f'/api/runs/{run_id}/snapshot').json()['nextEventTime'],0)
                self.assertEqual(client.post('/api/runs',json=data).status_code,400)
                def command(command_id,action,**extra):
                    response=client.post(f'/api/runs/{run_id}/commands',json={'commandId':command_id,'command':action,**extra})
                    self.assertEqual(response.status_code,200,response.text);payload=response.json()
                    deadline=time.monotonic()+15
                    while payload['state']=='PENDING' and time.monotonic()<deadline:
                        time.sleep(.01);response=client.get(f'/api/runs/{run_id}/commands/{command_id}')
                        self.assertEqual(response.status_code,200,response.text);payload=response.json()
                    self.assertEqual(payload['state'],'ACKNOWLEDGED');return payload
                self.assertEqual(command('start','start')['actualState'],'RUNNING')
                self.assertEqual(command('pause','pause')['actualState'],'PAUSED')
                snapshot=client.get(f'/api/runs/{run_id}/snapshot').json()
                with client.websocket_connect(f'/ws/runs/{run_id}') as socket:
                    first=socket.receive_json();self.assertEqual(first['payload'],snapshot)
                with client.websocket_connect(f'/ws/runs/{run_id}') as socket:
                    self.assertEqual(socket.receive_json()['payload'],snapshot)
                self.assertEqual(command('step','step')['actualState'],'PAUSED')
                self.assertEqual(command('speed','setSpeed',speed=4)['speed'],4)
                self.assertEqual(command('headless','headless')['mode'],'HEADLESS')
                self.assertEqual(client.get(f'/api/runs/{run_id}/snapshot').json()['playback']['mode'],'HEADLESS')
                self.assertEqual(command('stop','stop')['actualState'],'STOPPED')
                saved=client.get(f'/api/runs/{run_id}/report');self.assertEqual(saved.status_code,200,saved.text)
                self.assertEqual(saved.json()['status']['status'],'STOPPED')
                archived=client.get(f'/api/runs/{run_id}/scenario');self.assertEqual(archived.json(),frozen.json())
                replay=client.get(f'/api/runs/{run_id}/replay',params={'time':snapshot['time']})
                self.assertEqual(replay.status_code,200,replay.text)

    def test_real_network_controls_live_engine(self):
        import json
        import socket
        import subprocess
        import sys
        from urllib.request import Request,urlopen
        from websockets.sync.client import connect
        work=Workload((Inbound('new',0,'in1'),),
            (Outbound('initial',0,'out1'),Outbound('new',200,'out2')),('initial',))
        with tempfile.TemporaryDirectory() as directory:
            with socket.socket() as sock:
                sock.bind(('127.0.0.1',0));port=sock.getsockname()[1]
            process=subprocess.Popen([sys.executable,'-m','gridfleet','serve','--archive',directory,'--port',str(port)],
                                     stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
            base=f'http://127.0.0.1:{port}'
            def call(path,data=None):
                body=None if data is None else json.dumps(data).encode()
                request=Request(base+path,data=body,headers={'Content-Type':'application/json'})
                with urlopen(request,timeout=15) as response:return json.load(response)
            try:
                deadline=time.monotonic()+15
                while True:
                    try:call('/api/live');break
                    except OSError:
                        if process.poll() is not None or time.monotonic()>deadline:raise
                        time.sleep(.1)
                run_id=call('/api/runs',{'map':MAP.to_dict(),'workload':asdict(work),'config':{'robot_count':2,'seed':1}})['runId']
                with connect(f'ws://127.0.0.1:{port}/ws/runs/{run_id}',open_timeout=5) as websocket:
                    self.assertEqual(json.loads(websocket.recv(timeout=5))['payload']['engineStatus'],'CREATED')
                    def send(name):
                        result=call(f'/api/runs/{run_id}/commands',{'commandId':name,'command':name})
                        deadline=time.monotonic()+15
                        while result['state']=='PENDING' and time.monotonic()<deadline:
                            time.sleep(.01);result=call(f'/api/runs/{run_id}/commands/{name}')
                        self.assertEqual(result['state'],'ACKNOWLEDGED');return result
                    self.assertEqual(send('start')['actualState'],'RUNNING')
                    self.assertEqual(send('pause')['actualState'],'PAUSED')
                    self.assertEqual(send('stop')['actualState'],'STOPPED')
                self.assertEqual(call(f'/api/runs/{run_id}/report')['status']['status'],'STOPPED')
            finally:
                process.terminate()
                try:process.wait(timeout=10)
                except subprocess.TimeoutExpired:process.kill();process.wait()

    def test_live_websocket_sends_terminal_snapshot_and_closes_on_reconnect(self):
        from starlette.websockets import WebSocketDisconnect
        work=Workload((),(),())
        with tempfile.TemporaryDirectory() as directory:
            with TestClient(create_app(directory)) as client:
                created=client.post('/api/runs',json={'map':MAP.to_dict(),'workload':asdict(work),'config':{'robot_count':1}})
                self.assertEqual(created.status_code,200,created.text);run_id=created.json()['runId']
                with client.websocket_connect(f'/ws/runs/{run_id}?mode=live') as socket:
                    self.assertEqual(socket.receive_json()['payload']['engineStatus'],'CREATED')
                    self.assertEqual(client.post(f'/api/runs/{run_id}/commands',json={'commandId':'headless','command':'headless'}).status_code,200)
                    self.assertEqual(client.post(f'/api/runs/{run_id}/commands',json={'commandId':'start','command':'start'}).status_code,200)
                    while True:
                        message=socket.receive_json()
                        if message['payload']['engineStatus']=='COMPLETED':break
                    with self.assertRaises(WebSocketDisconnect):socket.receive_json()
                with client.websocket_connect(f'/ws/runs/{run_id}?mode=live') as socket:
                    self.assertEqual(socket.receive_json()['payload']['engineStatus'],'COMPLETED')
                    with self.assertRaises(WebSocketDisconnect):socket.receive_json()
            with TestClient(create_app(directory)) as restarted:
                with restarted.websocket_connect(f'/ws/runs/{run_id}?mode=live') as socket:
                    self.assertEqual(socket.receive_json()['payload']['engineStatus'],'COMPLETED')
                    with self.assertRaises(WebSocketDisconnect):socket.receive_json()

    def test_bad_scenario_rejected_without_starting_worker(self):
        with tempfile.TemporaryDirectory() as directory:
            with TestClient(create_app(directory)) as client:
                self.assertEqual(client.post('/api/runs',json={'map':MAP.to_dict()}).status_code,400)
                self.assertIsNone(client.get('/api/live').json()['run'])
