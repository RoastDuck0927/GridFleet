"""Persist real validated scenarios and reuse them in actual runs."""
import hashlib,json,sqlite3,tempfile,time,unittest
from dataclasses import asdict
from fastapi.testclient import TestClient
from gridfleet.api import create_app
from gridfleet.workload import Inbound,Outbound,Workload
from test_fleet_mixed import MAP

class ScenarioApiTests(unittest.TestCase):
    def scenario(self):
        work=Workload((Inbound('new',0,'in1'),),(Outbound('initial',0,'out1'),Outbound('new',200,'out2')),('initial',))
        return {'map':MAP.to_dict(),'workload':asdict(work),'config':{'robot_count':2,'seed':1,'assignment':'nearest'},
                'algorithms':{'initial_beam_width':3,'initial_weights':{'outbound':.5}}}
    def test_persist_restart_and_create_real_run(self):
        with tempfile.TemporaryDirectory() as directory:
            with TestClient(create_app(directory)) as client:
                self.assertEqual(client.get('/api/scenarios').json()['scenarios'],[])
                self.assertEqual(client.post('/api/scenarios',json={'name':' ','scenario':self.scenario()}).status_code,400)
                saved=client.post('/api/scenarios',json={'name':'测试场景','scenario':self.scenario()});self.assertEqual(saved.status_code,200,saved.text)
                ident=saved.json()['id'];scenario_hash=saved.json()['scenario_hash']
                self.assertEqual(len(client.get('/api/scenarios').json()['scenarios']),1)
            with TestClient(create_app(directory)) as client:
                loaded=client.get(f'/api/scenarios/{ident}');self.assertEqual(loaded.status_code,200,loaded.text);data=loaded.json()['scenario']
                self.assertEqual(data['scenarioHash'],scenario_hash);self.assertEqual(data['algorithms']['initial_beam_width'],3)
                self.assertEqual(data['algorithms']['initial_weights']['outbound'],.5);self.assertEqual(data['config']['assignment'],'nearest')
                self.assertEqual(data['workload']['initial'],['initial'])
                def javascript_numbers(value):
                    if isinstance(value,dict):return {k:javascript_numbers(v) for k,v in value.items()}
                    if isinstance(value,list):return [javascript_numbers(v) for v in value]
                    if type(value) is float and value.is_integer():return int(value)
                    return value
                run=client.post('/api/runs',json=javascript_numbers(data));self.assertEqual(run.status_code,200,run.text);run_id=run.json()['runId']
                self.assertEqual(run.json()['scenarioHash'],scenario_hash)
                frozen=client.get(f'/api/runs/{run_id}/scenario').json();self.assertEqual(frozen['algorithms'],data['algorithms'])
                for action in ('headless','start'):
                    self.assertEqual(client.post(f'/api/runs/{run_id}/commands',json={'commandId':action,'command':action}).status_code,200)
                deadline=time.monotonic()+20
                while time.monotonic()<deadline:
                    result=client.get(f'/api/runs/{run_id}/report')
                    if result.status_code==200:break
                    time.sleep(.05)
                self.assertEqual(result.status_code,200,result.text);self.assertEqual(result.json()['status']['status'],'COMPLETED')
    def test_invalid_algorithms_and_corrupt_saved_scenario_are_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            with TestClient(create_app(directory)) as client:
                invalid=self.scenario();invalid['algorithms']={'initial_beam_width':0}
                self.assertEqual(client.post('/api/scenarios',json={'name':'bad','scenario':invalid}).status_code,400)
                self.assertEqual(client.post('/api/runs',json=invalid).status_code,400)
                ident=client.post('/api/scenarios',json={'name':'ok','scenario':self.scenario()}).json()['id']
                self.assertEqual(client.get('/api/scenarios/invalid').status_code,400)
                with sqlite3.connect(directory+'/scenarios.sqlite3') as db:
                    raw=db.execute('SELECT content FROM scenarios WHERE id=?',(ident,)).fetchone()[0]
                    changed=json.loads(raw);changed['config']['seed']=9
                    encoded=json.dumps(changed,ensure_ascii=False,sort_keys=True,separators=(',',':'))
                    db.execute('UPDATE scenarios SET content=? WHERE id=?',(encoded,ident))
                self.assertIn('checksum',client.get(f'/api/scenarios/{ident}').json()['message'])
                with sqlite3.connect(directory+'/scenarios.sqlite3') as db:
                    db.execute('UPDATE scenarios SET checksum=? WHERE id=?',(hashlib.sha256(encoded.encode()).hexdigest(),ident))
                self.assertIn('scenario hash',client.get(f'/api/scenarios/{ident}').json()['message'])
