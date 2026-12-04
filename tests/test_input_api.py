"""Real map validation, XLSX generation, and bounded multipart imports."""
import base64
from dataclasses import asdict
from io import BytesIO
import json
import tempfile
import unittest
from zipfile import ZIP_DEFLATED,ZipFile

from fastapi.testclient import TestClient
from openpyxl import load_workbook
from gridfleet.api import create_app
from gridfleet.input_api import MAX_WORKBOOK_BYTES,MAX_WORKBOOK_ENTRIES
from gridfleet.workload import load_workload
from test_fleet_mixed import MAP

class InputApiTests(unittest.TestCase):
    def test_actual_template_generated_workload_and_multipart_roundtrip(self):
        with tempfile.TemporaryDirectory() as directory,TestClient(create_app(directory)) as client:
            default=client.get('/api/maps/default');self.assertEqual(default.status_code,200)
            self.assertEqual((default.json()['rows'],default.json()['cols']),(30,50))
            validated=client.post('/api/maps/validate',json=MAP.to_dict())
            self.assertEqual(validated.status_code,200);self.assertEqual(validated.json()['storageCells'],10)
            invalid=MAP.to_dict();invalid['grid'][0]='X'+invalid['grid'][0][1:]
            self.assertEqual(client.post('/api/maps/validate',json=invalid).status_code,400)
            template=client.get('/api/workloads/template');self.assertEqual(template.status_code,200)
            book=load_workbook(BytesIO(template.content));self.assertEqual(book.sheetnames,['Inbound','Outbound','InitialInventory']);book.close()
            request={'map':MAP.to_dict(),'options':{'seed':42,'initial_count':2,'inbound_count':3}}
            generated=client.post('/api/workloads/generate',json=request)
            self.assertEqual(generated.status_code,200,generated.text);output=generated.json()
            actual=load_workload(BytesIO(base64.b64decode(output['workbookBase64'])),MAP)
            self.assertEqual(output['workload'],json.loads(json.dumps(asdict(actual))))
            repeated=client.post('/api/workloads/generate',json=request).json()
            self.assertEqual(repeated['workload'],output['workload'])
            imported=client.post('/api/workloads/import',data={'map_json':MAP.to_json()},
                files={'workbook':('orders.xlsx',base64.b64decode(output['workbookBase64']),'application/vnd.openxmlformats-officedocument.spreadsheetml.sheet')})
            self.assertEqual(imported.status_code,200,imported.text)
            self.assertEqual(imported.json()['workload'],output['workload'])
            self.assertEqual(imported.json()['counts'],{'initial':2,'inbound':3,'outbound':5})

    def test_real_http_multipart_upload(self):
        import socket
        import subprocess
        import sys
        import time
        import httpx
        from gridfleet.input_api import workbook_bytes
        from gridfleet.workload import Inbound,Outbound,Workload
        work=Workload((Inbound('new',0,'in1'),),(Outbound('new',20,'out1'),),())
        with tempfile.TemporaryDirectory() as directory:
            with socket.socket() as sock:
                sock.bind(('127.0.0.1',0));port=sock.getsockname()[1]
            process=subprocess.Popen([sys.executable,'-m','gridfleet','serve','--archive',directory,'--port',str(port)],
                                     stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
            url=f'http://127.0.0.1:{port}';deadline=time.monotonic()+15
            try:
                with httpx.Client(timeout=10,trust_env=False) as client:
                    while True:
                        try:client.get(url+'/api/maps/default').raise_for_status();break
                        except httpx.TransportError:
                            if process.poll() is not None or time.monotonic()>deadline:raise
                            time.sleep(.1)
                    response=client.post(url+'/api/workloads/import',data={'map_json':MAP.to_json()},
                        files={'workbook':('input.xlsx',workbook_bytes(work),'application/vnd.openxmlformats-officedocument.spreadsheetml.sheet')})
                    self.assertEqual(response.status_code,200,response.text)
                    self.assertEqual(response.json()['workload'],json.loads(json.dumps(asdict(work))))
            finally:
                process.terminate()
                try:process.wait(timeout=10)
                except subprocess.TimeoutExpired:process.kill();process.wait()

    def test_real_invalid_rows_and_upload_limits_are_reported(self):
        with tempfile.TemporaryDirectory() as directory,TestClient(create_app(directory)) as client:
            book=load_workbook(BytesIO(client.get('/api/workloads/template').content))
            book['Inbound'].append(('bad',-1,'in1'));output=BytesIO();book.save(output);book.close()
            def upload(data):return client.post('/api/workloads/import',data={'map_json':MAP.to_json()},files={'workbook':('orders.xlsx',data)})
            invalid=upload(output.getvalue());self.assertEqual(invalid.status_code,400,invalid.text)
            self.assertEqual(invalid.json()['code'],'INVALID_WORKLOAD')
            self.assertTrue(any(item['sheet']=='Inbound' and item['row']==2 for item in invalid.json()['details']))
            oversized_request=client.post('/api/workloads/import',content=b'x'*(MAX_WORKBOOK_BYTES+2*1024*1024+65537),headers={'Content-Type':'multipart/form-data; boundary=x'})
            self.assertEqual(oversized_request.status_code,413)
            too_large=upload(b'x'*(MAX_WORKBOOK_BYTES+1));self.assertEqual(too_large.status_code,400)
            self.assertIn('size limit',too_large.json()['message'])
            archive=BytesIO()
            with ZipFile(archive,'w',compression=ZIP_DEFLATED) as bundle:
                for i in range(MAX_WORKBOOK_ENTRIES+1):bundle.writestr(f'{i}.xml','')
            too_many=upload(archive.getvalue());self.assertEqual(too_many.status_code,400)
            self.assertIn('unpacked limits',too_many.json()['message'])
            self.assertEqual(upload(b'not an xlsx').status_code,400)
            self.assertEqual(client.post('/api/workloads/generate',json={'map':MAP.to_dict(),'options':{'seed':1,'inbound_count':100001}}).status_code,400)
