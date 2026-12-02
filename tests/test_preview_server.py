"""Exercise the preview HTTP API with a real isolated simulation process."""
import json
from pathlib import Path
import runpy
import shutil
import tempfile
import threading
import time
import unittest
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import Request,urlopen

class PreviewServerTests(unittest.TestCase):
    def test_real_run_invalid_input_and_concurrency(self):
        root=Path(__file__).resolve().parents[1]
        module=runpy.run_path(str(root/"scripts"/"preview_server.py"))
        logging=patch.object(module["PreviewHandler"],"log_message",return_value=None);logging.start();self.addCleanup(logging.stop)
        with tempfile.TemporaryDirectory() as directory:
            directory=Path(directory);shutil.copy(root/"preview"/"data.json",directory/"data.json")
            output=directory/"runtime.json";state_dir=directory/"state";server=module["make_server"](directory,0,output,state_dir)
            thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
            self.addCleanup(server.server_close);self.addCleanup(server.shutdown)
            base=f"http://127.0.0.1:{server.server_port}"
            def post(payload):
                return urlopen(Request(base+"/api/run",data=json.dumps(payload).encode(),headers={"Content-Type":"application/json"}),timeout=5)
            with self.assertRaises(HTTPError) as invalid:post({"robots":30,"seed":1})
            self.assertEqual(invalid.exception.code,400)
            with post({"robots":6,"seed":1}) as response:
                self.assertEqual(response.status,202);job=json.load(response);self.assertEqual(job["state"],"running")
            with self.assertRaises(HTTPError) as conflict:post({"robots":4,"seed":1})
            self.assertEqual(conflict.exception.code,409)
            deadline=time.monotonic()+30
            while True:
                with urlopen(base+"/api/status",timeout=5) as response:status=json.load(response)
                if status["state"]!="running":break
                self.assertLess(time.monotonic(),deadline);time.sleep(.1)
            self.assertEqual(status["state"],"completed",status);self.assertEqual(status["id"],job["id"])
            with urlopen(base+"/data.json",timeout=5) as response:data=json.load(response)
            self.assertEqual((data["status"],data["robots"],data["seed"],data["completed"]),("COMPLETED",6,1,8))
            with urlopen(base+"/api/runs",timeout=5) as response:runs=json.load(response)["runs"]
            self.assertEqual(len(runs),1);self.assertEqual(runs[0]["id"],job["id"])
            self.assertEqual(runs[0]["scenarioHash"],data["scenarioHash"])
            with urlopen(base+"/api/runs/"+job["id"]+"/trace",timeout=5) as response:self.assertEqual(json.load(response),data)
            server.shutdown();thread.join(timeout=5);server.server_close()
            restarted=module["make_server"](directory,0,output,state_dir)
            worker=threading.Thread(target=restarted.serve_forever,daemon=True);worker.start()
            restart_base=f"http://127.0.0.1:{restarted.server_port}"
            with urlopen(restart_base+"/data.json",timeout=5) as response:self.assertEqual(json.load(response),data)
            trace=state_dir/"runs"/(job["id"]+".json");trace.write_text("corrupt")
            with self.assertRaises(HTTPError) as corrupt:urlopen(restart_base+"/api/runs/"+job["id"]+"/trace",timeout=5)
            self.assertEqual(corrupt.exception.code,500)
            restarted.shutdown();worker.join(timeout=5);restarted.server_close()
