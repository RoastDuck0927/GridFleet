"""Local-only development preview server for real, bounded small scenarios."""
import argparse
from functools import partial
from http.server import SimpleHTTPRequestHandler,ThreadingHTTPServer
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import uuid

ROOT=Path(__file__).resolve().parents[1]

class PreviewState:
    def __init__(self,directory,output_path=None):
        self.directory=Path(directory);self.output_path=Path(output_path) if output_path else Path(tempfile.gettempdir())/"gridfleet-preview-data.json"
        self.lock=threading.Lock()
        self.status={"state":"idle"}
    def snapshot(self):
        with self.lock:return dict(self.status)
    def start(self,robots,seed):
        with self.lock:
            if self.status["state"]=="running":raise RuntimeError("已有仿真正在运行")
            job=uuid.uuid4().hex;env=dict(os.environ);env["OPENBLAS_NUM_THREADS"]="1"
            command=[sys.executable,str(ROOT/"scripts"/"build_preview.py"),"--robots",str(robots),"--seed",str(seed),"--output",str(self.output_path)]
            process=subprocess.Popen(command,cwd=ROOT,env=env,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
            self.status={"state":"running","id":job,"robots":robots,"seed":seed}
        def finish():
            try:stdout,stderr=process.communicate(timeout=120);timed_out=False
            except subprocess.TimeoutExpired:
                process.kill();stdout,stderr=process.communicate();timed_out=True
            with self.lock:
                if timed_out:
                    self.status={"state":"failed","id":job,"robots":robots,"seed":seed,"reason":"仿真超过 120 秒，已停止"}
                elif process.returncode==0:
                    self.status={"state":"completed","id":job,"robots":robots,"seed":seed}
                else:
                    detail=(stderr.strip().splitlines() or stdout.strip().splitlines() or ["仿真未完成"])[-1]
                    self.status={"state":"failed","id":job,"robots":robots,"seed":seed,"reason":detail[:500]}
        threading.Thread(target=finish,daemon=True).start()
        return self.snapshot()

class PreviewHandler(SimpleHTTPRequestHandler):
    def __init__(self,*args,directory=None,state=None,**kwargs):
        self.state=state
        super().__init__(*args,directory=str(directory),**kwargs)
    def send_json(self,status,data):
        body=json.dumps(data,ensure_ascii=False).encode("utf-8")
        self.send_response(status);self.send_header("Content-Type","application/json; charset=utf-8")
        self.send_header("Cache-Control","no-store");self.send_header("Content-Length",str(len(body)))
        self.end_headers();self.wfile.write(body)
    def do_GET(self):
        if self.path=="/api/status":return self.send_json(200,self.state.snapshot())
        if self.path=="/data.json" and self.state.output_path.exists():
            try:body=self.state.output_path.read_bytes()
            except OSError:return self.send_json(500,{"error":"无法读取仿真结果"})
            self.send_response(200);self.send_header("Content-Type","application/json; charset=utf-8")
            self.send_header("Cache-Control","no-store");self.send_header("Content-Length",str(len(body)))
            self.end_headers();self.wfile.write(body);return
        return super().do_GET()
    def do_POST(self):
        if self.path!="/api/run":return self.send_json(404,{"error":"未知操作"})
        try:
            length=int(self.headers.get("Content-Length","0"))
            if not 0<length<=1024:raise ValueError("请求内容无效")
            data=json.loads(self.rfile.read(length))
            if not isinstance(data,dict) or set(data)!={"robots","seed"}:raise ValueError("请求内容无效")
            robots,seed=data["robots"],data["seed"]
            if type(robots) is not int or robots not in (4,6,8) or type(seed) is not int or not 1<=seed<=9999:
                raise ValueError("请选择 4、6 或 8 辆车，种子须为 1–9999 的整数")
            result=self.state.start(robots,seed)
        except (ValueError,UnicodeDecodeError):return self.send_json(400,{"error":"请求内容无效"})
        except RuntimeError as error:return self.send_json(409,{"error":str(error)})
        except OSError:return self.send_json(500,{"error":"无法启动仿真"})
        return self.send_json(202,result)

def make_server(directory,port=8765,output_path=None):
    state=PreviewState(directory,output_path)
    handler=partial(PreviewHandler,directory=directory,state=state)
    return ThreadingHTTPServer(("127.0.0.1",port),handler)

def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument("--port",type=int,default=8765)
    parser.add_argument("--output",type=Path,default=None)
    args=parser.parse_args();server=make_server(ROOT/"preview",args.port,args.output)
    print(f"GridFleet preview listening on 127.0.0.1:{server.server_port}",flush=True)
    try:server.serve_forever()
    except KeyboardInterrupt:pass
    finally:server.server_close()

if __name__=="__main__":main()
