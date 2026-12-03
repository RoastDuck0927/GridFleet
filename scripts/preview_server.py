"""Local-only development preview server for real, bounded small scenarios."""
import argparse
from functools import partial
from http.server import SimpleHTTPRequestHandler,ThreadingHTTPServer
import json
import os
from pathlib import Path
import subprocess
import sqlite3
import sys
import tempfile
import threading
import uuid

from gridfleet.preview_store import PreviewStore

ROOT=Path(__file__).resolve().parents[1]

class PreviewState:
    def __init__(self,directory,output_path=None,state_dir=None):
        self.directory=Path(directory);self.output_path=Path(output_path) if output_path else Path(tempfile.gettempdir())/"gridfleet-preview-data.json"
        self.store=PreviewStore(state_dir if state_dir else Path.home()/".local/share/gridfleet-preview")
        self.lock=threading.Lock()
        self.status={"state":"idle"}
    def snapshot(self):
        with self.lock:return dict(self.status)
    def start(self,robots,seed):
        with self.lock:
            if self.status["state"]=="running":raise RuntimeError("已有仿真正在运行")
            job=uuid.uuid4().hex;env=dict(os.environ);env["OPENBLAS_NUM_THREADS"]="1"
            pending=self.store.pending(job)
            command=[sys.executable,str(ROOT/"scripts"/"build_preview.py"),"--robots",str(robots),"--seed",str(seed),"--output",str(pending)]
            process=subprocess.Popen(command,cwd=ROOT,env=env,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
            self.status={"state":"running","id":job,"robots":robots,"seed":seed}
        def finish():
            def cleanup():
                try:pending.unlink(missing_ok=True)
                except OSError:pass
            try:stdout,stderr=process.communicate(timeout=120);timed_out=False
            except subprocess.TimeoutExpired:
                process.kill();stdout,stderr=process.communicate();timed_out=True
            with self.lock:
                if timed_out:
                    cleanup()
                    self.status={"state":"failed","id":job,"robots":robots,"seed":seed,"reason":"仿真超过 120 秒，已停止"}
                elif process.returncode==0:
                    try:self.store.save(job,pending,robots,seed)
                    except (OSError,ValueError,sqlite3.Error) as error:
                        cleanup()
                        self.status={"state":"failed","id":job,"robots":robots,"seed":seed,"reason":"保存失败："+str(error)}
                    else:self.status={"state":"completed","id":job,"robots":robots,"seed":seed}
                else:
                    cleanup()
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
        if self.path=="/api/runs":
            try:return self.send_json(200,{"runs":self.state.store.list()})
            except sqlite3.Error:return self.send_json(500,{"error":"无法读取历史记录"})
        if self.path.startswith("/api/runs/"):
            pieces=self.path.split("/")
            if len(pieces)!=5 or pieces[4]!="trace":return self.send_json(404,{"error":"记录不存在"})
            try:body=self.state.store.trace(pieces[3])
            except KeyError:return self.send_json(404,{"error":"记录不存在"})
            except (OSError,ValueError,sqlite3.Error):return self.send_json(500,{"error":"记录损坏或不可读取"})
            return self.send_trace(body)
        if self.path=="/data.json":
            try:runs=self.state.store.list(1)
            except sqlite3.Error:return self.send_json(500,{"error":"无法读取历史记录"})
            if runs:
                try:return self.send_trace(self.state.store.trace(runs[0]["id"]))
                except (OSError,ValueError,KeyError,sqlite3.Error):return self.send_json(500,{"error":"最新记录损坏或不可读取"})
        if self.path=="/data.json" and self.state.output_path.exists():
            try:body=self.state.output_path.read_bytes()
            except OSError:return self.send_json(500,{"error":"无法读取仿真结果"})
            return self.send_trace(body)
        return super().do_GET()
    def send_trace(self,body):
        self.send_response(200);self.send_header("Content-Type","application/json; charset=utf-8")
        self.send_header("Cache-Control","no-store");self.send_header("Content-Length",str(len(body)))
        self.end_headers();self.wfile.write(body)
    def do_POST(self):
        if self.path!="/api/run":return self.send_json(404,{"error":"未知操作"})
        try:
            length=int(self.headers.get("Content-Length","0"))
            if not 0<length<=1024:raise ValueError("请求内容无效")
            data=json.loads(self.rfile.read(length))
            if not isinstance(data,dict) or set(data)!={"robots","seed"}:raise ValueError("请求内容无效")
            robots,seed=data["robots"],data["seed"]
            if type(robots) is not int or robots not in (4,6,8,10,12,16) or type(seed) is not int or not 1<=seed<=9999:
                raise ValueError("请选择 4、6、8、10、12 或 16 辆车，种子须为 1–9999 的整数")
            result=self.state.start(robots,seed)
        except (ValueError,UnicodeDecodeError):return self.send_json(400,{"error":"请求内容无效"})
        except RuntimeError as error:return self.send_json(409,{"error":str(error)})
        except OSError:return self.send_json(500,{"error":"无法启动仿真"})
        return self.send_json(202,result)

def make_server(directory,port=8765,output_path=None,state_dir=None):
    state=PreviewState(directory,output_path,state_dir)
    handler=partial(PreviewHandler,directory=directory,state=state)
    return ThreadingHTTPServer(("127.0.0.1",port),handler)

def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument("--port",type=int,default=8765)
    parser.add_argument("--output",type=Path,default=None);parser.add_argument("--state-dir",type=Path,default=None)
    args=parser.parse_args();server=make_server(ROOT/"preview",args.port,args.output,args.state_dir)
    print(f"GridFleet preview listening on 127.0.0.1:{server.server_port}",flush=True)
    try:server.serve_forever()
    except KeyboardInterrupt:pass
    finally:server.server_close()

if __name__=="__main__":main()
