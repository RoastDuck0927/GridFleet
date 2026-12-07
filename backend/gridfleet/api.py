"""Local application API for real live and verified archived simulations."""
from bisect import bisect_right
from concurrent.futures import Future, TimeoutError as FutureTimeout
from dataclasses import asdict
import asyncio
import threading
from pathlib import Path
from uuid import uuid4

from fastapi import Body, FastAPI, File, Form, Query, Request, UploadFile, WebSocket, WebSocketDisconnect
from fastapi.exceptions import RequestValidationError
from fastapi.responses import JSONResponse, Response

from gridfleet.journal import open_journal
from gridfleet.run_archive import RunArchive


def create_app(archive_root):
    archive=RunArchive(Path(archive_root))
    from gridfleet.scenario_store import ScenarioStore
    scenarios=ScenarioStore(Path(archive_root))
    live_lock=threading.Lock();live={"worker":None,"workers":{},"resets":{},"resetting":False}
    app=FastAPI(title='GridFleet',version='0.1.0')
    from gridfleet.input_api import LimitWorkbookRequest
    app.add_middleware(LimitWorkbookRequest)

    def error(code,message,status):
        return JSONResponse(status_code=status,content={'code':code,'message':message,'details':None,'requestId':uuid4().hex})

    @app.exception_handler(ValueError)
    async def value_error(request:Request,exc:ValueError):
        return error('INVALID_ARCHIVE_REQUEST',str(exc),400)

    from gridfleet.workload import WorkloadError
    @app.exception_handler(WorkloadError)
    async def workload_error(request:Request,exc:WorkloadError):
        return JSONResponse(status_code=400,content={'code':'INVALID_WORKLOAD','message':str(exc),
            'details':[asdict(issue) for issue in exc.issues],'requestId':uuid4().hex})

    @app.exception_handler(RequestValidationError)
    async def validation_error(request:Request,exc:RequestValidationError):
        return error('INVALID_REQUEST','Invalid request parameters',422)

    @app.get('/api/maps/default')
    def map_default():
        from gridfleet.map import default_map
        return default_map().to_dict()

    @app.post('/api/maps/validate')
    def map_validate(data:dict=Body(...)):
        from gridfleet.map import WarehouseMap
        warehouse=WarehouseMap.from_dict(data)
        return {'schemaVersion':1,'valid':True,'rows':warehouse.rows,'cols':warehouse.cols,
                'storageCells':sum(row.count('S') for row in warehouse.grid),'facilities':len(warehouse.facilities)}

    @app.get('/api/workloads/template')
    def workload_template():
        from gridfleet.input_api import workbook_bytes
        return Response(workbook_bytes(),media_type='application/vnd.openxmlformats-officedocument.spreadsheetml.sheet',
                        headers={'Content-Disposition':'attachment; filename="gridfleet-template.xlsx"'})

    @app.post('/api/workloads/import')
    async def workload_import(map_json:str=Form(...),workbook:UploadFile=File(...)):
        import json
        from gridfleet.input_api import MAX_WORKBOOK_BYTES,parse_workbook
        from gridfleet.map import WarehouseMap
        if len(map_json.encode('utf-8'))>2*1024*1024:raise ValueError('map exceeds upload size limit')
        warehouse=WarehouseMap.from_json(map_json)
        try:data=await workbook.read(MAX_WORKBOOK_BYTES+1)
        finally:await workbook.close()
        work=parse_workbook(data,warehouse)
        return {'schemaVersion':1,'workload':asdict(work),
                'counts':{'initial':len(work.initial),'inbound':len(work.inbound),'outbound':len(work.outbound)}}

    @app.post('/api/workloads/generate')
    def workload_generate(data:dict=Body(...)):
        import base64
        from gridfleet.input_api import workbook_bytes
        from gridfleet.map import WarehouseMap
        from gridfleet.workload import generate_workload
        try:
            warehouse=WarehouseMap.from_dict(data['map']);options=dict(data['options'])
            if 'initial_count' not in options and 'initial_storage_rate' not in options:options['initial_count']=0
            if type(options.get('inbound_count')) is not int or not 0<=options['inbound_count']<=100000:
                raise ValueError('inbound_count must be an integer between 0 and 100000')
            if 'initial_count' in options and (type(options['initial_count']) is not int or not 0<=options['initial_count']<=100000):
                raise ValueError('initial_count must be an integer between 0 and 100000')
            work=generate_workload(warehouse,**options)
        except (KeyError,TypeError,AttributeError) as exc:raise ValueError('invalid workload generator input') from exc
        return {'schemaVersion':1,'workload':asdict(work),
                'workbookBase64':base64.b64encode(workbook_bytes(work)).decode('ascii')}

    def worker_for(run_id):
        with live_lock:return live['workers'].get(run_id)

    def request_reset(worker,run_id,command_id):
        from gridfleet.live_worker import LiveWorker
        if not isinstance(command_id,str) or not command_id or len(command_id)>128:raise ValueError('valid commandId required')
        key=(run_id,command_id)
        with live_lock:
            if key in live['resets']:return live['resets'][key]
            if live['worker'] is not worker or live['resetting']:raise ValueError('another run or reset is active')
            with worker.lock:
                if command_id in worker.responses:raise ValueError('commandId already used for another command')
            future=Future();live['resets'][key]=future;live['resetting']=True
        def execute():
            try:
                if worker.thread.is_alive():
                    status=worker.snapshot()['engineStatus']
                    if status not in ('COMPLETED','STALLED','STOPPED','FAILED'):
                        internal='__reset__'+uuid4().hex
                        try:worker.command(internal,'_reset_stop').result()
                        except ValueError:
                            if not worker.closed or worker.snapshot()['engineStatus'] not in ('COMPLETED','STALLED','STOPPED'):
                                raise
                    worker.thread.join()
                if worker.failure:raise ValueError(worker.failure)
                archive.load(run_id)
                next_worker=LiveWorker(worker.scenario,archive_root)
                with live_lock:live['worker']=next_worker
                new_id=next_worker.ready.result()
                with live_lock:
                    live['workers'][new_id]=next_worker;live['resetting']=False
                future.set_result({'actualState':'CREATED','newRunId':new_id,
                                   'scenarioHash':worker.scenario.content_hash,'seq':-1,'simTime':0.0})
            except Exception as exc:
                with live_lock:live['resetting']=False
                future.set_exception(exc if isinstance(exc,ValueError) else ValueError(f'reset failed: {type(exc).__name__}: {exc}'))
        threading.Thread(target=execute,daemon=True,name='gridfleet-reset').start()
        return future

    @app.get('/api/scenarios')
    def list_scenarios():
        return {'schemaVersion':1,'scenarios':scenarios.list()}

    @app.post('/api/scenarios')
    def save_scenario(data:dict=Body(...)):
        from gridfleet.scenario_input import parse_scenario,scenario_data
        try:name=data['name'];scenario=parse_scenario(data['scenario'])
        except (KeyError,TypeError) as exc:raise ValueError('invalid scenario input') from exc
        return {'schemaVersion':1,**scenarios.save(name,scenario_data(scenario))}

    @app.get('/api/scenarios/{scenario_id}')
    def get_scenario(scenario_id:str):
        from gridfleet.scenario_input import parse_scenario
        result=scenarios.load(scenario_id);scenario=parse_scenario(result['scenario'])
        if scenario.content_hash!=result['scenario']['scenarioHash']:raise ValueError('scenario hash mismatch')
        return {'schemaVersion':1,**result}

    @app.post('/api/runs')
    def create_run(data:dict=Body(...)):
        from gridfleet.live_worker import LiveWorker
        from gridfleet.scenario_input import parse_scenario
        scenario=parse_scenario(data)
        with live_lock:
            current=live['worker']
            if live['resetting'] or (current is not None and current.thread.is_alive()):raise ValueError('another run is active')
            worker=LiveWorker(scenario,archive_root);live['worker']=worker
        run_id=worker.ready.result()
        with live_lock:live['workers'][run_id]=worker
        return {'schemaVersion':1,'runId':run_id,'scenarioHash':scenario.content_hash,'actualState':'CREATED'}

    @app.get('/api/live')
    def active_run():
        with live_lock:worker=live['worker']
        if worker is None:return {'schemaVersion':1,'run':None}
        if not worker.ready.done():return {'schemaVersion':1,'run':{'engineStatus':'INITIALIZING'}}
        return {'schemaVersion':1,'run':worker.snapshot()}

    @app.post('/api/runs/{run_id}/commands')
    def command(run_id:str,data:dict=Body(...)):
        worker=worker_for(run_id)
        if worker is None:raise ValueError('active run not found')
        action=data.get('command');command_id=data.get('commandId')
        if not isinstance(command_id,str) or not command_id or len(command_id)>128:raise ValueError('valid commandId required')
        if action not in ('start','pause','resume','stop','step','setSpeed','headless','reset'):raise ValueError('unknown command')
        if action=='reset':
            if data.get('speed') is not None:raise ValueError('speed is only valid for setSpeed')
            future=request_reset(worker,run_id,command_id)
        else:
            with live_lock:
                if (run_id,command_id) in live['resets']:raise ValueError('commandId already used for reset')
                if live['resetting'] and live['worker'] is worker:raise ValueError('reset is in progress')
                future=worker.command(command_id,action,speed=data.get('speed'))
        try:result=future.result(timeout=.1)
        except FutureTimeout:return {'schemaVersion':1,'commandId':data['commandId'],'state':'PENDING'}
        return {'schemaVersion':1,'commandId':data['commandId'],'state':'ACKNOWLEDGED',**result}

    @app.get('/api/runs/{run_id}/commands/{command_id}')
    def command_status(run_id:str,command_id:str):
        worker=worker_for(run_id)
        if worker is None:raise ValueError('active run not found')
        with live_lock:future=live['resets'].get((run_id,command_id))
        if future is None:
            with worker.lock:entry=worker.responses.get(command_id)
            if entry is None:raise ValueError('command not found')
            future=entry[1]
        if not future.done():return {'schemaVersion':1,'commandId':command_id,'state':'PENDING'}
        return {'schemaVersion':1,'commandId':command_id,'state':'ACKNOWLEDGED',**future.result()}

    @app.get('/api/runs/{run_id}/snapshot')
    def live_snapshot(run_id:str):
        worker=worker_for(run_id)
        if worker is None:raise ValueError('active run not found')
        return worker.snapshot()

    @app.get('/api/runs')
    def runs():
        records=archive.list() if archive.database.is_file() else []
        with live_lock:worker=live['worker']
        current=worker.snapshot() if worker is not None and worker.ready.done() and worker.thread.is_alive() else None
        return {'schemaVersion':1,'runs':records,'activeRun':current}

    @app.get('/api/runs/{run_id}')
    def run(run_id:str):
        worker=worker_for(run_id)
        if worker is not None and worker.thread.is_alive():
            snapshot=worker.snapshot()
            return {'schemaVersion':1,'runId':run_id,'scenarioHash':worker.scenario.content_hash,
                    'status':snapshot['engineStatus'],'duration':snapshot['time'],
                    'config':asdict(worker.scenario.config),'algorithms':asdict(worker.scenario.algorithms)}
        report,envelope=archive.load(run_id)
        payload=envelope['payload']
        return {'schemaVersion':1,'runId':run_id,'scenarioHash':payload['scenarioHash'],
                'status':payload['status'],'duration':payload['duration'],
                'engineVersion':report['engineVersion'],'config':payload['config'],'algorithms':payload['algorithms']}

    @app.get('/api/runs/{run_id}/scenario')
    def run_scenario(run_id:str):
        worker=worker_for(run_id)
        if worker is not None and worker.thread.is_alive():
            scenario=worker.scenario
            return {'schemaVersion':1,'scenarioHash':scenario.content_hash,'map':scenario.warehouse_map.to_dict(),
                    'config':asdict(scenario.config),'algorithms':asdict(scenario.algorithms),'workload':asdict(scenario.workload)}
        _,envelope=archive.load(run_id);payload=envelope['payload']
        return {'schemaVersion':1,'scenarioHash':payload['scenarioHash'],'map':payload['map'],
                'config':payload['config'],'algorithms':payload['algorithms'],'workload':payload['workload']}

    @app.get('/api/runs/{run_id}/report')
    def report(run_id:str):
        return archive.load(run_id)[0]

    @app.get('/api/runs/{run_id}/exports')
    def exports(run_id:str,format:str=Query(pattern='^(json|csv|xlsx|png)$'),lang:str=Query(default='zh',pattern='^(zh|en)$')):
        from gridfleet.exports import export_run
        report,envelope=archive.load(run_id)
        content,mime,extension=export_run(report,envelope,format,language=lang)
        return Response(content,media_type=mime,headers={'Content-Disposition':f'attachment; filename="gridfleet-{run_id}.{extension}"'})

    @app.get('/api/runs/{run_id}/replay')
    def replay(run_id:str,time:float=Query(ge=0)):
        _,envelope=archive.load(run_id)
        return open_journal(envelope).seek(time)

    @app.get('/api/runs/{run_id}/heatmap')
    def heatmap(run_id:str):
        from gridfleet.heatmap import robot_center_heatmap
        _,envelope=archive.load(run_id)
        return robot_center_heatmap(open_journal(envelope))

    @app.get('/api/runs/{run_id}/events')
    def events(run_id:str,after:int=Query(default=-1,ge=-1),limit:int=Query(default=100,ge=1,le=1000),
               search:str=Query(default='',max_length=128)):
        import json
        from itertools import islice
        _,envelope=archive.load(run_id)
        records=envelope['payload']['events'];needle=search.strip().casefold()
        candidates=islice(records,min(after+1,len(records)),None)
        if needle:
            candidates=(event for event in candidates if needle in json.dumps(event,ensure_ascii=False,sort_keys=True).casefold())
        matches=list(islice(candidates,limit+1));selected=matches[:limit]
        return {'schemaVersion':1,'runId':run_id,'events':selected,
                'nextAfter':selected[-1]['index'] if selected else after,'hasMore':len(matches)>limit}

    @app.websocket('/ws/runs/{run_id}')
    async def replay_socket(socket:WebSocket,run_id:str,mode:str='replay'):
        await socket.accept()
        try:
            worker=worker_for(run_id)
            if worker is not None and worker.thread.is_alive():
                previous=None;activity_sent=False;activity_id=None;last_activity=0.0
                while True:
                    state=worker.snapshot()
                    marker=(state['lastSeq'],state['engineStatus'],state['time'],state['playback']['mode'],state['playback']['speed'])
                    if marker!=previous:
                        await socket.send_json({'schemaVersion':1,'runId':run_id,'seq':state['lastSeq'],
                            'simTime':state['time'],'type':'SNAPSHOT','payload':state})
                        previous=marker
                    activity=worker.batch_activity();now=asyncio.get_running_loop().time()
                    if activity_sent and (activity is None or activity[0]!=activity_id):
                        await socket.send_json({'schemaVersion':1,'runId':run_id,'seq':state['lastSeq'],
                            'simTime':state['time'],'type':'ACTIVITY',
                            'payload':{'computing':False,'elapsedSeconds':None}})
                        activity_sent=False;activity_id=None
                    if activity is not None and activity[1]>=1 and (not activity_sent or now-last_activity>=1):
                        await socket.send_json({'schemaVersion':1,'runId':run_id,'seq':state['lastSeq'],
                            'simTime':state['time'],'type':'ACTIVITY',
                            'payload':{'computing':True,'elapsedSeconds':activity[1]}})
                        activity_sent=True;activity_id=activity[0];last_activity=now
                    if not worker.thread.is_alive():
                        await socket.close(code=1000);return
                    try:
                        incoming=await asyncio.wait_for(socket.receive(),timeout=.1)
                        if incoming['type']=='websocket.disconnect':return
                    except asyncio.TimeoutError:pass
            if mode=='live':
                if worker is not None:
                    state=worker.snapshot();sequence=state['lastSeq']
                else:
                    _,finished=archive.load(run_id);reader=open_journal(finished)
                    state=reader.seek(reader.duration);sequence=len(finished['payload']['events'])-1
                await socket.send_json({'schemaVersion':1,'runId':run_id,'seq':sequence,
                    'simTime':state['time'],'type':'SNAPSHOT','payload':state})
                await socket.close(code=1000);return
            _,envelope=archive.load(run_id);replay=open_journal(envelope)
            async def send_snapshot(at):
                state=replay.seek(at)
                snapshot=replay.snapshots[bisect_right(replay.times,at)-1]
                await socket.send_json({'schemaVersion':1,'runId':run_id,'seq':snapshot['eventCount']-1,
                    'simTime':state['time'],'type':'SNAPSHOT','payload':state})
            await send_snapshot(0)
            while True:
                try:
                    request=await socket.receive_json()
                    if not isinstance(request,dict) or request.get('type')!='SEEK':
                        raise ValueError('expected SEEK with logical time')
                    await send_snapshot(request.get('time'))
                except ValueError as exc:
                    await socket.send_json({'schemaVersion':1,'runId':run_id,'type':'ERROR',
                        'payload':{'code':'INVALID_REPLAY_REQUEST','message':str(exc)}})
        except WebSocketDisconnect:
            return
        except ValueError as exc:
            await socket.send_json({'schemaVersion':1,'runId':run_id,'type':'ERROR',
                'payload':{'code':'INVALID_ARCHIVE_REQUEST','message':str(exc)}})
            await socket.close(code=1008)

    frontend=Path(__file__).resolve().parents[2]/'frontend'/'dist'
    if frontend.is_dir():
        from fastapi.staticfiles import StaticFiles
        app.mount('/',StaticFiles(directory=frontend,html=True),name='workbench')
    return app
