"""Local application API for verified archived simulations.

The archive endpoints are read-only; live run management is not yet provided.
"""
from bisect import bisect_right
from pathlib import Path
from uuid import uuid4

from fastapi import FastAPI, Query, Request, WebSocket, WebSocketDisconnect
from fastapi.exceptions import RequestValidationError
from fastapi.responses import JSONResponse

from gridfleet.journal import open_journal
from gridfleet.run_archive import RunArchive


def create_app(archive_root):
    archive=RunArchive(Path(archive_root))
    app=FastAPI(title='GridFleet',version='0.1.0')

    def error(code,message,status):
        return JSONResponse(status_code=status,content={'code':code,'message':message,'details':None,'requestId':uuid4().hex})

    @app.exception_handler(ValueError)
    async def value_error(request:Request,exc:ValueError):
        return error('INVALID_ARCHIVE_REQUEST',str(exc),400)

    @app.exception_handler(RequestValidationError)
    async def validation_error(request:Request,exc:RequestValidationError):
        return error('INVALID_REQUEST','Invalid request parameters',422)

    @app.get('/api/runs')
    def runs():
        return {'schemaVersion':1,'runs':archive.list()}

    @app.get('/api/runs/{run_id}')
    def run(run_id:str):
        report,envelope=archive.load(run_id)
        payload=envelope['payload']
        return {'schemaVersion':1,'runId':run_id,'scenarioHash':payload['scenarioHash'],
                'status':payload['status'],'duration':payload['duration'],
                'engineVersion':report['engineVersion'],'config':payload['config'],'algorithms':payload['algorithms']}

    @app.get('/api/runs/{run_id}/report')
    def report(run_id:str):
        return archive.load(run_id)[0]

    @app.get('/api/runs/{run_id}/replay')
    def replay(run_id:str,time:float=Query(ge=0)):
        _,envelope=archive.load(run_id)
        return open_journal(envelope).seek(time)

    @app.get('/api/runs/{run_id}/events')
    def events(run_id:str,after:int=Query(default=-1,ge=-1),limit:int=Query(default=100,ge=1,le=1000)):
        _,envelope=archive.load(run_id)
        records=envelope['payload']['events'];selected=records[after+1:after+1+limit]
        return {'schemaVersion':1,'runId':run_id,'events':selected,
                'nextAfter':selected[-1]['index'] if selected else after,'hasMore':after+1+len(selected)<len(records)}

    @app.websocket('/ws/runs/{run_id}')
    async def replay_socket(socket:WebSocket,run_id:str):
        await socket.accept()
        try:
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

    return app
