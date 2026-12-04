"""Bounded, validated workbook handling for the local application API."""
from io import BytesIO
from zipfile import BadZipFile, ZipFile

from gridfleet.workload import load_workload,save_template

MAX_WORKBOOK_BYTES=10*1024*1024
MAX_WORKBOOK_UNPACKED_BYTES=64*1024*1024
MAX_WORKBOOK_ENTRIES=2048


def parse_workbook(data,warehouse):
    if not isinstance(data,bytes) or len(data)>MAX_WORKBOOK_BYTES:
        raise ValueError('workbook exceeds upload size limit')
    try:
        with ZipFile(BytesIO(data)) as bundle:
            entries=bundle.infolist()
            if (len(entries)>MAX_WORKBOOK_ENTRIES or sum(entry.file_size for entry in entries)>MAX_WORKBOOK_UNPACKED_BYTES
                    or any(entry.flag_bits&1 for entry in entries)):
                raise ValueError('workbook exceeds unpacked limits or is encrypted')
    except BadZipFile as exc:raise ValueError('invalid XLSX container') from exc
    return load_workload(BytesIO(data),warehouse)


def workbook_bytes(workload=None):
    output=BytesIO();save_template(output,workload);return output.getvalue()


class LimitWorkbookRequest:
    """Bound the complete multipart stream before Starlette parses or spools it."""
    def __init__(self,app):self.app=app
    async def __call__(self,scope,receive,send):
        if scope['type']!='http' or scope.get('method')!='POST' or scope.get('path')!='/api/workloads/import':
            return await self.app(scope,receive,send)
        from starlette.responses import JSONResponse
        from uuid import uuid4
        limit=MAX_WORKBOOK_BYTES+2*1024*1024+65536;parts=[];size=0
        while True:
            message=await receive()
            if message['type']=='http.disconnect':return
            if message['type']!='http.request':continue
            part=message.get('body',b'');size+=len(part)
            if size>limit:
                response=JSONResponse(status_code=413,content={'code':'UPLOAD_TOO_LARGE',
                    'message':'multipart request exceeds size limit','details':None,'requestId':uuid4().hex})
                return await response(scope,receive,send)
            parts.append(part)
            if not message.get('more_body',False):break
        body=b''.join(parts);del parts
        delivered=False
        async def replay():
            nonlocal delivered
            if not delivered:
                delivered=True
                return {'type':'http.request','body':body,'more_body':False}
            return await receive()
        return await self.app(scope,replay,send)
