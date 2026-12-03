"""Export verified archived run data without manufacturing metrics or events."""
from csv import writer
from io import BytesIO, StringIO
import json
import zipfile

from openpyxl import Workbook
from gridfleet.journal import open_journal


def _scalar(value):
    if isinstance(value,(dict,list,tuple)):
        value=json.dumps(value,ensure_ascii=False,sort_keys=True,separators=(',',':'),allow_nan=False)
    if isinstance(value,str) and (value.startswith(('\t','\r','\n')) or value.lstrip(' \t\r\n').startswith(('=','+','-','@'))):
        return "'"+value
    return value


def tables(report,envelope):
    replay=open_journal(envelope);payload=envelope['payload'];run_id=payload['runId']
    if report['scenarioHash']!=payload['scenarioHash'] or report['status']['status']!=payload['status']:
        raise ValueError('report and journal disagree')
    state=replay.seek(replay.duration)
    metadata=[('runId',run_id),('scenarioHash',payload['scenarioHash']),('engineVersion',report['engineVersion']),
              ('status',payload['status']),('logicalSeconds',payload['duration']),('wallSeconds',report['wallSeconds'])]
    summary=[('runId',run_id),('scenarioHash',payload['scenarioHash'])]
    for key,value in report['status']['cargo'].items():summary.append((key,value))
    def rows(records):
        columns=sorted(set().union(*(record.keys() for record in records))) if records else []
        return [('runId',*columns),*((run_id,*(_scalar(record.get(column)) for column in columns)) for record in records)]
    cargo=[dict(value) for _,value in sorted(state['cargo'].items())]
    return {'metadata':[('field','value'),*((k,_scalar(v)) for k,v in metadata)],
            'summary':[('field','value'),*((k,_scalar(v)) for k,v in summary)],
            'cargo':rows(cargo),'robots':rows(report['robots']),'events':rows(payload['events'])}


def export_run(report,envelope,format,*,language="zh"):
    if format=='json':
        tables(report,envelope)
        data={'schemaVersion':1,'runId':envelope['payload']['runId'],'report':report,'journal':envelope}
        return (json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+'\n').encode(), 'application/json','json'
    records=tables(report,envelope)
    if format=='png':return _outbound_chart(report,envelope,language)
    if format=='csv':
        output=BytesIO()
        with zipfile.ZipFile(output,'w',compression=zipfile.ZIP_DEFLATED) as bundle:
            for name,rows in records.items():
                text=StringIO(newline='');csv=writer(text);csv.writerows(rows)
                bundle.writestr(name+'.csv',text.getvalue().encode('utf-8-sig'))
        return output.getvalue(),'application/zip','zip'
    if format=='xlsx':
        workbook=Workbook();workbook.remove(workbook.active)
        for name,rows in records.items():
            sheet=workbook.create_sheet(name)
            for row in rows:sheet.append(list(row))
            sheet.freeze_panes='A2'
        output=BytesIO();workbook.save(output)
        return output.getvalue(),'application/vnd.openxmlformats-officedocument.spreadsheetml.sheet','xlsx'
    raise ValueError('unknown export format')
def _outbound_chart(report,envelope,language):
    from PIL import Image,ImageDraw,ImageFont,PngImagePlugin
    run_id=envelope['payload']['runId'];cargo=report['status']['cargo']
    fields=(('Planned',cargo['planned_outbound']),('Completed',cargo['completed_outbound']),
            ('Failed',cargo['failed_outbound']),('Unfinished',cargo['unfinished_outbound']))
    if any(type(value) is not int or value<0 for _,value in fields):raise ValueError('invalid report counts')
    if language not in ('zh','en'):raise ValueError('unknown chart language')
    if language=='zh':
        candidates=('/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc','/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf',
                    '/System/Library/Fonts/PingFang.ttc','C:/Windows/Fonts/msyh.ttc')
    else:candidates=('DejaVuSans.ttf',)
    for candidate in candidates:
        try:
            title=ImageFont.truetype(candidate,28);font=ImageFont.truetype(candidate,19);small=ImageFont.truetype(candidate,15)
            break
        except OSError:continue
    else:
        if language=='zh':raise ValueError('Chinese font is required to export this chart')
        title=font=small=ImageFont.load_default()
    image=Image.new('RGB',(1080,620),'#101b2b');draw=ImageDraw.Draw(image)
    heading='出库订单' if language=='zh' else 'Outbound orders'
    status={'COMPLETED':'已完成','STALLED':'安全停滞','STOPPED':'已停止','FAILED':'失败'}.get(report['status']['status'],report['status']['status']) if language=='zh' else report['status']['status']
    draw.text((48,34),heading,font=title,fill='#f2f8ff')
    draw.text((48,80),f"{'运行' if language=='zh' else 'Run'} {run_id}  |  {status}  |  {report['status']['logical_seconds']:.2f} s",font=small,fill='#b3c8dd')
    highest=max((value for _,value in fields),default=0);scale=max(1,highest)
    colors=('#6aa8ff','#35d3aa','#ff8282','#ffc16d')
    for index,((label,value),color) in enumerate(zip(fields,colors)):
        y=155+index*94;width=round(700*value/scale)
        display={'Planned':'计划','Completed':'已完成','Failed':'失败','Unfinished':'未完成'}[label] if language=='zh' else label
        draw.text((48,y+13),display,font=font,fill='#e6f0fa')
        draw.rounded_rectangle((205,y,905,y+48),radius=7,fill='#22344a')
        if width>0:draw.rounded_rectangle((205,y,205+width,y+48),radius=min(7,width//2),fill=color)
        draw.text((925,y+12),str(value),font=font,fill='#f2f8ff')
    caption='数据来自归档运行报告；时间为仿真逻辑时间。' if language=='zh' else 'Counts from the archived run report; seconds are simulation time.'
    draw.text((48,555),caption,font=small,fill='#b3c8dd')
    info=PngImagePlugin.PngInfo()
    info.add_text('runId',run_id);info.add_text('scenarioHash',report['scenarioHash'])
    info.add_text('status',report['status']['status']);info.add_text('language',language);info.add_text('counts',json.dumps(dict(fields),sort_keys=True))
    output=BytesIO();image.save(output,format='PNG',pnginfo=info)
    return output.getvalue(),'image/png','png'
