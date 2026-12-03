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


def export_run(report,envelope,format):
    if format=='json':
        tables(report,envelope)
        data={'schemaVersion':1,'runId':envelope['payload']['runId'],'report':report,'journal':envelope}
        return (json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+'\n').encode(), 'application/json','json'
    records=tables(report,envelope)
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
