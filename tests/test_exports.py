"""Export real run records and verify all values against the archived source."""
import csv
from io import BytesIO,TextIOWrapper
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import zipfile

from fastapi.testclient import TestClient
from openpyxl import load_workbook
from gridfleet.api import create_app
from gridfleet.config import ScenarioConfig
from gridfleet.exports import _scalar,export_run
from gridfleet.headless import run_headless
from gridfleet.run_archive import RunArchive
from gridfleet.scenario import Scenario
from gridfleet.workload import Outbound,Workload
from test_fleet_mixed import MAP

class ExportTests(unittest.TestCase):
    def test_formula_like_text_is_not_interpreted_by_spreadsheets(self):
        for text in ('=1+1','+SUM(1,1)','-1+2','@SUM(1)','  =1+1','\t=1+1','\n=1+1'):
            self.assertTrue(_scalar(text).startswith("'"))
        self.assertEqual(_scalar(-3),-3)

    def test_empty_real_run_produces_zero_count_chart(self):
        from PIL import Image
        scenario=Scenario.create(MAP,Workload((),(),()),ScenarioConfig(robot_count=1))
        report=run_headless(scenario,record_journal=True);journal=report.pop('journal')
        data,_,_=export_run(report,journal,'png')
        image=Image.open(BytesIO(data));self.assertEqual(set(json.loads(image.info['counts']).values()),{0})

    def test_export_matches_real_report_and_event_log(self):
        scenario=Scenario.create(MAP,Workload((),(Outbound('+cargo',0,'out1'),),('+cargo',)),ScenarioConfig(robot_count=1,seed=1))
        report=run_headless(scenario,record_journal=True);journal=report.pop('journal')
        with tempfile.TemporaryDirectory() as directory:
            archive=RunArchive(Path(directory)/'archive');run_id=archive.store(report,journal)
            report,journal=archive.load(run_id)
            data,mime,extension=export_run(report,journal,'json');document=json.loads(data)
            self.assertEqual(document['report'],report);self.assertEqual(document['journal'],journal)
            data,mime,extension=export_run(report,journal,'csv')
            with zipfile.ZipFile(BytesIO(data)) as bundle:
                self.assertEqual(set(bundle.namelist()),{'metadata.csv','summary.csv','cargo.csv','robots.csv','events.csv'})
                events=list(csv.DictReader(TextIOWrapper(bundle.open('events.csv'),encoding='utf-8-sig',newline='')))
                self.assertEqual(len(events),len(journal['payload']['events']))
                self.assertEqual([int(row['index']) for row in events],list(range(len(events))))
                cargo=list(csv.DictReader(TextIOWrapper(bundle.open('cargo.csv'),encoding='utf-8-sig',newline='')))
                self.assertEqual(cargo[0]['cargo_id'],"'+cargo")
                self.assertEqual(cargo[0]['state'],'DEPARTED')
            data,mime,extension=export_run(report,journal,'xlsx');book=load_workbook(BytesIO(data),data_only=False)
            self.assertEqual(set(book.sheetnames),{'metadata','summary','cargo','robots','events'})
            self.assertEqual(book['events'].max_row-1,len(journal['payload']['events']))
            headers=[cell.value for cell in book['cargo'][1]];idx=headers.index('cargo_id')+1
            self.assertEqual(book['cargo'].cell(2,idx).value,"'+cargo")
            self.assertNotEqual(book['cargo'].cell(2,idx).data_type,'f')
            from PIL import Image
            data,mime,extension=export_run(report,journal,'png');image=Image.open(BytesIO(data))
            self.assertEqual(image.format,'PNG');self.assertEqual(image.size,(1080,620))
            self.assertEqual(image.info['runId'],run_id);self.assertEqual(image.info['scenarioHash'],report['scenarioHash'])
            self.assertEqual(image.info['language'],'zh')
            english,_,_=export_run(report,journal,'png',language='en')
            self.assertEqual(Image.open(BytesIO(english)).info['language'],'en')
            counts=json.loads(image.info['counts'])
            self.assertEqual(counts['Planned'],report['status']['cargo']['planned_outbound'])
            self.assertEqual(counts['Completed'],report['status']['cargo']['completed_outbound'])
            self.assertEqual(counts['Failed'],report['status']['cargo']['failed_outbound'])
            self.assertEqual(counts['Unfinished'],report['status']['cargo']['unfinished_outbound'])
            output=Path(directory)/'result.xlsx'
            execution=subprocess.run([sys.executable,'-m','gridfleet','archive-export',str(archive.root),run_id,str(output),'--format','xlsx'],capture_output=True,text=True,timeout=15)
            self.assertEqual(execution.returncode,0,execution.stderr);self.assertTrue(output.is_file())
            png=Path(directory)/'result.png'
            result=subprocess.run([sys.executable,'-m','gridfleet','archive-export',str(archive.root),run_id,str(png),'--format','png','--language','en'],capture_output=True,text=True,timeout=15)
            self.assertEqual(result.returncode,0,result.stderr)
            with Image.open(png) as exported:self.assertEqual(exported.info['language'],'en')
            with TestClient(create_app(archive.root)) as client:
                response=client.get(f'/api/runs/{run_id}/exports',params={'format':'json'})
                self.assertEqual(response.status_code,200);self.assertEqual(response.json(),document)
                image_response=client.get(f'/api/runs/{run_id}/exports',params={'format':'png'})
                self.assertEqual(image_response.status_code,200);self.assertEqual(Image.open(BytesIO(image_response.content)).info['runId'],run_id)
                self.assertEqual(client.get(f'/api/runs/{run_id}/exports',params={'format':'invalid'}).status_code,422)
            protected=archive.root/'runs.sqlite3';original=protected.read_bytes()
            result=subprocess.run([sys.executable,'-m','gridfleet','archive-export',str(archive.root),run_id,str(protected),'--format','json'],capture_output=True,text=True,timeout=15)
            self.assertEqual(result.returncode,1);self.assertEqual(protected.read_bytes(),original)
