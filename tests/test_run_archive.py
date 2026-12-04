"""Archive real runs, validate integrity, and recover in a new process."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from gridfleet.config import ScenarioConfig
from gridfleet.headless import run_headless
from gridfleet.run_archive import RunArchive
from gridfleet.scenario import Scenario
from gridfleet.workload import Inbound,Outbound,Workload,save_template
from test_fleet_mixed import MAP


class ArchiveTests(unittest.TestCase):
    def test_real_run_round_trip_duplicate_and_corruption(self):
        scenario=Scenario.create(MAP,Workload((Inbound('new',0,'in1'),),
            (Outbound('initial',0,'out1'),Outbound('new',200,'out2')),('initial',)),
            ScenarioConfig(robot_count=2,seed=1))
        report=run_headless(scenario,record_journal=True);journal=report.pop('journal')
        with tempfile.TemporaryDirectory() as directory:
            archive=RunArchive(directory);run_id=archive.store(report,journal)
            self.assertEqual(archive.list()[0]['run_id'],run_id)
            stored,envelope=archive.load(run_id)
            self.assertEqual(stored,json.loads(json.dumps(report)))
            self.assertEqual(envelope,json.loads(json.dumps(journal)))
            path=Path(directory)/'runs'/f'{run_id}.report.json';original=path.read_bytes()
            with self.assertRaises(ValueError):archive.store(report,journal)
            self.assertEqual(path.read_bytes(),original)
            with self.assertRaises(ValueError):archive.load('../invalid')
            path.write_bytes(original+b' ')
            with self.assertRaisesRegex(ValueError,'checksum'):archive.load(run_id)

    def test_cli_archive_survives_process_exit_and_replays_stall(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);mapfile=root/'map.json';book=root/'work.xlsx';report=root/'report.json';archive=root/'archive'
            mapfile.write_text(MAP.to_json())
            work=Workload((Inbound('a',0,'in1'),Inbound('b',0,'in2')),
                (Outbound('i',0,'out1'),Outbound('j',0,'out2'),Outbound('k',0,'out1'),Outbound('l',0,'out2'),
                 Outbound('a',90,'out1'),Outbound('b',90,'out2')),('i','j','k','l'))
            save_template(book,work)
            def command(*args):
                return subprocess.run([sys.executable,'-m','gridfleet',*map(str,args)],capture_output=True,text=True,timeout=90)
            execution=command('simulate',mapfile,book,report,'--robots',8,'--seed',6,'--recovery-fallback-attempts',0,'--archive',archive)
            self.assertEqual(execution.returncode,2,execution.stderr)
            live=json.loads(report.read_text());self.assertEqual(live['status']['status'],'STALLED')
            run_id=live['archive']['runId']
            listed=command('archive-list',archive);self.assertEqual(listed.returncode,0,listed.stderr)
            self.assertEqual(json.loads(listed.stdout)[0]['run_id'],run_id)
            saved=command('archive-report',archive,run_id);self.assertEqual(saved.returncode,0,saved.stderr)
            self.assertEqual(json.loads(saved.stdout)['status'],live['status'])
            replay=command('archive-replay',archive,run_id,'--time',live['status']['logical_seconds'])
            self.assertEqual(replay.returncode,0,replay.stderr)
            self.assertEqual(json.loads(replay.stdout)['engineStatus'],'STALLED')

    def test_report_destination_inside_archive_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);mapfile=root/'map.json';book=root/'work.xlsx';archive=root/'archive'
            archive.mkdir();mapfile.write_text(MAP.to_json());save_template(book,Workload((),(),()))
            database=archive/'runs.sqlite3';database.write_bytes(b'untouched')
            result=subprocess.run([sys.executable,'-m','gridfleet','simulate',str(mapfile),str(book),str(database),
                '--robots','1','--archive',str(archive)],capture_output=True,text=True,timeout=15)
            self.assertEqual(result.returncode,1);self.assertEqual(database.read_bytes(),b'untouched')

    def test_failed_index_insert_removes_only_new_files(self):
        import sqlite3
        scenario=Scenario.create(MAP,Workload((),(),()),ScenarioConfig(robot_count=1))
        report=run_headless(scenario,record_journal=True);journal=report.pop('journal')
        with tempfile.TemporaryDirectory() as directory:
            archive=RunArchive(directory)
            with archive._connect(create=True) as db:
                db.execute("CREATE TRIGGER reject_insert BEFORE INSERT ON runs BEGIN SELECT RAISE(ABORT, 'test'); END")
            with self.assertRaisesRegex(ValueError,'could not store'):archive.store(report,journal)
            self.assertEqual(list(archive.files.iterdir()),[])
            self.assertEqual(archive.list(),[])

    def test_missing_archive_read_does_not_create_it(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'missing'
            with self.assertRaises(ValueError):RunArchive(path).list()
            self.assertFalse(path.exists())
