import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

class InputCliTests(unittest.TestCase):
    def test_real_files_roundtrip_and_invalid_input(self):
        with tempfile.TemporaryDirectory() as temp:
            m=Path(temp)/'map.json';w=Path(temp)/'workload.xlsx';empty=Path(temp)/'template.xlsx'
            def run(*args):return subprocess.run([sys.executable,'-m','gridfleet',*map(str,args)],capture_output=True,text=True)
            self.assertEqual(run('map-default',m).returncode,0)
            self.assertEqual(run('map-validate',m).returncode,0)
            self.assertEqual(run('workload-template',empty).returncode,0)
            self.assertEqual(run('workload-validate',m,empty).returncode,0)
            self.assertEqual(run('workload-generate',m,w,'--seed','42','--initial-count','2','--inbound-count','3').returncode,0)
            result=run('workload-validate',m,w)
            self.assertEqual(result.returncode,0);self.assertIn('2 initial, 3 inbound, 5 outbound',result.stdout)
            m.write_text('{}')
            result=run('map-validate',m)
            self.assertEqual(result.returncode,1);self.assertNotIn('Traceback',result.stderr)

class InitializeCliTests(unittest.TestCase):
    def test_real_optimized_layout_and_evidence_are_written(self):
        import json
        from gridfleet.workload import Workload,Outbound,save_template
        from test_storage import MAP
        with tempfile.TemporaryDirectory() as temp:
            root=Path(temp);m=root/'map.json';workbook=root/'plan.xlsx';out=root/'layout.json'
            m.write_text(MAP.to_json())
            save_template(workbook,Workload((),(Outbound('early',1,'out'),Outbound('late',10,'out')),('early','late')))
            cmd=[sys.executable,'-m','gridfleet','initialize',str(m),str(workbook),str(out),'--seed','42','--robots','1','--progress']
            result=subprocess.run(cmd,capture_output=True,text=True)
            self.assertEqual(result.returncode,0,result.stderr)
            data=json.loads(out.read_text());events=[json.loads(line) for line in result.stderr.splitlines()]
            self.assertEqual(data['initialCargoCount'],2);self.assertEqual(len(data['evidence']),2)
            positions={x['cargo_id']:x['cell'] for x in data['inventory']}
            self.assertGreater(positions['early'][1],positions['late'][1])
            self.assertEqual(events[-1]['examined_candidates'],data['examinedCandidates'])
            self.assertEqual(len(data['robots']),1)
    def test_failure_does_not_create_output(self):
        from gridfleet.workload import Workload,Outbound,save_template
        from test_storage import MAP
        with tempfile.TemporaryDirectory() as temp:
            root=Path(temp);m=root/'map.json';book=root/'plan.xlsx';out=root/'layout.json'
            m.write_text(MAP.to_json())
            save_template(book,Workload((),tuple(Outbound(str(i),i,'out') for i in range(4)),tuple(str(i) for i in range(4))))
            cmd=[sys.executable,'-m','gridfleet','initialize',str(m),str(book),str(out),'--robots','1']
            result=subprocess.run(cmd,capture_output=True,text=True)
            self.assertEqual(result.returncode,1);self.assertFalse(out.exists())

class AtomicInitializationOutputTests(unittest.TestCase):
    def test_failed_replace_preserves_existing_file_and_cleans_temp(self):
        from unittest.mock import patch
        from gridfleet.cli import _write_json_atomic
        with tempfile.TemporaryDirectory() as temp:
            root=Path(temp);output=root/'layout.json';output.write_text('original')
            with patch('gridfleet.cli.os.replace',side_effect=OSError('simulated write failure')):
                with self.assertRaises(OSError):_write_json_atomic(output,{'a':1})
            self.assertEqual(output.read_text(),'original')
            self.assertEqual(list(root.iterdir()),[output])
