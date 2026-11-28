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
