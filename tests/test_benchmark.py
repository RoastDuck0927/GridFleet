import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

class BenchmarkTests(unittest.TestCase):
    def test_small_real_run_records_input_output_and_evidence(self):
        with tempfile.TemporaryDirectory() as temp:
            output=Path(temp)/'result.json'
            p=subprocess.run([sys.executable,'scripts/benchmark_initial.py','--count','2','--beam','2','--progress-every','1','--output',str(output)],capture_output=True,text=True)
            self.assertEqual(p.returncode,0,p.stderr)
            result=json.loads(output.read_text())
            self.assertEqual(result['cargoCount'],2);self.assertEqual(len(result['inventory']),2)
            self.assertEqual(len(result['searchEvidence']),2);self.assertEqual(len(result['revalidationEvidence']),2)
            self.assertGreater(result['candidateCount'],0);self.assertGreaterEqual(result['elapsedSeconds'],0)
            self.assertEqual(len(result['gitCommit']),40)
