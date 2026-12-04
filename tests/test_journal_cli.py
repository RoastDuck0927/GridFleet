"""End-to-end real journal creation and checked CLI seek."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from gridfleet.workload import Inbound,Outbound,Workload,save_template
from test_fleet_mixed import MAP

class JournalCliTests(unittest.TestCase):
    def test_record_seek_and_corruption_failure(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);mapfile=root/"map.json";book=root/"orders.xlsx"
            report=root/"report.json";journal=root/"journal.json"
            mapfile.write_text(MAP.to_json(),encoding="utf-8")
            work=Workload((Inbound("new",0,"in1"),),(Outbound("initial",0,"out1"),Outbound("new",200,"out2")),("initial",))
            save_template(book,work)
            result=subprocess.run([sys.executable,"-m","gridfleet","simulate",str(mapfile),str(book),str(report),
                "--robots","2","--seed","1","--journal",str(journal)],capture_output=True,text=True,timeout=40)
            self.assertEqual(result.returncode,0,result.stderr)
            data=json.loads(report.read_text());envelope=json.loads(journal.read_text())
            self.assertEqual(data["journal"]["sha256"],envelope["sha256"])
            self.assertEqual(data["journal"]["runId"],envelope["payload"]["runId"])
            self.assertEqual(data["scenarioHash"],envelope["payload"]["scenarioHash"])
            duration=data["status"]["logical_seconds"]
            replay=subprocess.run([sys.executable,"-m","gridfleet","replay",str(journal),"--time",str(duration)],
                                  capture_output=True,text=True,timeout=10)
            self.assertEqual(replay.returncode,0,replay.stderr);state=json.loads(replay.stdout)
            self.assertEqual(state["engineStatus"],"COMPLETED")
            self.assertEqual({cargo["state"] for cargo in state["cargo"].values()},{"DEPARTED"})
            self.assertEqual(set(state["robots"]),{robot["robot_id"] for robot in data["robots"]})
            for robot in data["robots"]:
                self.assertAlmostEqual(state["robots"][robot["robot_id"]]["remainingWh"],robot["remaining_wh"])
            envelope["payload"]["duration"]+=1;journal.write_text(json.dumps(envelope))
            failed=subprocess.run([sys.executable,"-m","gridfleet","replay",str(journal),"--time","0"],
                                  capture_output=True,text=True,timeout=10)
            self.assertEqual(failed.returncode,1);self.assertIn("checksum",failed.stderr)

    def test_stalled_run_remains_replayable_with_unfinished_cargo(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);mapfile=root/"map.json";book=root/"orders.xlsx"
            report=root/"report.json";journal=root/"journal.json"
            mapfile.write_text(MAP.to_json(),encoding="utf-8")
            work=Workload((Inbound("a",0,"in1"),Inbound("b",0,"in2")),
                (Outbound("i",0,"out1"),Outbound("j",0,"out2"),Outbound("k",0,"out1"),Outbound("l",0,"out2"),
                 Outbound("a",90,"out1"),Outbound("b",90,"out2")),("i","j","k","l"))
            save_template(book,work)
            result=subprocess.run([sys.executable,"-m","gridfleet","simulate",str(mapfile),str(book),str(report),
                "--robots","8","--seed","6","--recovery-fallback-attempts","0","--journal",str(journal)],capture_output=True,text=True,timeout=75)
            self.assertEqual(result.returncode,2,result.stderr)
            data=json.loads(report.read_text());self.assertEqual(data["status"]["status"],"STALLED")
            replay=subprocess.run([sys.executable,"-m","gridfleet","replay",str(journal),
                "--time",str(data["status"]["logical_seconds"])],capture_output=True,text=True,timeout=10)
            self.assertEqual(replay.returncode,0,replay.stderr)
            state=json.loads(replay.stdout);self.assertEqual(state["engineStatus"],"STALLED")
            unfinished={item["cargo_id"]:item["state"] for item in data["status"]["unfinished"]}
            self.assertEqual({cid:state["cargo"][cid]["state"] for cid in unfinished},unfinished)

    def test_journal_cannot_overwrite_report_or_inputs(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);mapfile=root/"map.json";book=root/"orders.xlsx";report=root/"report.json"
            original=MAP.to_json();mapfile.write_text(original,encoding="utf-8")
            save_template(book,Workload((),(),()))
            for journal in (mapfile,book,report):
                with self.subTest(journal=journal):
                    result=subprocess.run([sys.executable,"-m","gridfleet","simulate",str(mapfile),str(book),str(report),
                        "--robots","1","--journal",str(journal)],capture_output=True,text=True,timeout=10)
                    self.assertEqual(result.returncode,1);self.assertIn("journal must differ",result.stderr)
            self.assertEqual(mapfile.read_text(encoding="utf-8"),original)
