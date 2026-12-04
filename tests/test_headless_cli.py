"""Exercise real headless scenarios through the public CLI."""
from dataclasses import asdict
import json
import subprocess
import sys
import tempfile
from pathlib import Path
import unittest

from gridfleet.config import ScenarioConfig
from gridfleet.fleet_mixed_concurrent import FleetMixedConcurrentDispatcher
from gridfleet.initialize import initialize
from gridfleet.metrics import fleet_resource_report,run_status_report
from gridfleet.scenario import Scenario
from gridfleet.workload import Inbound,Outbound,Workload,load_workload,save_template
from test_fleet_mixed import MAP

class HeadlessCliTests(unittest.TestCase):
    def test_real_cli_report_matches_independent_engine_execution(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);mapfile=root/"map.json";book=root/"orders.xlsx";output=root/"report.json"
            mapfile.write_text(MAP.to_json(),encoding="utf-8")
            work=Workload((Inbound("new",0,"in1"),),(Outbound("initial",0,"out1"),Outbound("new",200,"out2")),("initial",))
            save_template(book,work)
            command=[sys.executable,"-m","gridfleet","simulate",str(mapfile),str(book),str(output),"--robots","2","--seed","1"]
            completed=subprocess.run(command,capture_output=True,text=True,timeout=30)
            self.assertEqual(completed.returncode,0,completed.stderr);data=json.loads(output.read_text())
            scenario=Scenario.create(MAP,load_workload(book,MAP),ScenarioConfig(robot_count=2,seed=1))
            world=initialize(scenario);fleet=FleetMixedConcurrentDispatcher(world);self.assertEqual(fleet.run(),"COMPLETED")
            expected=json.loads(json.dumps(asdict(run_status_report(fleet.runner))))
            robots=json.loads(json.dumps([asdict(item) for item in fleet_resource_report(world.clock)]))
            self.assertEqual(data["scenarioHash"],scenario.content_hash)
            self.assertEqual(data["status"],expected);self.assertEqual(data["robots"],robots)
            self.assertEqual(data["status"]["cargo"]["completed_outbound"],2)
            self.assertEqual(data["status"]["cargo"]["planned_outbound"],2)
            self.assertEqual(data["initialLayout"]["cargoCount"],1)
            self.assertGreaterEqual(data["wallSeconds"],0)

    def test_stalled_run_writes_unfinished_report_and_nonzero_exit(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);mapfile=root/"map.json";book=root/"orders.xlsx";output=root/"report.json"
            mapfile.write_text(MAP.to_json(),encoding="utf-8")
            work=Workload((Inbound("a",0,"in1"),Inbound("b",0,"in2")),
                (Outbound("i",0,"out1"),Outbound("j",0,"out2"),Outbound("k",0,"out1"),Outbound("l",0,"out2"),
                 Outbound("a",90,"out1"),Outbound("b",90,"out2")),("i","j","k","l"))
            save_template(book,work)
            command=[sys.executable,"-m","gridfleet","simulate",str(mapfile),str(book),str(output),"--robots","8","--seed","6","--recovery-fallback-attempts","0"]
            completed=subprocess.run(command,capture_output=True,text=True,timeout=45)
            self.assertEqual(completed.returncode,2,completed.stderr);data=json.loads(output.read_text())
            status=data["status"];self.assertEqual(status["status"],"STALLED")
            self.assertTrue(status["engine_reason"]);self.assertTrue(status["unfinished"])
            self.assertEqual(status["cargo"]["planned_outbound"],6)
            self.assertEqual(status["cargo"]["planned_outbound"],status["cargo"]["completed_outbound"]+
                             status["cargo"]["failed_outbound"]+status["cargo"]["unfinished_outbound"])

    def test_separate_processes_reproduce_the_same_simulation(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);mapfile=root/"map.json";book=root/"orders.xlsx"
            mapfile.write_text(MAP.to_json(),encoding="utf-8")
            work=Workload((Inbound("new",0,"in1"),),(Outbound("initial",0,"out1"),Outbound("new",200,"out2")),("initial",))
            save_template(book,work);outputs=[]
            for index in range(2):
                output=root/f"result-{index}.json"
                command=[sys.executable,"-m","gridfleet","simulate",str(mapfile),str(book),str(output),"--robots","2","--seed","1"]
                result=subprocess.run(command,capture_output=True,text=True,timeout=30)
                self.assertEqual(result.returncode,0,result.stderr)
                data=json.loads(output.read_text());data.pop("wallSeconds");outputs.append(data)
            self.assertEqual(outputs[0],outputs[1])

    def test_empty_workload_reports_zero_denominator_without_invented_rate(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);mapfile=root/"map.json";book=root/"orders.xlsx";output=root/"report.json"
            mapfile.write_text(MAP.to_json(),encoding="utf-8")
            save_template(book,Workload((),(),()))
            result=subprocess.run([sys.executable,"-m","gridfleet","simulate",str(mapfile),str(book),str(output),"--robots","1"],capture_output=True,text=True,timeout=15)
            self.assertEqual(result.returncode,0,result.stderr)
            report=json.loads(output.read_text())["status"]["cargo"]
            self.assertEqual(report["planned_outbound"],0)
            self.assertIsNone(report["outbound_completion_rate"])

    def test_output_cannot_replace_input(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);mapfile=root/"map.json";book=root/"orders.xlsx"
            original=MAP.to_json();mapfile.write_text(original,encoding="utf-8")
            save_template(book,Workload((),(),()))
            result=subprocess.run([sys.executable,"-m","gridfleet","simulate",str(mapfile),str(book),str(mapfile),"--robots","1"],capture_output=True,text=True,timeout=10)
            self.assertEqual(result.returncode,1);self.assertIn("output must differ",result.stderr)
            self.assertEqual(mapfile.read_text(encoding="utf-8"),original)
