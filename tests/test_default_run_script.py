"""Exercise the default-run reporter with a small real simulation."""
from contextlib import redirect_stdout
from io import StringIO
import json
from pathlib import Path
import runpy
import unittest
from unittest.mock import patch
from gridfleet.config import ScenarioConfig
from gridfleet.workload import Inbound,Outbound,Workload
import test_fleet_mixed

class DefaultRunScriptTests(unittest.TestCase):
    def test_reporter_uses_real_fleet_and_independent_safety_checks(self):
        work=Workload((Inbound("new",0,"in1"),),
                      (Outbound("old",0,"out1"),Outbound("new",200,"out2")),("old",))
        config=ScenarioConfig(robot_count=2,seed=1)
        class SmallConfig(ScenarioConfig):
            def __init__(self,**kwargs):super().__init__(robot_count=2,seed=1)
        output=StringIO()
        with patch("gridfleet.map.default_map",return_value=test_fleet_mixed.MAP), \
             patch("gridfleet.workload.generate_workload",return_value=work), \
             patch("gridfleet.config.ScenarioConfig",SmallConfig),redirect_stdout(output):
            runpy.run_path(str(Path(__file__).resolve().parents[1]/"scripts"/"verify_default_run.py"))
        records=[json.loads(line) for line in output.getvalue().splitlines()]
        final=records[-1]
        self.assertEqual(final["phase"],"finished");self.assertEqual(final["status"],"COMPLETED")
        self.assertEqual((final["planned_outbound"],final["completed_outbound"]),(2,2))
        for field in ("robot_collisions","pallet_conflicts","early_departures","energy_violations_at_event_boundaries"):
            self.assertEqual(final[field],0)
        self.assertGreaterEqual(final["minimum_observed_wh"],config.energy_reserve*config.battery_capacity_wh)
