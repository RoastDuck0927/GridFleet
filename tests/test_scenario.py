import unittest
from gridfleet.config import ScenarioConfig
from gridfleet.map import WarehouseMap
from gridfleet.scenario import Scenario
from gridfleet.workload import Inbound,Outbound,Workload,WorkloadError
from test_m1 import MAP

class ScenarioTests(unittest.TestCase):
    def test_stable_hash_and_changed_configuration(self):
        m=WarehouseMap.from_dict(MAP)
        w=Workload((Inbound('a',1,'IN-01'),),(Outbound('a',5,'OUT-01'),),())
        s=Scenario.create(m,w,ScenarioConfig(seed=42))
        self.assertEqual(s.content_hash,Scenario.create(m,w,ScenarioConfig(seed=42)).content_hash)
        self.assertNotEqual(s.content_hash,Scenario.create(m,w,ScenarioConfig(seed=43)).content_hash)
        self.assertEqual(len(s.content_hash),64)
    def test_invalid_workload_rejected_before_freezing(self):
        m=WarehouseMap.from_dict(MAP)
        w=Workload((Inbound('a',-1,'IN-01'),),(Outbound('a',5,'OUT-01'),),())
        with self.assertRaises(WorkloadError):Scenario.create(m,w,ScenarioConfig())
