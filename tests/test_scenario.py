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

class AlgorithmFreezeTests(unittest.TestCase):
    def test_weights_and_search_limits_change_fingerprint(self):
        from gridfleet.scenario import AlgorithmSettings
        from gridfleet.storage import InitialWeights
        m=WarehouseMap.from_dict(MAP);w=Workload((),(),());config=ScenarioConfig()
        default=Scenario.create(m,w,config)
        altered=Scenario.create(m,w,config,AlgorithmSettings(initial_weights=InitialWeights(outbound=1,depth=0,blocking=0,traffic=0)))
        self.assertNotEqual(default.content_hash,altered.content_hash)
        self.assertNotEqual(default.content_hash,Scenario.create(m,w,config,AlgorithmSettings(initial_beam_width=4)).content_hash)
        with self.assertRaises(ValueError):AlgorithmSettings(validator_max_states=0)

class QueueConfigurationTests(unittest.TestCase):
    def test_overrides_are_frozen_and_unknown_ports_rejected(self):
        m=WarehouseMap.from_dict(MAP);w=Workload((),(),())
        config=ScenarioConfig(inbound_queue_capacity=4,inbound_queue_capacities=(('IN-01',0),))
        self.assertEqual(config.queue_capacities(['IN-01']),{'IN-01':0})
        self.assertNotEqual(Scenario.create(m,w,config).content_hash,Scenario.create(m,w,ScenarioConfig()).content_hash)
        with self.assertRaises(ValueError):Scenario.create(m,w,ScenarioConfig(inbound_queue_capacities=(('BAD',1),)))
