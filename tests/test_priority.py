import unittest
from gridfleet.priority import task_priority

class PriorityTests(unittest.TestCase):
    def test_breakdown_and_storage_pressure(self):
        result=task_priority(kind='OUTBOUND',wait_seconds=150,queue_length=5,inventory_fraction=.8,unblocks=2)
        self.assertAlmostEqual(result.value,.25+.15+.075+.08+.08)
        self.assertEqual(result.points,round(result.value*10000))
        inbound=task_priority(kind='INBOUND',wait_seconds=0,queue_length=0,inventory_fraction=.8,unblocks=5)
        self.assertAlmostEqual(inbound.storage_component,.2);self.assertEqual(inbound.unblock_component,0)
    def test_input_validation_and_saturation(self):
        result=task_priority(kind='OUTBOUND',wait_seconds=10000,queue_length=100,inventory_fraction=1,unblocks=100)
        self.assertEqual(result.points,10000)
        with self.assertRaises(ValueError):task_priority(kind='CHARGING',wait_seconds=1,queue_length=0,inventory_fraction=.5,unblocks=0)
        with self.assertRaises(ValueError):task_priority(kind='INBOUND',wait_seconds=float('nan'),queue_length=0,inventory_fraction=.5,unblocks=0)

class PriorityWeightTests(unittest.TestCase):
    def test_weights_are_configurable(self):
        from gridfleet.priority import PriorityWeights
        w=PriorityWeights(type=0,wait=1,queue=0,storage=0,unblock=0)
        result=task_priority(kind='OUTBOUND',wait_seconds=150,queue_length=0,inventory_fraction=0,unblocks=0,weights=w)
        self.assertEqual(result.points,5000)
        with self.assertRaises(ValueError):PriorityWeights(type=1)
