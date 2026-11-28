import unittest
from gridfleet.deadlock import WaitEdge,find_cycles

class DeadlockTests(unittest.TestCase):
    def test_persistent_cycle_and_future_release(self):
        edges=(WaitEdge('a','b',0),WaitEdge('b','a',0))
        self.assertEqual(find_cycles(edges,now=9),())
        self.assertEqual(find_cycles(edges,now=10),(('a','b'),))
        ordinary=(WaitEdge('a','b',0,20),WaitEdge('b','a',0))
        self.assertEqual(find_cycles(ordinary,now=10),())
    def test_disjoint_cycles_and_chain(self):
        edges=(WaitEdge('a','b',0),WaitEdge('b','a',0),WaitEdge('c','d',0),
               WaitEdge('d','c',0),WaitEdge('x','a',0))
        self.assertEqual(find_cycles(edges,now=20),(('a','b'),('c','d')))
