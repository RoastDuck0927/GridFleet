import unittest
from gridfleet.traversal import traversable
from test_storage import MAP

class TraversalTests(unittest.TestCase):
    def test_empty_under_pallet_loaded_blocked_endpoint_scoped(self):
        inventory={(1,2),(1,3)}
        self.assertTrue(traversable(MAP,(1,2),loaded=False,inventory=inventory))
        self.assertFalse(traversable(MAP,(1,2),loaded=True,inventory=inventory))
        self.assertTrue(traversable(MAP,(1,2),loaded=True,inventory=inventory,handling_cargo_cell=(1,2)))
        self.assertFalse(traversable(MAP,(1,3),loaded=True,inventory=inventory,handling_cargo_cell=(1,2)))
        self.assertFalse(traversable(MAP,(1,5),loaded=True,inventory=inventory))
        self.assertTrue(traversable(MAP,(1,5),loaded=True,inventory=inventory,allowed_facility='out'))
        self.assertFalse(traversable(MAP,(1,5),loaded=True,inventory=inventory,allowed_facility='in'))
