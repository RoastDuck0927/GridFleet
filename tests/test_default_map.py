import unittest
from gridfleet.map import WarehouseMap,default_map

class DefaultMapTests(unittest.TestCase):
    def test_default_map_is_valid_and_round_trips(self):
        m=default_map()
        self.assertEqual((m.rows,m.cols,m.cell_size_meters),(30,50,1))
        self.assertGreater(sum(row.count('S') for row in m.grid),0)
        self.assertGreater(sum(row.count('A') for row in m.grid),0)
        self.assertEqual(WarehouseMap.from_json(m.to_json()),m)
