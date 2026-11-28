import unittest
from gridfleet.initial_robots import initial_robot_positions
from gridfleet.map import WarehouseMap
from test_m1 import MAP

class InitialRobotTests(unittest.TestCase):
    def test_positions_seeded_unique_and_legal(self):
        m = WarehouseMap.from_dict(MAP)
        positions = initial_robot_positions(m, 5, 42)
        self.assertEqual(positions, initial_robot_positions(m, 5, 42))
        self.assertEqual(len(set(positions.values())), 5)
        self.assertTrue(all(m.grid[r][c] in 'SA' for r,c in positions.values()))
        with self.assertRaises(ValueError): initial_robot_positions(m, 100, 42)
        with self.assertRaises(ValueError): initial_robot_positions(m, 1, True)
