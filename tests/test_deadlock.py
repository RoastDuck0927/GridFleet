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

class YieldTests(unittest.TestCase):
    def test_bounded_recovery_respects_energy_and_reservations(self):
        from gridfleet.deadlock import try_safe_yield
        from gridfleet.energy import Battery
        from gridfleet.config import ScenarioConfig
        from gridfleet.motion import build_trajectory
        from gridfleet.reservations import ReservationTable
        from test_m1 import MAP
        from gridfleet.map import WarehouseMap
        m=WarehouseMap.from_dict(MAP)
        t=ReservationTable(3,5,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=m)
        def stationary(cell):return build_trajectory([cell],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2)
        old=t.commit('a',stationary((1,1)));t.commit('b',stationary((1,2)))
        kw=dict(robot_id='a',at=0,candidates=[(1,2),(0,1)],warehouse_map=m,inventory=set(),loaded=False,
                table=t,config=ScenarioConfig(),to_charger_wh=2,waiting_wh=1,charger_reachable=True)
        low=try_safe_yield(**kw,battery=Battery(500,1))
        self.assertIsNone(low.plan);self.assertEqual(t.get('a'),old)
        success=try_safe_yield(**kw,battery=Battery(500,500))
        self.assertIsNotNone(success.plan);self.assertEqual(success.plan.version,2)
        self.assertIn('not yet verified',success.reason)

class YieldClockTests(unittest.TestCase):
    def test_yield_requires_matching_reservation_clock(self):
        from gridfleet.deadlock import try_safe_yield
        from gridfleet.energy import Battery
        from gridfleet.config import ScenarioConfig
        from gridfleet.motion import build_trajectory
        from gridfleet.reservations import ReservationTable
        from test_m1 import MAP
        from gridfleet.map import WarehouseMap
        m=WarehouseMap.from_dict(MAP);t=ReservationTable(3,5,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=m)
        old=t.commit('r',build_trajectory([(1,1)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2))
        t.advance_to(2)
        with self.assertRaises(ValueError):
            try_safe_yield(robot_id='r',at=1,candidates=[(0,1)],warehouse_map=m,inventory=set(),loaded=False,
                           table=t,battery=Battery(500,500),config=ScenarioConfig(),to_charger_wh=1,waiting_wh=0,charger_reachable=True)
        self.assertEqual(t.get('r'),old)
