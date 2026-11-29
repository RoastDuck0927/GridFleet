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

class RealReservationWaitGraphTests(unittest.TestCase):
    def test_actual_conflicts_build_cycle_with_unknown_release(self):
        from gridfleet.deadlock import edge_from_reservation_conflict
        from gridfleet.motion import build_trajectory
        from gridfleet.reservations import ReservationConflict,ReservationTable
        table=ReservationTable(3,4,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01)
        def path(cells):return build_trajectory(cells,cell_size=1,acceleration=1,deceleration=1,max_speed=1)
        table.commit('a',path([(1,1)]));table.commit('b',path([(1,2)]))
        with self.assertRaises(ReservationConflict) as ac:table.propose_at_stop('a',path([(1,1),(1,2)]),0)
        with self.assertRaises(ReservationConflict) as bc:table.propose_at_stop('b',path([(1,2),(1,1)]),0)
        edges=(edge_from_reservation_conflict('a',ac.exception,since=0),edge_from_reservation_conflict('b',bc.exception,since=0))
        self.assertEqual(find_cycles(edges,now=9),())
        self.assertEqual(find_cycles(edges,now=10),(('a','b'),))
        self.assertEqual(table.get('a').version,1);self.assertEqual(table.get('b').version,1)
    def test_static_conflict_does_not_fabricate_waiting_vehicle(self):
        from gridfleet.deadlock import edge_from_reservation_conflict
        from gridfleet.motion import build_trajectory
        from gridfleet.reservations import ReservationConflict,ReservationTable
        table=ReservationTable(3,4,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01)
        path=build_trajectory([(1,1)],cell_size=1,acceleration=1,deceleration=1,max_speed=1)
        with self.assertRaises(ReservationConflict) as error:table.commit('a',path,blocked_cells={(1,1)})
        with self.assertRaises(ValueError):edge_from_reservation_conflict('a',error.exception,since=0)
    def test_real_future_release_suppresses_cycle_until_reservation_can_clear(self):
        from gridfleet.deadlock import edge_from_reservation_conflict
        from gridfleet.motion import build_trajectory
        from gridfleet.reservations import ReservationConflict,ReservationTable
        table=ReservationTable(3,4,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01)
        def path(cells,start=0):return build_trajectory(cells,cell_size=1,acceleration=1,deceleration=1,max_speed=1,start_time=start)
        table.commit('a',path([(1,0),(1,1),(1,2)],100));table.commit('b',path([(0,1)]))
        with self.assertRaises(ReservationConflict) as ac:table.propose_at_stop('a',path([(1,0),(0,0),(0,1)]),0)
        with self.assertRaises(ReservationConflict) as bc:table.propose_at_stop('b',path([(0,1),(1,1)]),0)
        edges=(edge_from_reservation_conflict('a',ac.exception,since=0),edge_from_reservation_conflict('b',bc.exception,since=0))
        self.assertGreater(bc.exception.expected_release,100)
        self.assertEqual(find_cycles(edges,now=10),())
        self.assertEqual(table.get('a').version,1);self.assertEqual(table.get('b').version,1)
        from gridfleet.deadlock import current_reservation_edges
        table.advance_to(bc.exception.expected_release)
        self.assertEqual(current_reservation_edges(edges,table),(edges[0],))
    def test_replaced_real_reservation_invalidates_observed_wait_edge(self):
        from gridfleet.deadlock import edge_from_reservation_conflict,current_reservation_edges
        from gridfleet.motion import build_trajectory
        from gridfleet.reservations import ReservationConflict,ReservationTable
        table=ReservationTable(3,4,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01)
        def path(cells):return build_trajectory(cells,cell_size=1,acceleration=1,deceleration=1,max_speed=1)
        table.commit('a',path([(1,1)]));table.commit('b',path([(1,2)]))
        with self.assertRaises(ReservationConflict) as error:table.propose_at_stop('a',path([(1,1),(1,2)]),0)
        edge=edge_from_reservation_conflict('a',error.exception,since=0)
        self.assertEqual(edge.holder_version,1);self.assertEqual(current_reservation_edges((edge,),table),(edge,))
        table.replace_at_stop('b',path([(1,2),(2,2)]),0)
        self.assertEqual(current_reservation_edges((edge,),table),())
    def test_waiter_replanning_also_invalidates_old_wait_edge(self):
        from gridfleet.deadlock import edge_from_reservation_conflict,current_reservation_edges
        from gridfleet.motion import build_trajectory
        from gridfleet.reservations import ReservationConflict,ReservationTable
        table=ReservationTable(3,4,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01)
        def path(cells):return build_trajectory(cells,cell_size=1,acceleration=1,deceleration=1,max_speed=1)
        table.commit('a',path([(1,1)]));table.commit('b',path([(1,2)]))
        with self.assertRaises(ReservationConflict) as error:table.propose_at_stop('a',path([(1,1),(1,2)]),0)
        edge=edge_from_reservation_conflict('a',error.exception,since=0)
        table.replace_at_stop('a',path([(1,1),(2,1)]),0)
        self.assertEqual(current_reservation_edges((edge,),table),())

class RealReservationWaitTrackerTests(unittest.TestCase):
    def test_real_waits_age_and_replanning_clears_cycle(self):
        from gridfleet.deadlock import ReservationWaitTracker
        from gridfleet.motion import build_trajectory
        from gridfleet.reservations import ReservationConflict,ReservationTable
        table=ReservationTable(3,4,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01)
        def path(cells,start=0):return build_trajectory(cells,cell_size=1,acceleration=1,deceleration=1,max_speed=1,start_time=start)
        table.commit('a',path([(1,1)]));table.commit('b',path([(1,2)]));tracker=ReservationWaitTracker(table)
        def observe(at):
            with self.assertRaises(ReservationConflict) as a:table.propose_at_stop('a',path([(1,1),(1,2)],at),at)
            with self.assertRaises(ReservationConflict) as b:table.propose_at_stop('b',path([(1,2),(1,1)],at),at)
            tracker.observe('a',a.exception,at=at);tracker.observe('b',b.exception,at=at)
        observe(0);table.advance_to(5);observe(5)
        self.assertEqual([e.since for e in tracker.edges()],[0,0]);self.assertEqual(tracker.cycles(),())
        table.advance_to(10);self.assertEqual(tracker.cycles(),(('a','b'),))
        table.replace_at_stop('b',path([(1,2),(2,2)],10),10)
        self.assertEqual(tracker.edges(),());self.assertEqual(tracker.cycles(),())
    def test_stale_observation_cannot_restart_wait(self):
        from gridfleet.deadlock import ReservationWaitTracker
        from gridfleet.motion import build_trajectory
        from gridfleet.reservations import ReservationConflict,ReservationTable
        table=ReservationTable(3,4,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01)
        def path(cells):return build_trajectory(cells,cell_size=1,acceleration=1,deceleration=1,max_speed=1)
        table.commit('a',path([(1,1)]));table.commit('b',path([(1,2)]))
        with self.assertRaises(ReservationConflict) as failure:table.propose_at_stop('a',path([(1,1),(1,2)]),0)
        table.replace_at_stop('b',path([(1,2),(2,2)]),0);tracker=ReservationWaitTracker(table)
        with self.assertRaisesRegex(ValueError,'stale'):tracker.observe('a',failure.exception,at=0)
        self.assertEqual(tracker.edges(),())
