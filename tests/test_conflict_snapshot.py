"""Wait-graph diagnostics must not retain candidate execution frames."""
import gc
import unittest
import weakref

from gridfleet.deadlock import edge_from_reservation_conflict
from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
from gridfleet.reservations import ReservationConflict

class Marker:
    pass

class ConflictSnapshotTests(unittest.TestCase):
    def test_wait_fields_survive_without_retaining_traceback_locals(self):
        fleet=object.__new__(FleetInitialConcurrentDispatcher);fleet._candidate_conflicts={}
        def observe():
            large_candidate=Marker();ref=weakref.ref(large_candidate)
            try:
                raise ReservationConflict("cell held",cell=(2,3),holder="R-2",expected_release=12,
                                          holder_version=4,requester_version=7)
            except ReservationConflict as conflict:
                expected=edge_from_reservation_conflict("R-1",conflict,since=2)
                fleet._remember_candidate_conflict("R-1","cargo",conflict)
            return ref,expected
        ref,expected=observe();gc.collect()
        stored=fleet._candidate_conflicts[("R-1","cargo")]
        self.assertIsNone(ref());self.assertIsNone(stored.__traceback__)
        self.assertEqual(str(stored),"cell held");self.assertEqual(stored.cell,(2,3))
        self.assertEqual(edge_from_reservation_conflict("R-1",stored,since=2),expected)
