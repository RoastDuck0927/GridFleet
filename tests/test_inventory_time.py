import unittest
from gridfleet.inventory_time import InventoryTimeline,PalletInterval
from gridfleet.occupancy import CellInterval
from test_storage import MAP

class InventoryTimelineTests(unittest.TestCase):
    def test_future_pallet_blocks_loaded_but_not_empty(self):
        t=InventoryTimeline(MAP);t.add(PalletInterval('a',(1,3),10))
        route=(CellInterval((1,3),12,13),)
        self.assertEqual(t.conflicts(route,loaded=True),(('a',(1,3)),))
        self.assertEqual(t.conflicts(route,loaded=False),())
        self.assertEqual(t.conflicts((CellInterval((1,3),1,2),),loaded=True),())
    def test_unique_pallet_and_actual_pickup_clearance(self):
        t=InventoryTimeline(MAP);t.add(PalletInterval('a',(1,3),0))
        with self.assertRaises(ValueError):t.add(PalletInterval('b',(1,3),5))
        with self.assertRaises(ValueError):t.add(PalletInterval('a',(1,2),5))
        with self.assertRaises(ValueError):t.close_on_pickup('a',10)
        t.advance_to(10);t.close_on_pickup('a',10)
        self.assertEqual(t.conflicts((CellInterval((1,3),10,11),),loaded=True),())
        t.add(PalletInterval('b',(1,3),10))
        self.assertEqual(t.conflicts((CellInterval((1,3),10,11),),loaded=True),(('b',(1,3)),))

class TimelineValidationTests(unittest.TestCase):
    def test_empty_mode_still_rejects_invalid_intervals(self):
        t=InventoryTimeline(MAP)
        with self.assertRaises(ValueError):t.conflicts((CellInterval((1,3),float('nan'),5),),loaded=False)
        t.advance_to(5)
        with self.assertRaises(ValueError):t.add(PalletInterval('a',(1,2),1))
        with self.assertRaises(ValueError):t.advance_to(4)

class NoPlannedDisappearanceTests(unittest.TestCase):
    def test_no_future_departure_and_no_relocation(self):
        t=InventoryTimeline(MAP)
        with self.assertRaises(ValueError):t.add(PalletInterval('a',(1,2),0,10))
        t.add(PalletInterval('a',(1,2),0));t.advance_to(5);t.close_on_pickup('a',5)
        with self.assertRaises(ValueError):t.add(PalletInterval('a',(1,3),6))

class FutureCancellationTests(unittest.TestCase):
    def test_only_unplaced_future_interval_can_be_cancelled(self):
        t=InventoryTimeline(MAP);t.add(PalletInterval('a',(1,2),10));t.advance_to(5)
        t.cancel_future('a');self.assertEqual(t.intervals,())
        t.add(PalletInterval('a',(1,3),10));t.advance_to(10)
        with self.assertRaises(ValueError):t.cancel_future('a')
        self.assertEqual(t.intervals[0].cell,(1,3))

class ZeroTimePickupTests(unittest.TestCase):
    def test_immediate_pickup_keeps_no_relocation_history(self):
        t=InventoryTimeline(MAP);t.add(PalletInterval('a',(1,2),0))
        t.close_on_pickup('a',0)
        self.assertEqual(t.intervals,())
        with self.assertRaises(ValueError):t.add(PalletInterval('a',(1,3),1))
