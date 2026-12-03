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

class ProjectedPickupTests(unittest.TestCase):
    def test_projection_matches_copy_and_preserves_original(self):
        from copy import deepcopy
        import random
        from test_fleet_mixed import MAP as large_map
        rng=random.Random(337)
        cells=[(r,c) for r,row in enumerate(large_map.grid) for c,k in enumerate(row) if k=="S"]
        for case in range(300):
            timeline=InventoryTimeline(large_map)
            chosen=rng.sample(cells,rng.randrange(1,len(cells)+1))
            for index,cell in enumerate(chosen):
                timeline.add(PalletInterval(str(index),cell,rng.choice((0,1,2,5))))
            cargo=str(rng.randrange(len(chosen)))
            item=next(x for x in timeline.intervals if x.cargo_id==cargo)
            pickup=item.start+rng.choice((0,1,3))
            coverage=[]
            for _ in range(12):
                start=rng.choice((0,1,2,5,8));end=start+rng.choice((.5,1,4))
                coverage.append(CellInterval(rng.choice(cells),start,end))
            coverage=tuple(coverage);before=timeline.intervals
            projected=deepcopy(timeline);projected.advance_to(pickup);projected.close_on_pickup(cargo,pickup)
            expected=tuple(sorted({(p.cargo_id,p.cell) for v in coverage for p in projected.intervals
                                   if v.cell==p.cell and v.start<p.end and p.start<v.end}))
            self.assertEqual(timeline.conflicts_after_pickup(coverage,cargo,pickup),expected,case)
            self.assertEqual(projected.conflicts(coverage,loaded=True),expected,case)
            self.assertEqual(timeline.intervals,before)
            self.assertEqual(timeline.now,0)

    def test_projection_rejects_invalid_pickup_and_coverage(self):
        t=InventoryTimeline(MAP);t.add(PalletInterval('a',(1,2),0));t.advance_to(2)
        with self.assertRaisesRegex(ValueError,'monotonic'):t.conflicts_after_pickup((),'a',1)
        with self.assertRaisesRegex(ValueError,'unique'):t.conflicts_after_pickup((),'missing',2)
        with self.assertRaisesRegex(ValueError,'occupancy'):
            t.conflicts_after_pickup((CellInterval((1,2),float('nan'),4),),'a',2)
        self.assertEqual(t.intervals,(PalletInterval('a',(1,2),0),))

class ProjectionCopyTests(unittest.TestCase):
    def test_projection_mutations_leave_original_unchanged(self):
        original=InventoryTimeline(MAP);original.add(PalletInterval('a',(1,2),0))
        fork=original.copy_for_projection()
        self.assertIsNot(fork,original);self.assertIs(fork.map,original.map)
        fork.advance_to(2);fork.close_on_pickup('a',2);fork.add(PalletInterval('b',(1,3),2))
        self.assertEqual(original.now,0)
        self.assertEqual(original.intervals,(PalletInterval('a',(1,2),0),))
        with self.assertRaises(ValueError):original.add(PalletInterval('a',(1,4),2))

    def test_mutable_map_uses_full_copy(self):
        from dataclasses import replace
        mutable=replace(MAP,grid=list(MAP.grid))
        original=InventoryTimeline(mutable);original.add(PalletInterval('a',(1,2),0))
        fork=original.copy_for_projection()
        self.assertIsNot(fork.map,original.map)
        fork.map.grid[0]="XXXXXX"
        self.assertNotEqual(fork.map.grid,original.map.grid)
        self.assertEqual(original.intervals,(PalletInterval('a',(1,2),0),))
