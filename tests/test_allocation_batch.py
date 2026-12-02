"""Real optimization caching remains scoped, input-sensitive and deterministic."""
import unittest
from contextlib import nullcontext
from unittest.mock import patch
from gridfleet import storage
from gridfleet.flow import CargoFlow
import test_fleet_mixed

class AllocationBatchTests(unittest.TestCase):
    def test_identical_inputs_reused_but_changes_and_scope_exit_recompute(self):
        initial,_=test_fleet_mixed.AutomaticMixedFleetTests().make(robots=2)
        flow=initial.flow;flow.arrive("new",0);flow.admit("in1",0);cargo=flow.records["new"]
        original=storage.allocate_storage
        with patch.object(storage,"allocate_storage",wraps=original) as calls:
            with flow.allocation_batch():
                first=flow._allocation(cargo);second=flow._allocation(cargo)
                self.assertEqual(first,second);self.assertEqual(calls.call_count,1)
                flow.future_inbound_demand["in1"]+=1
                flow._allocation(cargo);self.assertEqual(calls.call_count,2)
                flow.records["initial"].release_time+=1
                flow._allocation(cargo);self.assertEqual(calls.call_count,3)
            flow._allocation(cargo);self.assertEqual(calls.call_count,4)
            self.assertIsNone(flow._allocation_cache)
            with self.assertRaisesRegex(RuntimeError,"test failure"):
                with flow.allocation_batch():raise RuntimeError("test failure")
            self.assertIsNone(flow._allocation_cache)

    def test_real_fleet_run_matches_uncached_preflight(self):
        original=storage.allocate_storage
        def run(cached):
            initial,fleet=test_fleet_mixed.AutomaticMixedFleetTests().make(robots=3)
            no_cache=patch.object(CargoFlow,"allocation_batch",lambda self,cache=None:nullcontext()) if not cached else nullcontext()
            with patch.object(storage,"allocate_storage",wraps=original) as calls,no_cache:
                status=fleet.run();count=calls.call_count
            return (status,fleet.assignments,fleet.inbound_assignments,fleet.crossdock_assignments,
                    fleet.paths,fleet.workload_events.events,
                    tuple((c.cargo_id,c.state,c.stored_at,c.departed_time) for c in initial.flow.records.values()),
                    tuple((r,m.battery.remaining_wh) for r,m in sorted(initial.clock.meters.items()))),count
        expected,uncached=run(False);actual,cached=run(True)
        self.assertEqual(actual,expected);self.assertEqual(actual[0],"COMPLETED")
        self.assertLess(cached,uncached)

    def test_cross_batch_reuse_is_bounded_and_outside_preflight_recomputes(self):
        from collections import OrderedDict
        initial,_=test_fleet_mixed.AutomaticMixedFleetTests().make(robots=2)
        flow=initial.flow;flow.arrive("new",0);flow.admit("in1",0);cargo=flow.records["new"]
        cache=OrderedDict()
        with patch.object(storage,"allocate_storage",wraps=storage.allocate_storage) as calls:
            with flow.allocation_batch(cache):first=flow._allocation(cargo)
            with flow.allocation_batch(cache):self.assertEqual(flow._allocation(cargo),first)
            self.assertEqual(calls.call_count,1)
            for value in range(20):
                flow.future_inbound_demand["in1"]=value+10
                with flow.allocation_batch(cache):flow._allocation(cargo)
            self.assertEqual(len(cache),16);self.assertEqual(calls.call_count,21)
            flow._allocation(cargo);self.assertEqual(calls.call_count,22)
            self.assertIsNone(flow._allocation_cache)
