"""Outbound preflight occupancy reuse is scoped to its read-only batch."""
import unittest
from unittest.mock import patch
from gridfleet.config import ScenarioConfig
from gridfleet.fleet_mixed_concurrent import FleetMixedConcurrentDispatcher
from gridfleet.initialize import initialize
from gridfleet.scenario import Scenario
from gridfleet.workload import Inbound,Outbound,Workload
from test_fleet_mixed import MAP

class OccupancyBatchTests(unittest.TestCase):
    def test_exact_robot_and_time_keys_and_independent_return_values(self):
        fleet=FleetMixedConcurrentDispatcher(initialize(Scenario.create(MAP,Workload((),(),()),ScenarioConfig(robot_count=3,seed=1))))
        a,b=fleet.robots[:2];fleet._batch_outbound_occupied={}
        with patch.object(fleet.clock.table,'get',wraps=fleet.clock.table.get) as get:
            first=fleet._other_occupied(a,0);count=get.call_count
            copied=fleet._other_occupied(a,0);self.assertEqual(get.call_count,count)
            copied.clear();self.assertEqual(fleet._other_occupied(a,0),first)
            fleet._other_occupied(b,0);fleet._other_occupied(a,1)
            self.assertEqual(get.call_count,count*3)
            fleet._batch_outbound_occupied=None
            fleet._other_occupied(a,0);self.assertEqual(get.call_count,count*4)

    def test_failed_candidate_discards_all_batch_caches(self):
        work=Workload((),(Outbound('i',0,'out1'),),('i',))
        fleet=FleetMixedConcurrentDispatcher(initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=2,seed=1))))
        with patch.object(fleet,'_offer',side_effect=RuntimeError('injected candidate failure')) as offer:
            with self.assertRaisesRegex(RuntimeError,'injected candidate failure'):fleet.run()
            self.assertGreater(offer.call_count,0)
        self.assertIsNone(fleet._batch_outbound_occupied)
        self.assertIsNone(fleet._batch_outbound_anchor_paths)
        self.assertIsNone(fleet._batch_outbound_dynamic_planners)
        self.assertIsNone(fleet._batch_outbound_charger_routes)
        self.assertIsNone(fleet._batch_outbound_coverage)

    def test_real_run_matches_no_cache(self):
        class Original(FleetMixedConcurrentDispatcher):
            def _other_occupied(self,robot,at):
                return {item.cell for other in self.robots if other!=robot for item in self.clock.table.get(other).intervals if item.end>at}
        work=Workload((Inbound('a',0,'in1'),Inbound('b',0,'in2')),
            (Outbound('i',0,'out1'),Outbound('j',0,'out2'),Outbound('k',0,'out1'),Outbound('l',0,'out2'),
             Outbound('a',90,'out1'),Outbound('b',90,'out2')),('i','j','k','l'))
        results=[]
        for cls in (Original,FleetMixedConcurrentDispatcher):
            world=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=6,seed=3)))
            fleet=cls(world);status=fleet.run()
            results.append((status,fleet.assignments,fleet.inbound_assignments,fleet.crossdock_assignments,
                fleet.repositions,fleet.paths,tuple((e.time,e.kind,e.entity,e.version) for e in fleet.runner.engine.processed),
                tuple((r,m.battery.remaining_wh) for r,m in sorted(world.clock.meters.items())),tuple(world.inventory_timeline.intervals)))
            self.assertIsNone(fleet._batch_outbound_occupied)
        self.assertEqual(results[0],results[1])
