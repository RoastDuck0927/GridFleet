"""Charger anchors reuse proven paths without relaxing any safety checks."""
import random
import unittest
from unittest.mock import patch

from gridfleet.config import ScenarioConfig
from gridfleet.dstar import for_task
from gridfleet.fleet_mixed_concurrent import FleetMixedConcurrentDispatcher
from gridfleet.initialize import initialize
from gridfleet.map import default_map
from gridfleet.scenario import Scenario
from gridfleet.workload import Inbound,Outbound,Workload
from test_fleet_mixed import MAP

class AnchorTests(unittest.TestCase):
    def test_real_mixed_runs_match_without_batch_anchors(self):
        class Original(FleetMixedConcurrentDispatcher):
            def _charger_route(self,robot,start,at,blocked,**kwargs):
                return super()._charger_route(robot,start,at,blocked)
        work=Workload((Inbound('a',0,'in1'),Inbound('b',0,'in2')),
            (Outbound('i',0,'out1'),Outbound('j',0,'out2'),Outbound('k',0,'out1'),Outbound('l',0,'out2'),
             Outbound('a',90,'out1'),Outbound('b',90,'out2')),('i','j','k','l'))
        for robots,seed in ((4,1),(6,3),(8,6)):
            results=[]
            for cls in (Original,FleetMixedConcurrentDispatcher):
                world=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=robots,seed=seed)))
                fleet=cls(world);status=fleet.run()
                results.append((status,fleet.assignments,fleet.inbound_assignments,fleet.crossdock_assignments,
                    fleet.repositions,fleet.paths,tuple((e.time,e.kind,e.entity,e.version) for e in fleet.runner.engine.processed),
                    tuple((r,m.battery.remaining_wh) for r,m in sorted(world.clock.meters.items())),
                    tuple(world.inventory_timeline.intervals)))
            self.assertEqual(results[0],results[1],(robots,seed))

    def test_random_changed_obstacles_match_fresh_search(self):
        world=initialize(Scenario.create(default_map(),Workload((),(),()),ScenarioConfig(robot_count=2,seed=1)))
        fleet=FleetMixedConcurrentDispatcher(world);robot=fleet.robots[0];start=fleet._cell(robot,0)
        rng=random.Random(42)
        cells=[(r,c) for r,row in enumerate(world.flow.map.grid) for c,value in enumerate(row)
               if value in 'SA' and (r,c)!=start]
        baseline=set(rng.sample(cells,4));cases=[baseline|set(rng.sample(cells,12)) for _ in range(80)]
        # Include unchanged paths and invalidated paths, and invalidate the small global LRU
        # between requests to isolate the batch anchors from existing reuse.
        reference=[];fleet._batch_outbound_anchor_paths=None
        with patch('gridfleet.fleet_initial_concurrent.for_task',wraps=for_task) as fresh:
            for blocked in cases:
                fleet._charge_path_cache.clear();reference.append(fleet._charger_route(robot,start,17,blocked))
            fresh_calls=fresh.call_count
        fleet._batch_outbound_anchor_paths={};actual=[]
        with patch('gridfleet.fleet_initial_concurrent.for_task',wraps=for_task) as cached:
            for blocked in cases:
                fleet._charge_path_cache.clear()
                actual.append(fleet._charger_route(robot,start,17,blocked,anchor_blocked=baseline))
            cached_calls=cached.call_count
        self.assertEqual(reference,actual);self.assertLess(cached_calls,fresh_calls)
        with self.assertRaises(ValueError):
            fleet._charge_path_cache.clear()
            fleet._charger_route(robot,start,17,baseline,anchor_blocked=baseline|{(-1,-1)})
