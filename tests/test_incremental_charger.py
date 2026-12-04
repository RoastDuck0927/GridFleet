"""Incremental return routing must agree with fresh D* under changing obstacles."""
from collections import OrderedDict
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

class IncrementalChargerTests(unittest.TestCase):
    def test_incremental_routes_and_static_obstacles_match_fresh_search(self):
        world=initialize(Scenario.create(default_map(),Workload((),(),()),ScenarioConfig(robot_count=2,seed=1)))
        fleet=FleetMixedConcurrentDispatcher(world);robot=fleet.robots[0];start=fleet._cell(robot,0)
        cells=[(r,c) for r in range(world.flow.map.rows) for c in range(world.flow.map.cols) if (r,c)!=start]
        rng=random.Random(771);cases=[set(rng.sample(cells,25)) for _ in range(100)]
        ref=[];fleet._batch_outbound_dynamic_planners=None;fleet._batch_outbound_anchor_paths=None
        with patch('gridfleet.fleet_initial_concurrent.for_task',wraps=for_task) as fresh:
            for blocked in cases:
                fleet._charge_path_cache.clear();ref.append(fleet._charger_route(robot,start,17,blocked))
            fresh_calls=fresh.call_count
        fleet._batch_outbound_dynamic_planners=OrderedDict();actual=[]
        with patch('gridfleet.fleet_initial_concurrent.for_task',wraps=for_task) as reused:
            for blocked in cases:
                fleet._charge_path_cache.clear();actual.append(fleet._charger_route(robot,start,17,blocked))
            reuse_calls=reused.call_count
        self.assertEqual(actual,ref);self.assertLess(reuse_calls,fresh_calls)
        self.assertLessEqual(len(fleet._batch_outbound_dynamic_planners),64)

    def test_real_mixed_run_matches_fresh_return_planners(self):
        class Fresh(FleetMixedConcurrentDispatcher):
            def _charger_route(self,robot,start,at,blocked,**kwargs):
                saved=getattr(self,'_batch_outbound_dynamic_planners',None);self._batch_outbound_dynamic_planners=None
                try:return super()._charger_route(robot,start,at,blocked,**kwargs)
                finally:self._batch_outbound_dynamic_planners=saved
        work=Workload((Inbound('a',0,'in1'),Inbound('b',0,'in2')),
            (Outbound('i',0,'out1'),Outbound('j',0,'out2'),Outbound('k',0,'out1'),Outbound('l',0,'out2'),
             Outbound('a',90,'out1'),Outbound('b',90,'out2')),('i','j','k','l'))
        for robots,seed in ((4,1),(6,3),(8,6)):
            outcomes=[]
            for cls in (Fresh,FleetMixedConcurrentDispatcher):
                world=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=robots,seed=seed)))
                fleet=cls(world);status=fleet.run()
                outcomes.append((status,fleet.assignments,fleet.inbound_assignments,fleet.crossdock_assignments,
                    fleet.repositions,fleet.paths,tuple((e.time,e.kind,e.entity,e.version) for e in fleet.runner.engine.processed),
                    tuple((r,m.battery.remaining_wh) for r,m in sorted(world.clock.meters.items())),
                    tuple(world.inventory_timeline.intervals)))
                self.assertIsNone(fleet._batch_outbound_dynamic_planners)
            self.assertEqual(outcomes[0],outcomes[1],(robots,seed))

    def test_inbound_preflight_cache_matches_uncached_real_runs(self):
        class Fresh(FleetMixedConcurrentDispatcher):
            def _charger_route(self,robot,start,at,blocked,**kwargs):
                anchor=getattr(self,"_batch_outbound_anchor_paths",None);dynamic=getattr(self,"_batch_outbound_dynamic_planners",None)
                self._batch_outbound_anchor_paths=None;self._batch_outbound_dynamic_planners=None
                try:return super()._charger_route(robot,start,at,blocked)
                finally:self._batch_outbound_anchor_paths=anchor;self._batch_outbound_dynamic_planners=dynamic
        work=Workload((Inbound('a',0,'in1'),Inbound('b',0,'in2')),
            (Outbound('i',0,'out1'),Outbound('j',0,'out2'),Outbound('k',0,'out1'),Outbound('l',0,'out2'),
             Outbound('a',90,'out1'),Outbound('b',90,'out2')),('i','j','k','l'))
        for robots,seed in ((4,1),(6,3),(8,6)):
            outcomes=[]
            for cls in (Fresh,FleetMixedConcurrentDispatcher):
                world=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=robots,seed=seed)))
                fleet=cls(world);status=fleet.run();world.flow.validate()
                outcomes.append((status,fleet.assignments,fleet.inbound_assignments,fleet.crossdock_assignments,
                    fleet.repositions,fleet.paths,tuple((e.time,e.kind,e.entity,e.version) for e in fleet.runner.engine.processed),
                    tuple((r,m.battery.remaining_wh) for r,m in sorted(world.clock.meters.items())),
                    tuple(world.inventory_timeline.intervals)))
                self.assertIsNone(fleet._batch_outbound_anchor_paths)
                self.assertIsNone(fleet._batch_outbound_dynamic_planners)
                self.assertIsNone(fleet._batch_outbound_occupied)
            self.assertEqual(outcomes[0],outcomes[1],(robots,seed))
