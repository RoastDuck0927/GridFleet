"""Batch path reuse must not replace any traffic or energy verification."""
from dataclasses import replace
import unittest
from unittest.mock import patch

from gridfleet.config import ScenarioConfig
from gridfleet.dstar import for_task
from gridfleet.fleet_mixed_concurrent import FleetMixedConcurrentDispatcher
from gridfleet.initialize import initialize
from gridfleet.scenario import Scenario
from gridfleet.workload import Inbound,Outbound,Workload
from gridfleet.world_transactions import WorldTransactions
from test_fleet_mixed import MAP

class PreflightPathCacheTests(unittest.TestCase):
    def test_exact_inputs_invalidation_and_exception_cleanup(self):
        work=Workload((),(),())
        world=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=1,seed=1)))
        tx=WorldTransactions(world.clock);base=dict(loaded=False,inventory=set(),allowed=frozenset(),extra_blocked=set())
        with patch("gridfleet.dstar.for_task",wraps=for_task) as calls:
            with tx.preflight_path_batch():
                first=tx._preflight_path(MAP,(2,0),(2,6),**base)
                self.assertEqual(tx._preflight_path(MAP,(2,0),(2,6),**base),first)
                self.assertEqual(calls.call_count,1)
                changed=dict(base,extra_blocked={(2,3)})
                rerouted=tx._preflight_path(MAP,(2,0),(2,6),**changed)
                self.assertNotEqual(rerouted,first);self.assertNotIn((2,3),rerouted)
                self.assertEqual(calls.call_count,1)
                changed=dict(base,inventory={(1,2)})
                tx._preflight_path(MAP,(2,0),(2,6),**changed)
                self.assertEqual(calls.call_count,2)
                mutable=replace(MAP,grid=list(MAP.grid))
                tx._preflight_path(mutable,(2,0),(2,6),**base)
                tx._preflight_path(mutable,(2,0),(2,6),**base)
                self.assertEqual(calls.call_count,4)
                with self.assertRaisesRegex(ValueError,"nested"):
                    with tx.preflight_path_batch():pass
            self.assertIsNone(tx._preflight_path_cache);self.assertIsNone(tx._preflight_planners)
            with self.assertRaisesRegex(RuntimeError,"injected"):
                with tx.preflight_path_batch():raise RuntimeError("injected")
            self.assertIsNone(tx._preflight_path_cache);self.assertIsNone(tx._preflight_planners)
            tx._preflight_path(MAP,(2,0),(2,6),**base)
            self.assertEqual(calls.call_count,5)

    def test_load_endpoint_and_pickup_exception_have_distinct_keys(self):
        world=initialize(Scenario.create(MAP,Workload((),(),()),ScenarioConfig(robot_count=1,seed=1)))
        tx=WorldTransactions(world.clock)
        with patch("gridfleet.dstar.for_task",wraps=for_task) as calls,tx.preflight_path_batch():
            base=dict(inventory={(1,2)},allowed=frozenset(),extra_blocked=set())
            tx._preflight_path(MAP,(1,2),(2,6),loaded=False,**base)
            tx._preflight_path(MAP,(1,2),(2,6),loaded=True,**base)
            tx._preflight_path(MAP,(1,2),(2,6),loaded=True,handling=(1,2),**base)
            tx._preflight_path(MAP,(1,2),(2,5),loaded=True,handling=(1,2),**base)
            self.assertEqual(calls.call_count,4)

    def test_batch_cache_is_bounded(self):
        world=initialize(Scenario.create(MAP,Workload((),(),()),ScenarioConfig(robot_count=1,seed=1)))
        tx=WorldTransactions(world.clock)
        cells=[(r,c) for r,row in enumerate(MAP.grid) for c,k in enumerate(row) if k in "SA"]
        with tx.preflight_path_batch():
            for i in range(513):
                start=cells[i//len(cells)];goal=cells[i%len(cells)]
                tx._preflight_path(MAP,start,goal,loaded=False,inventory=set(),allowed=frozenset(),extra_blocked=set())
            self.assertEqual(len(tx._preflight_path_cache),512)
        self.assertIsNone(tx._preflight_path_cache)

    def test_real_mixed_run_matches_uncached_navigation(self):
        original=WorldTransactions._preflight_path
        def without_cache(tx,*args,**kwargs):
            cache=tx._preflight_path_cache;tx._preflight_path_cache=None
            try:return original(tx,*args,**kwargs)
            finally:tx._preflight_path_cache=cache
        def run(disable):
            work=Workload((Inbound("a",0,"in1"),Inbound("b",0,"in2")),
                (Outbound("i",0,"out1"),Outbound("j",0,"out2"),Outbound("a",90,"out1"),Outbound("b",90,"out2")),("i","j"))
            world=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=4,seed=1)))
            fleet=FleetMixedConcurrentDispatcher(world)
            with patch("gridfleet.dstar.for_task",wraps=for_task) as calls:
                if disable:
                    with patch.object(WorldTransactions,"_preflight_path",without_cache):status=fleet.run()
                else:status=fleet.run()
                count=calls.call_count
            world.flow.validate()
            return (status,fleet.assignments,fleet.inbound_assignments,fleet.crossdock_assignments,
                    fleet.repositions,fleet.paths,fleet.workload_events.events,world.inventory_timeline.intervals,
                    tuple((c.cargo_id,c.state,c.departed_time) for c in world.flow.records.values()),
                    tuple((r,m.battery.remaining_wh) for r,m in sorted(world.clock.meters.items()))),count
        expected,uncached=run(True);actual,cached=run(False)
        self.assertEqual(actual,expected);self.assertEqual(actual[0],"COMPLETED")
        self.assertLess(cached,uncached)

    def test_additional_blockers_match_fresh_paths_and_validate_inputs(self):
        import random
        world=initialize(Scenario.create(MAP,Workload((),(),()),ScenarioConfig(robot_count=1,seed=1)))
        tx=WorldTransactions(world.clock);rng=random.Random(428)
        cells=[(r,c) for r,row in enumerate(MAP.grid) for c,k in enumerate(row) if k in 'SA']
        cases=[]
        for loaded in (False,True):
            for _ in range(50):
                start,goal=rng.sample(cells,2);inventory=set(rng.sample(cells,5)) if loaded else set()
                base=set(rng.sample(cells,2));extras=[set(rng.sample(cells,3)) for _ in range(5)]
                args=dict(loaded=loaded,inventory=inventory,allowed=frozenset(),handling=start if loaded else None)
                cases.append((start,goal,args,[base]+[base|extra for extra in extras]))
        expected=[]
        with patch('gridfleet.dstar.for_task',wraps=for_task) as fresh:
            for start,goal,args,blockers in cases:
                expected.append([tx._preflight_path(MAP,start,goal,extra_blocked=blocked,**args) for blocked in blockers])
            fresh_count=fresh.call_count
        actual=[]
        with patch('gridfleet.dstar.for_task',wraps=for_task) as reused,tx.preflight_path_batch():
            for start,goal,args,blockers in cases:
                actual.append([tx._preflight_path(MAP,start,goal,extra_blocked=blocked,**args) for blocked in blockers])
            self.assertLess(reused.call_count,fresh_count)
            self.assertLessEqual(len(tx._preflight_path_cache),512)
            with self.assertRaisesRegex(ValueError,'invalid cell'):
                tx._preflight_path(MAP,(2,0),(2,6),loaded=False,inventory=set(),allowed=frozenset(),extra_blocked={(-1,-1)})
            with self.assertRaisesRegex(ValueError,'invalid cell'):
                tx._preflight_path(MAP,(2,0),(2,6),loaded=False,inventory=set(),allowed=frozenset(),extra_blocked=iter([(-1,-1)]))
        self.assertEqual(actual,expected)

    def test_incremental_obstacle_changes_match_fresh_dstar(self):
        import random
        world=initialize(Scenario.create(MAP,Workload((),(),()),ScenarioConfig(robot_count=1,seed=1)))
        tx=WorldTransactions(world.clock);rng=random.Random(917)
        cells=[(r,c) for r,row in enumerate(MAP.grid) for c,k in enumerate(row) if k in 'SA']
        for loaded in (False,True):
            start,goal=(2,0),(2,6);inventory={(1,2),(3,2)} if loaded else set()
            cases=[set(rng.sample(cells,5)) for _ in range(120)]
            options=dict(loaded=loaded,inventory=inventory,allowed=frozenset(),handling=start if loaded else None)
            with patch('gridfleet.dstar.for_task',wraps=for_task) as fresh:
                expected=[tx._preflight_path(MAP,start,goal,extra_blocked=blocked,**options) for blocked in cases]
                fresh_count=fresh.call_count
            with patch('gridfleet.dstar.for_task',wraps=for_task) as reused,tx.preflight_path_batch():
                actual=[tx._preflight_path(MAP,start,goal,extra_blocked=blocked,**options) for blocked in cases]
                self.assertLess(reused.call_count,fresh_count);self.assertLessEqual(len(tx._preflight_planners),64)
            self.assertEqual(actual,expected)

    def test_cross_batch_reuse_requires_complete_key_and_clears_on_error(self):
        world=initialize(Scenario.create(MAP,Workload((),(),()),ScenarioConfig(robot_count=1,seed=1)))
        tx=WorldTransactions(world.clock);base=dict(loaded=True,inventory={(1,2)},allowed=frozenset(),handling=(1,2),extra_blocked=set())
        with patch('gridfleet.dstar.for_task',wraps=for_task) as calls:
            with tx.preflight_path_batch():first=tx._preflight_path(MAP,(1,2),(2,6),**base)
            self.assertEqual(calls.call_count,1)
            with tx.preflight_path_batch():self.assertEqual(tx._preflight_path(MAP,(1,2),(2,6),**base),first)
            self.assertEqual(calls.call_count,1)
            changed=dict(base,inventory={(1,2),(2,3)})
            with tx.preflight_path_batch():tx._preflight_path(MAP,(1,2),(2,6),**changed)
            self.assertEqual(calls.call_count,2)
            with self.assertRaisesRegex(RuntimeError,'injected'):
                with tx.preflight_path_batch():raise RuntimeError('injected')
            self.assertFalse(tx._preflight_reuse)
            with tx.preflight_path_batch():self.assertEqual(tx._preflight_path(MAP,(1,2),(2,6),**base),first)
            self.assertEqual(calls.call_count,3)
            self.assertLessEqual(len(tx._preflight_reuse),512)

    def test_cached_inventory_snapshots_are_shared_and_immutable(self):
        world=initialize(Scenario.create(MAP,Workload((),(),()),ScenarioConfig(robot_count=1,seed=1)))
        tx=WorldTransactions(world.clock);inventory={(1,2)}
        with tx.preflight_path_batch():
            tx._preflight_path(MAP,(2,0),(2,6),loaded=True,inventory=inventory,allowed=frozenset(),extra_blocked=set())
            first=next(iter(tx._preflight_path_cache))[4]
            tx._preflight_path(MAP,(2,1),(2,6),loaded=True,inventory=inventory,allowed=frozenset(),extra_blocked=set())
            self.assertIs(next(reversed(tx._preflight_path_cache))[4],first)
            inventory.add((3,2))
            tx._preflight_path(MAP,(2,0),(2,6),loaded=True,inventory=inventory,allowed=frozenset(),extra_blocked=set())
            second=next(reversed(tx._preflight_path_cache))[4]
            self.assertIsNot(first,second);self.assertEqual(first,frozenset({(1,2)}));self.assertEqual(second,frozenset(inventory))
