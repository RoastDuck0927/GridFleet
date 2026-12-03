"""Ensure cached empty return paths never cache dynamic energy or occupancy."""
import unittest
from unittest.mock import patch
from gridfleet.config import ScenarioConfig
from gridfleet.dstar import for_task
from gridfleet.fleet_mixed_concurrent import FleetMixedConcurrentDispatcher
from gridfleet.initialize import initialize
from gridfleet.scenario import Scenario
from gridfleet.workload import Inbound,Outbound,Workload
from test_fleet_mixed import MAP

class FleetChargerPathCacheTests(unittest.TestCase):
    def test_cache_key_includes_blockers_and_recomputes_timed_values(self):
        world=initialize(Scenario.create(MAP,Workload((),(),()),ScenarioConfig(robot_count=2,seed=1)))
        fleet=FleetMixedConcurrentDispatcher(world);robot=fleet.robots[0];start=fleet._cell(robot,0)
        blocked={fleet._cell(fleet.robots[1],0)};fleet._charge_path_cache.clear()
        with patch("gridfleet.fleet_initial_concurrent.for_task",wraps=for_task) as planner:
            first=fleet._charger_route(robot,start,0,blocked);self.assertEqual(planner.call_count,1)
            later=fleet._charger_route(robot,start,10,blocked);self.assertEqual(planner.call_count,1)
            self.assertIsNotNone(first);self.assertIsNotNone(later)
            self.assertEqual(first[1:],later[1:]);self.assertAlmostEqual(first[0],later[0])
            different=blocked|{first[2][1]}
            cached=fleet._charger_route(robot,start,10,different);self.assertEqual(planner.call_count,2)
            fleet._charge_path_cache.clear()
            fresh=fleet._charger_route(robot,start,10,different);self.assertEqual(planner.call_count,3)
            self.assertEqual(cached,fresh)
    def test_monotone_blockers_reuse_only_unchanged_shortest_route(self):
        world=initialize(Scenario.create(MAP,Workload((),(),()),ScenarioConfig(robot_count=2,seed=1)))
        fleet=FleetMixedConcurrentDispatcher(world);robot=fleet.robots[0];start=fleet._cell(robot,0)
        blocked={fleet._cell(fleet.robots[1],0)};fleet._charge_path_cache.clear()
        with patch("gridfleet.fleet_initial_concurrent.for_task",wraps=for_task) as planner:
            baseline=fleet._charger_route(robot,start,10,blocked);self.assertIsNotNone(baseline)
            extra=next((r,c) for r in range(MAP.rows) for c in range(MAP.cols)
                       if (r,c) not in blocked and (r,c) not in baseline[2])
            expanded=blocked|{extra};cached=fleet._charger_route(robot,start,10,expanded)
            self.assertEqual(planner.call_count,1)
            fleet._charge_path_cache.clear()
            fresh=fleet._charger_route(robot,start,10,expanded)
            self.assertEqual(planner.call_count,2);self.assertEqual(cached,fresh)
            fleet._charger_route(robot,start,10,blocked)
            self.assertEqual(planner.call_count,3)
            with self.assertRaises(ValueError):fleet._charger_route(robot,start,10,expanded|{(-1,0)})

    def test_replacing_map_invalidates_return_path_cache(self):
        from gridfleet.map import WarehouseMap
        world=initialize(Scenario.create(MAP,Workload((),(),()),ScenarioConfig(robot_count=2,seed=1)))
        fleet=FleetMixedConcurrentDispatcher(world);robot=fleet.robots[0];start=fleet._cell(robot,0)
        first=fleet._charger_route(robot,start,0,set());self.assertIsNotNone(first)
        original=world.clock.flow.map;replacement=None
        for cell in first[2][1:-1]:
            row,col=cell
            if original.grid[row][col] not in 'SA':continue
            data=original.to_dict();rows=list(data['grid']);rows[row]=rows[row][:col]+'X'+rows[row][col+1:];data['grid']=rows
            try:replacement=WarehouseMap.from_dict(data)
            except ValueError:continue
            break
        self.assertIsNotNone(replacement)
        world.clock.flow.map=replacement
        changed=fleet._charger_route(robot,start,0,set())
        self.assertIs(fleet._charge_cache_map,replacement)
        fleet._charge_path_cache.clear()
        self.assertEqual(changed,fleet._charger_route(robot,start,0,set()))
        self.assertNotEqual(changed,first)

    def test_real_mixed_run_matches_fresh_searches(self):
        work=Workload((Inbound("a",0,"in1"),Inbound("b",5,"in2")),
            (Outbound("i",0,"out1"),Outbound("j",30,"out2"),Outbound("a",80,"out1"),Outbound("b",90,"out2")),("i","j"))
        results=[]
        for use_cache in (True,False):
            world=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=3,seed=2)))
            fleet=FleetMixedConcurrentDispatcher(world)
            if not use_cache:
                actual=fleet._charger_route
                def fresh(*args,**kwargs):
                    fleet._charge_path_cache.clear();return actual(*args,**kwargs)
                fleet._charger_route=fresh
            self.assertEqual(fleet.run(),"COMPLETED")
            results.append((fleet.assignments,fleet.inbound_assignments,fleet.crossdock_assignments,fleet.repositions,
                fleet.paths,tuple((e.time,e.kind,e.entity,e.version) for e in fleet.runner.engine.processed),
                tuple((r,m.battery.remaining_wh) for r,m in sorted(world.clock.meters.items())),tuple(world.inventory_timeline.intervals)))
        self.assertEqual(results[0],results[1])
