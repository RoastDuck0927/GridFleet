import random
import unittest
from collections import deque
from gridfleet.dstar import DStarLite

def oracle(rows,cols,start,goal,blocked):
    if start in blocked or goal in blocked: return None
    q=deque([(start,0)]); seen={start}
    while q:
        (r,c),d=q.popleft()
        if (r,c)==goal:return d
        for cell in ((r-1,c),(r,c-1),(r,c+1),(r+1,c)):
            if 0<=cell[0]<rows and 0<=cell[1]<cols and cell not in blocked and cell not in seen:
                seen.add(cell);q.append((cell,d+1))
    return None

class DStarTests(unittest.TestCase):
    def test_neighbor_geometry_is_isolated_across_map_sizes(self):
        rng=random.Random(316)
        for _ in range(1000):
            rows,cols=rng.randrange(1,101),rng.randrange(1,101)
            cell=(rng.randrange(rows),rng.randrange(cols));r,c=cell
            planner=DStarLite(rows,cols,cell,cell)
            expected=tuple((a,b) for a,b in ((r-1,c),(r,c-1),(r,c+1),(r+1,c)) if 0<=a<rows and 0<=b<cols)
            self.assertEqual(tuple(planner._neighbors(cell)),expected)

    def assert_shortest(self,p,blocked):
        route=p.path(); expected=oracle(p.rows,p.cols,p.start,p.goal,blocked)
        self.assertEqual(None if route is None else len(route)-1,expected)
        if route:
            self.assertEqual((route[0],route[-1]),(p.start,p.goal))
            self.assertTrue(all(cell not in blocked for cell in route))
    def test_updates_and_moving_start(self):
        p=DStarLite(6,7,(0,0),(5,6)); blocked=set(); original_g=id(p.g)
        self.assert_shortest(p,blocked)
        for cell in [(2,1),(2,2),(2,3),(2,4),(2,5)]:
            blocked.add(cell);p.update_blocked(add=[cell]);self.assert_shortest(p,blocked)
        p.move_start((1,0)); self.assert_shortest(p,blocked)
        blocked.remove((2,3));p.update_blocked(remove=[(2,3)]);self.assert_shortest(p,blocked)
        self.assertEqual(id(p.g),original_g);self.assertEqual(p.edge_updates,6);self.assertGreater(p.km,0)
    def test_oracle_fixed_seed_updates(self):
        rng=random.Random(42)
        for _ in range(12):
            rows=5;cols=6;start=(0,0);goal=(4,5)
            blocked={cell for cell in ((r,c) for r in range(rows) for c in range(cols)) if cell not in (start,goal) and rng.random()<.25}
            p=DStarLite(rows,cols,start,goal,blocked); self.assert_shortest(p,blocked)
            for _ in range(8):
                cell=(rng.randrange(rows),rng.randrange(cols))
                if cell in (start,goal):continue
                if cell in blocked: blocked.remove(cell);p.update_blocked(remove=[cell])
                else: blocked.add(cell);p.update_blocked(add=[cell])
                self.assert_shortest(p,blocked)
    def test_randomized_dynamic_paths_preserve_shortest_distance(self):
        rng=random.Random(813)
        for _ in range(40):
            rows,cols=7,8;goal=(6,7);cells=[(r,c) for r in range(rows) for c in range(cols)]
            start=(0,0);blocked=set(rng.sample(cells,10))-{start,goal}
            planner=DStarLite(rows,cols,start,goal,blocked)
            for _ in range(3):
                self.assert_shortest(planner,blocked)
                changes=set(rng.sample(cells,3));add=changes-blocked-{start,goal};remove=changes & blocked
                planner.update_blocked(add=add,remove=remove);blocked.update(add);blocked.difference_update(remove)
                start=rng.choice([cell for cell in cells if cell not in blocked]);planner.move_start(start)

    def test_blocked_goal_and_start(self):
        p=DStarLite(2,2,(0,0),(1,1),{(1,1)})
        self.assertIsNone(p.path());p.update_blocked(remove=[(1,1)]);self.assert_shortest(p,set())
        p.update_blocked(add=[(0,0)]);self.assertIsNone(p.path())

class RandomStartTests(unittest.TestCase):
    def test_moving_start_and_obstacles_match_oracle(self):
        rng=random.Random(17)
        planner=DStarLite(7,8,(0,0),(6,7)); blocked=set()
        for _ in range(60):
            cell=(rng.randrange(7),rng.randrange(8))
            if cell != planner.goal and cell != planner.start:
                if cell in blocked:
                    blocked.remove(cell); planner.update_blocked(remove=[cell])
                else:
                    blocked.add(cell); planner.update_blocked(add=[cell])
            start=(rng.randrange(7),rng.randrange(8))
            planner.move_start(start)
            route=planner.path()
            distance=oracle(7,8,start,planner.goal,blocked)
            self.assertEqual(None if route is None else len(route)-1,distance)

class TaskNavigationTests(unittest.TestCase):
    def test_facility_endpoint_and_loaded_inventory(self):
        from gridfleet.dstar import for_task
        from test_storage import MAP
        inventory={(1,3)}
        empty=for_task(MAP,(1,1),(1,5),loaded=False,inventory=inventory,allowed_facilities=frozenset({'out'}))
        self.assertIsNotNone(empty.path())
        loaded=for_task(MAP,(1,1),(1,5),loaded=True,inventory=inventory,allowed_facilities=frozenset({'out'}))
        self.assertIsNone(loaded.path())
        with self.assertRaises(ValueError):
            for_task(MAP,(1,1),(1,5),loaded=True,inventory=inventory,allowed_facilities=frozenset({'in','out'}))
        with self.assertRaises(ValueError):
            for_task(MAP,(1,1),(1,5),loaded=True,inventory=inventory,handling_cargo_cell=(1,3))

class PreExpansionUpdatesTests(unittest.TestCase):
    def test_multiple_initial_updates_then_incremental_changes_match_bfs(self):
        rng=random.Random(202)
        for _ in range(40):
            planner=DStarLite(7,8,(0,0),(6,7));blocked=set()
            for _ in range(4):
                cells={(rng.randrange(7),rng.randrange(8)) for _ in range(6)}
                if rng.choice((True,False)):
                    planner.update_blocked(add=cells);blocked.update(cells)
                else:
                    planner.update_blocked(remove=cells);blocked.difference_update(cells)
            route=planner.path();distance=oracle(7,8,planner.start,planner.goal,blocked)
            self.assertEqual(None if route is None else len(route)-1,distance)
            cells={(rng.randrange(7),rng.randrange(8)) for _ in range(4)}
            planner.update_blocked(add=cells);blocked.update(cells)
            route=planner.path();distance=oracle(7,8,planner.start,planner.goal,blocked)
            self.assertEqual(None if route is None else len(route)-1,distance)

class NavigationMapValidationCacheTests(unittest.TestCase):
    def test_only_immutable_maps_reuse_validation(self):
        from dataclasses import replace
        from unittest.mock import patch
        from gridfleet.dstar import for_task,_validate_immutable_navigation_map
        from gridfleet.map import MapError,WarehouseMap
        from test_storage import MAP
        _validate_immutable_navigation_map.cache_clear()
        self.addCleanup(_validate_immutable_navigation_map.cache_clear)
        original=WarehouseMap.validate
        with patch.object(WarehouseMap,"validate",autospec=True,side_effect=original) as checks:
            for _ in range(3):
                self.assertIsNotNone(for_task(MAP,(1,1),(1,5),loaded=False,inventory=set(),allowed_facilities=frozenset({"out"})).path())
            self.assertEqual(checks.call_count,1)
            mutable=replace(MAP,grid=list(MAP.grid))
            self.assertIsNotNone(for_task(mutable,(1,1),(1,5),loaded=False,inventory=set(),allowed_facilities=frozenset({"out"})).path())
            mutable.grid[0]="X"+mutable.grid[0][1:]
            with self.assertRaises(MapError):
                for_task(mutable,(1,1),(1,5),loaded=False,inventory=set(),allowed_facilities=frozenset({"out"}))
            self.assertEqual(checks.call_count,3)

class NavigationObstacleCacheTests(unittest.TestCase):
    def test_static_cache_keeps_inventory_and_endpoint_exceptions_dynamic(self):
        from gridfleet.dstar import for_task,_static_task_obstacles
        from test_storage import MAP
        _static_task_obstacles.cache_clear();self.addCleanup(_static_task_obstacles.cache_clear)
        allowed=frozenset({"out"});inventory={(1,3)}
        empty=for_task(MAP,(1,2),(1,5),loaded=False,inventory=inventory,allowed_facilities=allowed)
        self.assertIsNotNone(empty.path())
        loaded=for_task(MAP,(1,2),(1,5),loaded=True,inventory=inventory,allowed_facilities=allowed)
        self.assertIsNone(loaded.path())
        self.assertGreaterEqual(_static_task_obstacles.cache_info().hits,1)
        cleared=for_task(MAP,(1,2),(1,5),loaded=True,inventory=set(),allowed_facilities=allowed)
        self.assertIsNotNone(cleared.path())
        source=(1,3)
        pickup=for_task(MAP,source,(1,5),loaded=True,inventory={source},allowed_facilities=allowed,handling_cargo_cell=source)
        self.assertIsNotNone(pickup.path())
        no_exception=for_task(MAP,source,(1,5),loaded=True,inventory={source},allowed_facilities=allowed)
        self.assertIsNone(no_exception.path())
