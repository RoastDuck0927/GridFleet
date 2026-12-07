"""A negative optimistic reachability result must imply actual D* failure."""
import random
import unittest
from gridfleet.charger_reachability import some_idle_cannot_reach_charger
from gridfleet.dstar import for_task
from gridfleet.config import ScenarioConfig
from gridfleet.fleet_mixed_concurrent import FleetMixedConcurrentDispatcher
from gridfleet.initialize import initialize
from gridfleet.map import WarehouseMap
from gridfleet.scenario import Scenario
from gridfleet.workload import Inbound,Outbound,Workload
from test_fleet_mixed import MAP

class RelaxedChargerReachabilityTests(unittest.TestCase):
    def test_real_fleets_match_without_relaxed_filter(self):
        class Original(FleetMixedConcurrentDispatcher):
            def _some_idle_cannot_reach_charger(self,flow,cells,starts):return False
        work=Workload((Inbound('a',0,'in1'),Inbound('b',0,'in2')),
            (Outbound('i',0,'out1'),Outbound('j',0,'out2'),Outbound('k',0,'out1'),Outbound('l',0,'out2'),
             Outbound('a',90,'out1'),Outbound('b',90,'out2')),('i','j','k','l'))
        for robots,seed in ((4,1),(6,3),(8,6)):
            outcomes=[]
            for cls in (Original,FleetMixedConcurrentDispatcher):
                world=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=robots,seed=seed)))
                fleet=cls(world);status=fleet.run()
                outcomes.append((status,fleet.assignments,fleet.inbound_assignments,fleet.crossdock_assignments,
                    fleet.repositions,fleet.paths,tuple((e.time,e.kind,e.entity,e.version) for e in fleet.runner.engine.processed),
                    tuple((r,m.battery.remaining_wh) for r,m in sorted(world.clock.meters.items())),
                    tuple(world.inventory_timeline.intervals)))
            self.assertEqual(outcomes[0],outcomes[1],(robots,seed))

    def test_early_exit_matches_complete_flood_fill(self):
        from collections import deque
        rng=random.Random(612)
        cells=[(r,c) for r in range(MAP.rows) for c in range(MAP.cols)]
        goals={(f.row,f.col) for f in MAP.facilities if f.type=='CHARGING'}
        for _ in range(1000):
            starts=set(rng.sample(cells,rng.randrange(0,7)))
            blocked=set(rng.sample(cells,rng.randrange(0,len(cells)+1)))-starts
            reached=goals-blocked;queue=deque(reached)
            while queue:
                node=queue.popleft()
                for nxt in MAP.neighbors(*node):
                    if nxt not in reached and nxt not in blocked and MAP.grid[nxt[0]][nxt[1]]!='X':
                        reached.add(nxt);queue.append(nxt)
            self.assertEqual(some_idle_cannot_reach_charger(MAP,blocked,starts),not starts<=reached)

    def test_random_relaxed_rejections_are_actual_unreachable_routes(self):
        self._check_random_rejections(MAP)
        data=MAP.to_dict();rows=list(data['grid']);rows[2]=rows[2][:3]+'C'+rows[2][4:];data['grid']=rows
        data['facilities'].append({'id':'ch2','row':2,'col':3,'type':'CHARGING'})
        self._check_random_rejections(WarehouseMap.from_dict(data))

    def _check_random_rejections(self,warehouse):
        rng=random.Random(121)
        cells=[(r,c) for r in range(warehouse.rows) for c in range(warehouse.cols)]
        starts=[cell for cell in cells if warehouse.grid[cell[0]][cell[1]] in 'SA']
        stations=[f for f in warehouse.facilities if f.type=='CHARGING'];rejections=0
        for _ in range(1000):
            occupied=set(rng.sample(cells,rng.randrange(0,18)))
            robots=rng.sample(starts,3)
            if not some_idle_cannot_reach_charger(warehouse,occupied,robots):continue
            rejections+=1;unreachable=False
            for start in robots:
                blocked=occupied|set(rng.sample(cells,4));blocked.discard(start)
                routes=[]
                for station in stations:
                    goal=(station.row,station.col)
                    allowed=frozenset(f.id for f in warehouse.facilities if (f.row,f.col) in (start,goal))
                    planner=for_task(warehouse,start,goal,loaded=False,inventory=set(),allowed_facilities=allowed)
                    planner.update_blocked(add=blocked);routes.append(planner.path())
                if all(route is None for route in routes):unreachable=True;break
            self.assertTrue(unreachable,(occupied,robots))
        self.assertGreater(rejections,0)
