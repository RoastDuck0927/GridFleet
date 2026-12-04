"""Empty-approach pruning agrees with real D* and never blocks pallets."""
import random
from types import SimpleNamespace
import unittest
from gridfleet.dstar import for_task
from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
from gridfleet.map import WarehouseMap
from test_fleet_mixed import MAP

class EmptyApproachTests(unittest.TestCase):
    def test_random_protection_and_facility_starts_match_real_dstar(self):
        self._check_map(MAP)
        data=MAP.to_dict();rows=list(data['grid']);rows[2]=rows[2][:2]+'X'+rows[2][3:];data['grid']=rows
        self._check_map(WarehouseMap.from_dict(data))

    def _check_map(self,m):
        rng=random.Random(908)
        cells=[(r,c) for r in range(m.rows) for c in range(m.cols)]
        targets=[cell for cell in cells if m.grid[cell[0]][cell[1]]=='S']
        robots=('r1','r2','r3')
        for _ in range(150):
            positions={robot:rng.choice([cell for cell in cells if m.grid[cell[0]][cell[1]]!='X']) for robot in robots}
            protected={robot:(set(rng.sample(cells,rng.randrange(0,9))),0) for robot in robots}
            fleet=object.__new__(FleetInitialConcurrentDispatcher);fleet.protected=protected
            fleet._position_cell=lambda robot,at:positions[robot]
            components=fleet._outbound_empty_components(SimpleNamespace(map=m),{'out1':robots},0)
            for robot in robots:
                start=positions[robot]
                avoid=set().union(*(entry[0] for other,entry in protected.items() if other!=robot))
                for goal in targets:
                    allowed=frozenset(f.id for f in m.facilities if (f.row,f.col) in (start,goal))
                    planner=for_task(m,start,goal,loaded=False,inventory=set(targets),allowed_facilities=allowed)
                    planner.update_blocked(add=avoid)
                    self.assertEqual(goal in components[robot],planner.path() is not None,(start,goal,avoid))
