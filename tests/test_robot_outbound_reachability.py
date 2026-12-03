"""Protected-route connectivity filtering must agree with actual loaded D*."""
import random
from types import SimpleNamespace
import unittest

from gridfleet.dstar import for_task
from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
from test_fleet_mixed import MAP

class RobotOutboundReachabilityTests(unittest.TestCase):
    def test_random_inventory_and_protected_cells_match_dstar(self):
        rng=random.Random(604);m=MAP
        cells=[(r,c) for r,row in enumerate(m.grid) for c,k in enumerate(row) if k=="S"]
        all_cells=[(r,c) for r in range(m.rows) for c in range(m.cols)]
        exits={f.id:(f.row,f.col) for f in m.facilities if f.type=="OUTBOUND"}
        robots=("r1","r2","r3")
        for _ in range(120):
            selected=rng.sample(cells,rng.randrange(1,len(cells)+1))
            records=[SimpleNamespace(cargo_id=str(i),cell=cell,outbound_port=rng.choice(tuple(exits)),state="STORED")
                     for i,cell in enumerate(selected)]
            flow=SimpleNamespace(map=m,inventory={item.cell:item.cargo_id for item in records})
            fleet=object.__new__(FleetInitialConcurrentDispatcher)
            fleet.protected={r:(set(rng.sample(all_cells,rng.randrange(0,8))),0) for r in robots}
            components=fleet._outbound_robot_reachability(flow,{port:robots for port in exits})
            for cargo in records:
                for robot in robots:
                    avoid=set().union(*(entry[0] for other,entry in fleet.protected.items() if other!=robot))
                    planner=for_task(m,cargo.cell,exits[cargo.outbound_port],loaded=True,
                        inventory=set(flow.inventory),allowed_facilities=frozenset({cargo.outbound_port}),
                        handling_cargo_cell=cargo.cell)
                    planner.update_blocked(add=avoid)
                    self.assertEqual(fleet._robot_outbound_reachable(flow,cargo,robot,components),
                                     planner.path() is not None,(cargo.cargo_id,robot,avoid))
