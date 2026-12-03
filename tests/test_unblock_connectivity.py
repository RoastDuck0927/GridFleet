"""Compare multi-pallet unlock scoring against independent per-pallet BFS."""
from collections import deque
import random
from types import SimpleNamespace
import unittest
from gridfleet.serial_initial_dispatch import SerialInitialDispatcher
import test_fleet_mixed

class UnblockConnectivityTests(unittest.TestCase):
    def test_generated_inventories_match_independent_per_pallet_search(self):
        m=test_fleet_mixed.MAP;randomizer=random.Random(94)
        cells=[(r,c) for r,row in enumerate(m.grid) for c,k in enumerate(row) if k=="S"]
        goals={f.id:(f.row,f.col) for f in m.facilities if f.type=="OUTBOUND"}
        def reachable(start,goal,blocked):
            seen={start};q=deque([start])
            while q:
                r,c=q.popleft()
                if (r,c)==goal:return True
                for x,y in ((r-1,c),(r+1,c),(r,c-1),(r,c+1)):
                    if 0<=x<m.rows and 0<=y<m.cols and (x,y) not in seen and (x,y) not in blocked and ((x,y)==goal or m.grid[x][y] in "SA"):
                        seen.add((x,y));q.append((x,y))
            return False
        for _ in range(80):
            selected=randomizer.sample(cells,randomizer.randrange(1,len(cells)+1))
            records={f"c{i}":SimpleNamespace(cargo_id=f"c{i}",cell=cell,state="STORED",outbound_port=randomizer.choice(tuple(goals))) for i,cell in enumerate(selected)}
            flow=SimpleNamespace(map=m,inventory={c.cell:c.cargo_id for c in records.values()},records=records)
            occupied=set(selected)
            before=SerialInitialDispatcher._outbound_components(flow,set(flow.inventory),set(goals))
            for cargo in records.values():
                expected=sum(not reachable(other.cell,goals[other.outbound_port],occupied-{other.cell})
                             and reachable(other.cell,goals[other.outbound_port],occupied-{other.cell,cargo.cell})
                             for other in records.values() if other.cargo_id!=cargo.cargo_id)
                self.assertEqual(SerialInitialDispatcher._unblocks(None,flow,cargo),expected,(selected,cargo.cargo_id))
                self.assertEqual(SerialInitialDispatcher._unblocks(None,flow,cargo,before=before),expected,(selected,cargo.cargo_id))

    def test_outbound_prefilter_matches_real_dstar_loaded_reachability(self):
        from gridfleet.dstar import for_task
        m=test_fleet_mixed.MAP;randomizer=random.Random(19)
        cells=[(r,c) for r,row in enumerate(m.grid) for c,k in enumerate(row) if k=="S"]
        goals={f.id:(f.row,f.col) for f in m.facilities if f.type=="OUTBOUND"}
        for _ in range(50):
            selected=randomizer.sample(cells,randomizer.randrange(1,len(cells)+1))
            records=[SimpleNamespace(cargo_id=str(i),cell=cell,outbound_port=randomizer.choice(tuple(goals)),state="STORED") for i,cell in enumerate(selected)]
            flow=SimpleNamespace(map=m,inventory={x.cell:x.cargo_id for x in records})
            components=SerialInitialDispatcher._outbound_components(flow,set(flow.inventory),set(goals))
            for item in records:
                planner=for_task(m,item.cell,goals[item.outbound_port],loaded=True,inventory=set(flow.inventory),
                    allowed_facilities=frozenset({item.outbound_port}),handling_cargo_cell=item.cell)
                self.assertEqual(SerialInitialDispatcher._static_outbound_reachable(flow,item,components),planner.path() is not None)

    def test_real_blocked_corridor_matches_unfiltered_fleet(self):
        from contextlib import nullcontext
        from unittest.mock import patch
        from gridfleet.config import ScenarioConfig
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.workload import Outbound,Workload
        from test_storage import MAP as corridor
        from test_ranked_prefix_dispatch import NeverSaturates
        def run(filtered):
            work=Workload((),tuple(Outbound(x,0,"out") for x in ("a","b","c")),("a","b","c"))
            world=initialize(Scenario.create(corridor,work,ScenarioConfig(robot_count=1,seed=1)))
            fleet=FleetInitialConcurrentDispatcher(world)
            disabled=patch.object(SerialInitialDispatcher,"_static_outbound_reachable",return_value=True) if not filtered else nullcontext()
            # Isolate this prefilter from the separate per-robot connectivity
            # prefilter and ranked-prefix shortcut.
            with patch.object(fleet,"_offer",wraps=fleet._offer) as calls,disabled,patch("gridfleet.fleet_initial_concurrent.SaturatingPrefix",NeverSaturates),patch.object(fleet,"_outbound_robot_reachability",return_value=None):
                status=fleet.run();count=calls.call_count
            return (status,fleet.assignments,fleet.paths,fleet.workload_events.events,
                    tuple((c.cargo_id,c.state,c.departed_time) for c in world.flow.records.values()),
                    tuple((r,m.battery.remaining_wh) for r,m in sorted(world.clock.meters.items()))),count
        reference,unfiltered=run(False);actual,filtered=run(True)
        self.assertEqual(actual,reference);self.assertEqual(actual[0],"COMPLETED")
        self.assertLess(filtered,unfiltered)
