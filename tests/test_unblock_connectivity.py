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
            for cargo in records.values():
                expected=sum(not reachable(other.cell,goals[other.outbound_port],occupied-{other.cell})
                             and reachable(other.cell,goals[other.outbound_port],occupied-{other.cell,cargo.cell})
                             for other in records.values() if other.cargo_id!=cargo.cargo_id)
                self.assertEqual(SerialInitialDispatcher._unblocks(None,flow,cargo),expected,(selected,cargo.cargo_id))
