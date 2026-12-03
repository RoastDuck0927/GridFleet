"""Verify inventory path evidence against an independent BFS."""
from collections import deque
import random
import unittest

from gridfleet.storage import _path
from test_fleet_mixed import MAP


def oracle(warehouse,start,goal,occupied):
    queue=deque([(start,(start,))]);seen={start}
    while queue:
        cell,path=queue.popleft()
        if cell==goal:return path
        for nxt in warehouse.neighbors(*cell):
            if nxt in seen or nxt in occupied:continue
            if nxt!=goal and warehouse.grid[nxt[0]][nxt[1]] not in "SA":continue
            seen.add(nxt);queue.append((nxt,path+(nxt,)))
    return None


class StoragePathTests(unittest.TestCase):
    def test_random_paths_preserve_bfs_order_and_occupancy(self):
        rng=random.Random(234)
        cells=[(r,c) for r,row in enumerate(MAP.grid) for c,kind in enumerate(row) if kind in "SA"]
        goals=cells+[(f.row,f.col) for f in MAP.facilities]
        for _ in range(160):
            start=rng.choice(goals);goal=rng.choice(goals)
            occupied=set(rng.sample(cells,rng.randrange(len(cells)+1)))
            self.assertEqual(_path(MAP,start,goal,occupied),oracle(MAP,start,goal,occupied))
