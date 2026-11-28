import random
import unittest
from collections import deque
from gridfleet.map import WarehouseMap,MapError
from gridfleet.storage import _storage_impact

class ImpactOracleTests(unittest.TestCase):
    def test_lowlink_against_independent_floods(self):
        rng=random.Random(7);tested=0
        for _ in range(80):
            grid=[[('S' if rng.random()<.55 else 'A' if rng.random()<.8 else 'X') for c in range(7)] for r in range(5)]
            grid[0][0]='I';grid[0][6]='O';grid[4][0]='C'
            data={'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,'grid':[''.join(row) for row in grid],
              'facilities':[{'id':'i','row':0,'col':0,'type':'INBOUND'}, {'id':'o','row':0,'col':6,'type':'OUTBOUND'},
                            {'id':'c','row':4,'col':0,'type':'CHARGING'}]}
            try:m=WarehouseMap.from_dict(data)
            except MapError:continue
            cells=[(r,c) for r in range(5) for c in range(7) if grid[r][c]=='S']
            occupied=set(rng.sample(cells,min(3,len(cells))))
            def flood(blocked):
                seen={(0,0)};q=deque([(0,0)])
                while q:
                    r,c=q.popleft()
                    for n in ((r-1,c),(r+1,c),(r,c-1),(r,c+1)):
                        if 0<=n[0]<5 and 0<=n[1]<7 and n not in seen and n not in blocked and grid[n[0]][n[1]] in 'SA':
                            seen.add(n);q.append(n)
                return {n for n in seen if grid[n[0]][n[1]]=='S'}
            reachable,loss=_storage_impact(m,(0,0),occupied)
            self.assertEqual(reachable,flood(occupied))
            for cell in cells:
                if cell in occupied:continue
                expected=len((reachable-{cell})-flood(occupied|{cell}))
                self.assertEqual(loss.get(cell,0),expected,(data,occupied,cell))
            tested+=1
        self.assertGreater(tested,10)

class ZeroDemandTests(unittest.TestCase):
    def test_zero_weight_port_does_not_require_summary(self):
        from gridfleet.map import WarehouseMap
        from gridfleet.storage import InitialCargo,optimize_initial
        m=WarehouseMap.from_dict({'schemaVersion':1,'rows':3,'cols':6,'cellSizeMeters':1,
          'grid':['IAAAIO','ASSSSA','AACAAA'],
          'facilities':[{'id':'i1','row':0,'col':0,'type':'INBOUND'}, {'id':'i2','row':0,'col':4,'type':'INBOUND'},
                        {'id':'o','row':0,'col':5,'type':'OUTBOUND'}, {'id':'c','row':2,'col':2,'type':'CHARGING'}]})
        result=optimize_initial(m,(InitialCargo('a',1,'o'),),future_inbound_demand={'i1':1,'i2':0})
        self.assertEqual(len(result.stocks),1)

class OptimizedScoreTests(unittest.TestCase):
    def test_returned_score_matches_independent_full_flood_breakdown(self):
        from gridfleet.storage import InitialCargo,optimize_initial,InitialWeights
        from test_storage import MAP
        weights=InitialWeights(outbound=.3,depth=.2,blocking=.15,traffic=.1)
        result=optimize_initial(MAP,(InitialCargo('a',1,'out'),InitialCargo('b',3,'out')),beam_width=8,weights=weights)
        parts=dict(result.score_breakdown)
        expected=sum(getattr(weights,k)*v for k,v in parts.items()) / sum((weights.outbound,weights.depth,weights.blocking,weights.traffic))
        self.assertAlmostEqual(result.score,expected)
