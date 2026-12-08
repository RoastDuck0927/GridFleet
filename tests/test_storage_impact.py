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

class DynamicImpactTests(unittest.TestCase):
    def test_dynamic_score_matches_independent_flood_impact(self):
        from collections import deque
        from gridfleet.storage import InitialCargo,allocate_storage,DynamicWeights
        from test_storage import MAP
        weights=DynamicWeights(inbound=0,outbound=0,depth=0,blocking=1,traffic=0)
        result=allocate_storage(MAP,InitialCargo('new',10,'out'),'in',(),weights=weights)
        def flood(blocked):
            q=deque([(0,0)]);seen={(0,0)}
            while q:
                r,c=q.popleft()
                for nxt in ((r-1,c),(r+1,c),(r,c-1),(r,c+1)):
                    if 0<=nxt[0]<MAP.rows and 0<=nxt[1]<MAP.cols and nxt not in seen and nxt not in blocked and MAP.grid[nxt[0]][nxt[1]] in 'SA':
                        seen.add(nxt);q.append(nxt)
            return {p for p in seen if MAP.grid[p[0]][p[1]]=='S'}
        before=flood(set())-{result.cell};after=flood({result.cell})
        expected=len(before-after)/len(before) if before else 0
        self.assertEqual(result.score,expected)
        self.assertEqual(dict(result.score_breakdown)['blocking'],expected)

class DynamicPathOracleTests(unittest.TestCase):
    def test_generated_candidates_use_shortest_independent_paths(self):
        from collections import deque
        from gridfleet.storage import InitialCargo,Stock,allocate_storage,validate_temporal
        from test_storage import MAP
        def distance(start,goal,blocked):
            q=deque([(start,0)]);seen={start}
            while q:
                p,d=q.popleft()
                if p==goal:return d
                r,c=p
                for n in ((r-1,c),(r+1,c),(r,c-1),(r,c+1)):
                    if 0<=n[0]<MAP.rows and 0<=n[1]<MAP.cols and n not in seen and n not in blocked and (n==goal or MAP.grid[n[0]][n[1]] in 'SA'):
                        seen.add(n);q.append((n,d+1))
            return None
        for stocks in ((),(Stock('p',(1,2),5,'out'),),(Stock('p',(1,4),5,'out'),)):
            if not validate_temporal(MAP,stocks).valid:continue
            result=allocate_storage(MAP,InitialCargo('new',1,'out'),'in',stocks)
            if result.cell is None:continue
            self.assertEqual(len(result.inbound_path)-1,distance((0,0),result.cell,{s.cell for s in stocks}))
            expected=distance(result.cell,(1,5),set())/(MAP.rows*MAP.cols)
            self.assertAlmostEqual(dict(result.score_breakdown)['outbound'],expected)

class ScoreReuseTests(unittest.TestCase):
    def test_incremental_score_matches_full_recompute(self):
        import random
        from gridfleet.storage import InitialCargo,optimize_initial,InitialWeights
        from test_storage import MAP
        rng=random.Random(91)
        for _ in range(30):
            cargo=tuple(InitialCargo(str(i),rng.randrange(4),'out') for i in range(3))
            weights=InitialWeights(outbound=.3,depth=.2,blocking=.15,traffic=.1)
            traffic={(1,2):rng.random(),(1,3):rng.random(),(1,4):rng.random()}
            result=optimize_initial(MAP,cargo,beam_width=8,weights=weights,traffic_cost=traffic)
            parts=dict(result.score_breakdown)
            total=sum(getattr(weights,k)*v for k,v in parts.items())/sum((weights.outbound,weights.depth,weights.blocking,weights.traffic))
            self.assertAlmostEqual(result.score,total,places=12)

class StaticAdjacencyReuseTests(unittest.TestCase):
    def test_beam_matches_uncached_adjacency(self):
        from unittest.mock import patch
        from gridfleet.storage import InitialCargo,optimize_initial,_storage_impact
        from test_storage import MAP
        for releases in ((0,1,2),(2,2,0),(3,1,3)):
            cargo=tuple(InitialCargo(str(i),release,'out') for i,release in enumerate(releases))
            actual=optimize_initial(MAP,cargo,beam_width=8)
            def uncached(m,source,occupied,**kwargs):
                return _storage_impact(m,source,occupied)
            with patch('gridfleet.storage._storage_impact',side_effect=uncached):
                expected=optimize_initial(MAP,cargo,beam_width=8)
            self.assertEqual(actual,expected)

class TemporalAdjacencyReuseTests(unittest.TestCase):
    def test_full_temporal_evidence_matches_uncached_search(self):
        from unittest.mock import patch
        from gridfleet.storage import Stock,validate_temporal,_path
        from test_storage import MAP
        cases=((Stock('a',(1,2),0,'out'),Stock('b',(1,3),1,'out')),
               (Stock('a',(1,2),1,'out'),Stock('b',(1,3),1,'out')),
               (Stock('a',(1,2),None,None),Stock('b',(1,3),1,'out')))
        for stocks in cases:
            actual=validate_temporal(MAP,stocks)
            def uncached(m,start,destination,occupied,**kwargs):
                return _path(m,start,destination,occupied)
            with patch('gridfleet.storage._path',side_effect=uncached):
                expected=validate_temporal(MAP,stocks)
            self.assertEqual(actual,expected)
