import itertools
import unittest
from collections import deque
from gridfleet.storage import Stock, validate_temporal
from test_storage import MAP


def oracle(stocks):
    # Independent exhaustive ordering and graph search for the small corridor.
    for ordering in itertools.permutations(stocks):
        if any(a.release_time>b.release_time for a,b in zip(ordering,ordering[1:])):
            continue
        occupied={s.cell for s in stocks}
        for cargo in ordering:
            occupied.remove(cargo.cell)
            queue=deque([cargo.cell]);visited={cargo.cell}
            while queue:
                r,c=queue.popleft()
                if (r,c)==(1,5):break
                for n in ((r-1,c),(r+1,c),(r,c-1),(r,c+1)):
                    if not (0<=n[0]<3 and 0<=n[1]<6) or n in occupied or n in visited:
                        continue
                    if n!=(1,5) and MAP.grid[n[0]][n[1]] not in 'SA':continue
                    visited.add(n);queue.append(n)
            if (1,5) not in visited:break
        else:return True
    return False

class StorageOracleTests(unittest.TestCase):
    def test_all_three_cargo_corridor_release_combinations(self):
        cells=((1,2),(1,3),(1,4))
        for order in itertools.permutations(cells):
            for times in itertools.product((1,2,3),repeat=3):
                stocks=tuple(Stock(str(i),order[i],times[i],'out') for i in range(3))
                self.assertEqual(validate_temporal(MAP,stocks).valid,oracle(stocks),(order,times))

class InitialOptimizationOracleTests(unittest.TestCase):
    def test_small_layout_matches_exhaustive_outbound_distance(self):
        from gridfleet.storage import InitialCargo,InitialWeights,optimize_initial
        cargos=(InitialCargo('early',1,'out'),InitialCargo('late',10,'out'))
        weights=InitialWeights(outbound=1,depth=0,blocking=0,traffic=0)
        result=optimize_initial(MAP,cargos,beam_width=10,weights=weights)
        scores=[]
        for a,b in itertools.permutations(((1,2),(1,3),(1,4)),2):
            stocks=(Stock('early',a,1,'out'),Stock('late',b,10,'out'))
            if not oracle(stocks):continue
            # The corridor has a unique outbound route once the earlier cargo
            # has departed, making this an independent analytical distance.
            scores.append(((5-a[1])+(5-b[1]))/(2*MAP.rows*MAP.cols))
        self.assertAlmostEqual(result.score,min(scores))
        self.assertGreater(result.explored_candidates,1)

class InitialEvidenceTests(unittest.TestCase):
    def test_reused_evidence_remains_valid_for_equal_and_unequal_times(self):
        import random
        from gridfleet.storage import InitialCargo,optimize_initial
        rng=random.Random(71)
        for _ in range(40):
            cargos=tuple(InitialCargo(str(i),rng.randrange(3),'out') for i in range(3))
            result=optimize_initial(MAP,cargos,beam_width=8)
            self.assertTrue(validate_temporal(MAP,result.stocks).valid)
            stocks={x.cargo_id:x for x in result.stocks};occupied={x.cell for x in result.stocks}
            self.assertEqual(len(result.evidence),3)
            self.assertEqual([x.release_time for x in result.evidence],sorted(x.release_time for x in result.evidence))
            for item in result.evidence:
                stock=stocks.pop(item.cargo_id);occupied.remove(stock.cell)
                self.assertEqual(item.path[0],stock.cell);self.assertEqual(item.path[-1],(1,5))
                self.assertTrue(all(cell not in occupied for cell in item.path))
                self.assertTrue(all(abs(a[0]-b[0])+abs(a[1]-b[1])==1 for a,b in zip(item.path,item.path[1:])))
            self.assertFalse(stocks)

class InitialBlockingOracleTests(unittest.TestCase):
    def test_weighted_blocking_matches_exhaustive_independent_floods(self):
        from gridfleet.map import WarehouseMap
        from gridfleet.storage import InitialCargo,InitialWeights,optimize_initial
        m=WarehouseMap.from_dict({"schemaVersion":1,"rows":3,"cols":6,"cellSizeMeters":1,
          "grid":["IAAAIO","ASSSSA","AACAAA"],"facilities":[
            {"id":"i1","row":0,"col":0,"type":"INBOUND"},{"id":"i2","row":0,"col":4,"type":"INBOUND"},
            {"id":"o","row":0,"col":5,"type":"OUTBOUND"},{"id":"c","row":2,"col":2,"type":"CHARGING"}]})
        cells=tuple((1,c) for c in range(1,5));ports={"i1":(0,0),"i2":(0,4)}
        def flood(start,blocked):
            seen={start};q=deque([start])
            while q:
                r,c=q.popleft()
                for x,y in ((r-1,c),(r+1,c),(r,c-1),(r,c+1)):
                    if 0<=x<m.rows and 0<=y<m.cols and (x,y) not in seen and (x,y) not in blocked and m.grid[x][y] in "SA":
                        seen.add((x,y));q.append((x,y))
            return seen & set(cells)
        base={p:flood(pos,set()) for p,pos in ports.items()}
        for release in ((1,3),(2,2)):
            for demand in ({"i1":1,"i2":3},{"i1":1,"i2":0}):
                with self.subTest(release=release,demand=demand):
                    cargo=(InitialCargo("a",release[0],"o"),InitialCargo("b",release[1],"o"))
                    result=optimize_initial(m,cargo,beam_width=20,weights=InitialWeights(outbound=0,depth=0,blocking=1,traffic=0),future_inbound_demand=demand)
                    scores=[]
                    for a,b in itertools.permutations(cells,2):
                        stocks=(Stock("a",a,release[0],"o"),Stock("b",b,release[1],"o"))
                        if not validate_temporal(m,stocks).valid:continue
                        occupied={a,b};score=0
                        for port,amount in demand.items():
                            available=base[port]-occupied
                            if amount and available:
                                score+=amount/sum(demand.values())*len(available-flood(ports[port],occupied))/len(available)
                        scores.append(score)
                    self.assertTrue(scores)
                    self.assertAlmostEqual(result.score,min(scores),places=12)
                    self.assertTrue(validate_temporal(m,result.stocks).valid)

class TemporalLazySearchTests(unittest.TestCase):
    def test_many_equal_releases_find_real_paths_with_bounded_states(self):
        from gridfleet.map import WarehouseMap
        width=60
        m=WarehouseMap.from_dict({"schemaVersion":1,"rows":3,"cols":width,"cellSizeMeters":1,
          "grid":["I"+"A"*(width-2)+"O","A"+"S"*(width-2)+"A","C"+"A"*(width-1)],
          "facilities":[{"id":"i","row":0,"col":0,"type":"INBOUND"},
                        {"id":"o","row":0,"col":width-1,"type":"OUTBOUND"},
                        {"id":"c","row":2,"col":0,"type":"CHARGING"}]})
        stocks=tuple(Stock(f"cargo-{i:02}",(1,i+1),1,"o") for i in range(50))
        limited=validate_temporal(m,stocks,max_states=50)
        self.assertFalse(limited.valid);self.assertEqual(limited.reason,"search limit reached")
        result=validate_temporal(m,stocks,max_states=51)
        self.assertTrue(result.valid);self.assertEqual(result.explored,51);self.assertEqual(len(result.evidence),50)
        occupied={s.cell for s in stocks};by_id={s.cargo_id:s for s in stocks}
        for removal in result.evidence:
            stock=by_id[removal.cargo_id];occupied.remove(stock.cell)
            self.assertEqual(removal.path[0],stock.cell);self.assertEqual(removal.path[-1],(0,width-1))
            self.assertTrue(all(cell not in occupied for cell in removal.path))

    def test_exhausted_branch_at_state_limit_is_not_reported_as_pending(self):
        stocks=(Stock("0",(1,2),1,"out"),Stock("1",(1,3),2,"out"),Stock("2",(1,4),1,"out"))
        result=validate_temporal(MAP,stocks,max_states=2)
        self.assertFalse(result.valid);self.assertEqual(result.explored,2)
        self.assertEqual(result.reason,"no release-ordered path found by validator")
