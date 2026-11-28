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
