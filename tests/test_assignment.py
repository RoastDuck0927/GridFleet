import unittest
from gridfleet.assignment import Task, FeasibleEdge as E, hungarian, nearest

class AssignmentTests(unittest.TestCase):
    def test_cardinality_before_priority(self):
        robots=('r1','r2'); tasks=(Task('a',10000),Task('b',1))
        edges=(E('r1','a',1),E('r1','b',1),E('r2','a',100))
        self.assertEqual(hungarian(robots,tasks,edges),(('r1','b'),('r2','a')))
    def test_priority_before_time_and_infeasible_unmatched(self):
        robots=('r1','r2');tasks=(Task('low',10),Task('high',11),Task('never',10000))
        edges=(E('r1','low',0),E('r1','high',100))
        self.assertEqual(hungarian(robots,tasks,edges),(('r1','high'),))
        self.assertEqual(nearest(robots,tasks,edges),(('r1','high'),))
    def test_cost_breaks_equal_priority(self):
        tasks=(Task('a',100),Task('b',100))
        edges=(E('r1','a',9),E('r1','b',1),E('r2','a',1),E('r2','b',9))
        self.assertEqual(hungarian(('r1','r2'),tasks,edges),(('r1','b'),('r2','a')))
    def test_invalid_edges_are_rejected(self):
        with self.assertRaises(ValueError): hungarian(('r',),(Task('a',1),),(E('r','x',1),))
        with self.assertRaises(ValueError): nearest(('r',),(Task('a',1),),(E('r','a',float('nan')),))

class AssignmentOracleTests(unittest.TestCase):
    def test_exhaustive_small_matchings(self):
        import itertools, random
        rng=random.Random(19)
        robots=('r0','r1','r2');task_ids=('a','b','c')
        for _ in range(60):
            tasks=tuple(Task(x,rng.randrange(6)) for x in task_ids)
            priorities={t.id:t.priority for t in tasks}
            edges=tuple(E(r,t,rng.randrange(10)) for r in robots for t in task_ids if rng.random()<.6)
            costs={(e.robot,e.task):e.estimated_seconds for e in edges}
            result=hungarian(robots,tasks,edges)
            actual=(len(result),sum(priorities[t] for r,t in result),-sum(costs[(r,t)] for r,t in result))
            possible=[]
            for choices in itertools.product((None,)+task_ids, repeat=3):
                selected=[(r,t) for r,t in zip(robots,choices) if t is not None]
                if len({t for _,t in selected})!=len(selected) or any(x not in costs for x in selected):continue
                possible.append((len(selected),sum(priorities[t] for _,t in selected),-sum(costs[x] for x in selected)))
            self.assertEqual(actual,max(possible))
