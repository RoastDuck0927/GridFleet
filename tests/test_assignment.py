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

class FairAssignmentTests(unittest.TestCase):
    def test_old_task_outranks_new_high_priority_after_threshold(self):
        from gridfleet.assignment import WaitingTask,fair_hungarian
        tasks=(WaitingTask('old',0,301),WaitingTask('new',10000,1))
        edges=(E('r','old',100),E('r','new',1))
        self.assertEqual(fair_hungarian(('r',),tasks,edges),(('r','old'),))
    def test_fairness_does_not_reduce_matching_cardinality(self):
        from gridfleet.assignment import WaitingTask,fair_hungarian
        tasks=(WaitingTask('old',0,301),WaitingTask('other',100,1))
        edges=(E('r1','old',1),E('r1','other',1),E('r2','old',9))
        self.assertEqual(fair_hungarian(('r1','r2'),tasks,edges),(('r1','other'),('r2','old')))
    def test_infeasible_old_task_does_not_block_others(self):
        from gridfleet.assignment import WaitingTask,fair_hungarian
        tasks=(WaitingTask('old',0,9999),WaitingTask('new',100,0))
        self.assertEqual(fair_hungarian(('r',),tasks,(E('r','new',1),)),(('r','new'),))

class FairAssignmentOracleTests(unittest.TestCase):
    def test_exhaustive_task_ranking_and_cost(self):
        import itertools,random
        from gridfleet.assignment import WaitingTask,fair_hungarian
        rng=random.Random(83);robots=('r0','r1','r2');ids=('a','b','c','d')
        for _ in range(50):
            tasks=tuple(WaitingTask(x,rng.randrange(8),rng.randrange(600)) for x in ids)
            ranked=sorted(tasks,key=lambda t:(0 if t.wait_seconds>=300 else 1,
                -t.wait_seconds if t.wait_seconds>=300 else 0,-t.priority,t.id))
            edges=tuple(E(r,t,rng.randrange(10)) for r in robots for t in ids if rng.random()<.55)
            costs={(e.robot,e.task):e.estimated_seconds for e in edges}
            def score(pairs):
                chosen={t for _,t in pairs}
                return (len(pairs),tuple(int(t.id in chosen) for t in ranked),-sum(costs[x] for x in pairs))
            possibilities=[]
            for choices in itertools.product((None,)+ids,repeat=len(robots)):
                pairs=tuple((r,t) for r,t in zip(robots,choices) if t is not None)
                if len({t for _,t in pairs})!=len(pairs) or any(x not in costs for x in pairs):continue
                possibilities.append(score(pairs))
            self.assertEqual(score(fair_hungarian(robots,tasks,edges)),max(possibilities))

class ReservationRetryTests(unittest.TestCase):
    def test_conflict_retries_with_another_feasible_robot(self):
        from gridfleet.assignment import WaitingTask,dispatch_with_commit
        edges=(E('r1','a',1),E('r2','a',2));calls=[]
        def commit(r,t):calls.append((r,t));return r!='r1'
        result=dispatch_with_commit(('r1','r2'),(WaitingTask('a',10,1),),edges,commit)
        self.assertEqual(result.assigned,(('r2','a'),))
        self.assertEqual(result.rejected_edges,(('r1','a'),))
        self.assertEqual(calls,[('r1','a'),('r2','a')])
    def test_failed_commit_does_not_force_infeasible_edge(self):
        from gridfleet.assignment import WaitingTask,dispatch_with_commit
        result=dispatch_with_commit(('r1','r2'),(WaitingTask('a',10,1),),(E('r1','a',1),),lambda r,t:False)
        self.assertEqual(result.assigned,());self.assertEqual(result.rejected_edges,(('r1','a'),))

class FairNearestTests(unittest.TestCase):
    def test_aged_task_precedes_new_high_priority_and_uses_nearest_feasible_robot(self):
        from gridfleet.assignment import WaitingTask,fair_nearest
        tasks=(WaitingTask('old',0,301),WaitingTask('new',10000,1))
        edges=(E('r1','old',9),E('r2','old',3),E('r2','new',1))
        self.assertEqual(fair_nearest(('r1','r2'),tasks,edges),(('r2','old'),))
    def test_infeasible_aged_task_does_not_block_a_feasible_task(self):
        from gridfleet.assignment import WaitingTask,fair_nearest
        tasks=(WaitingTask('old',0,301),WaitingTask('new',100,1))
        self.assertEqual(fair_nearest(('r',),tasks,(E('r','new',1),)),(('r','new'),))
