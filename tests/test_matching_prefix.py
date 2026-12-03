"""Exact ranked-prefix matching must agree with the complete feasible graph."""
import random
import unittest

from gridfleet.assignment import FeasibleEdge,SaturatingPrefix,WaitingTask,fair_hungarian,fair_nearest

def rank(task):
    return (0 if task.wait_seconds>=300 else 1,-task.wait_seconds if task.wait_seconds>=300 else 0,-task.priority,task.id)

class MatchingPrefixTests(unittest.TestCase):
    def test_incremental_matching_and_prefix_agree_on_random_graphs(self):
        rng=random.Random(972)
        for case in range(2000):
            robots=tuple(f"r{i}" for i in range(rng.randrange(1,7)))
            tasks=tuple(WaitingTask(f"t{i}",rng.choice((0,100,5000,10000)),rng.choice((0,50,300,500))) for i in range(rng.randrange(1,12)))
            edges=tuple(FeasibleEdge(r,t.id,rng.choice((0,1,2,2.5,10))) for t in tasks for r in robots if rng.random()<.45)
            order=sorted(tasks,key=rank)
            for strategy in (fair_hungarian,fair_nearest):
                prefix=SaturatingPrefix(robots);seen=[]
                for task in order:
                    current=[edge for edge in edges if edge.task==task.id]
                    seen.extend(current);prefix.add(task.id,[edge.robot for edge in current])
                    if prefix.saturated and (strategy is fair_hungarian or len(strategy(robots,tasks,tuple(seen)))==len(robots)):
                        break
                self.assertEqual(strategy(robots,tasks,tuple(seen)),strategy(robots,tasks,edges),(case,strategy.__name__))

    def test_saturation_of_proven_possible_robots_preserves_full_match(self):
        rng=random.Random(693)
        for case in range(1500):
            robots=tuple(f"r{i}" for i in range(rng.randrange(1,8)))
            tasks=tuple(WaitingTask(f"t{i}",rng.choice((0,1000,10000)),rng.choice((0,300,600))) for i in range(rng.randrange(1,12)))
            eligible={r for r in robots if rng.random()<.65}
            edges=tuple(FeasibleEdge(r,t.id,rng.choice((0,1,2,7))) for t in tasks for r in eligible if rng.random()<.4)
            possible=eligible|{r for r in robots if rng.random()<.2}
            for strategy in (fair_hungarian,fair_nearest):
                prefix=SaturatingPrefix(possible);seen=[]
                for task in sorted(tasks,key=rank):
                    current=[edge for edge in edges if edge.task==task.id]
                    seen.extend(current);prefix.add(task.id,[edge.robot for edge in current])
                    if prefix.saturated and (strategy is fair_hungarian or len(strategy(robots,tasks,tuple(seen)))==len(possible)):
                        break
                self.assertEqual(strategy(robots,tasks,tuple(seen)),strategy(robots,tasks,edges),(case,strategy.__name__))

    def test_greedy_nearest_requires_its_own_saturation(self):
        robots=("r1","r2")
        tasks=(WaitingTask("a",3,0),WaitingTask("b",2,0),WaitingTask("c",1,0))
        edges=(FeasibleEdge("r1","a",1),FeasibleEdge("r2","a",2),
               FeasibleEdge("r1","b",1),FeasibleEdge("r2","c",1))
        prefix=SaturatingPrefix(robots);prefix.add("a",("r1","r2"));prefix.add("b",("r1",))
        self.assertTrue(prefix.saturated)
        self.assertEqual(len(fair_nearest(robots,tasks,edges[:3])),1)
        self.assertEqual(len(fair_nearest(robots,tasks,edges)),2)
