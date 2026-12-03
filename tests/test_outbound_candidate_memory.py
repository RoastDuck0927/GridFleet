"""Feasible outbound graph retains costs rather than every trajectory."""
import unittest
from unittest.mock import patch

from gridfleet.assignment import fair_hungarian
from gridfleet.config import ScenarioConfig
from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
from gridfleet.initialize import initialize
from gridfleet.scenario import Scenario
from gridfleet.workload import Outbound,Workload
from test_fleet_mixed import MAP

class RetainOffers(FleetInitialConcurrentDispatcher):
    def __init__(self,*args,**kwargs):
        self.retained=[]
        super().__init__(*args,**kwargs)
    def _offer(self,robot,cargo,at):
        offer=super()._offer(robot,cargo,at)
        if offer is not None:self.retained.append(offer)
        return offer

class OutboundCandidateMemoryTests(unittest.TestCase):
    def test_real_batch_retains_fewer_proposals_with_identical_results(self):
        def run(cls):
            work=Workload((),tuple(Outbound(c,0,"out1") for c in ("a","b","c","d")),("a","b","c","d"))
            world=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=3,seed=1)))
            fleet=cls(world);counts=[]
            def observe(*args,**kwargs):
                counts.append(len(world.clock.table._pending))
                return fair_hungarian(*args,**kwargs)
            with patch("gridfleet.fleet_initial_concurrent.fair_hungarian",side_effect=observe):
                status=fleet.run()
            world.flow.validate()
            result=(status,fleet.assignments,fleet.paths,fleet.workload_events.events,
                    tuple((c.cargo_id,c.state,c.departed_time) for c in world.flow.records.values()),
                    tuple((r,m.battery.remaining_wh) for r,m in sorted(world.clock.meters.items())))
            return result,max(counts,default=0)
        expected,retained=run(RetainOffers);actual,compact=run(FleetInitialConcurrentDispatcher)
        self.assertEqual(actual,expected);self.assertEqual(actual[0],"COMPLETED")
        self.assertLess(compact,retained)

    def test_failed_revalidation_does_not_commit_candidate(self):
        class RejectRecheck(FleetInitialConcurrentDispatcher):
            def __init__(self,*args,**kwargs):
                self.successes=0;super().__init__(*args,**kwargs)
            def _offer(self,robot,cargo,at):
                offer=super()._offer(robot,cargo,at)
                if offer is not None:
                    self.successes+=1
                    if self.successes==2:return None
                return offer
        work=Workload((),(Outbound("a",0,"out1"),),("a",))
        world=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=1,seed=1)))
        fleet=RejectRecheck(world)
        with self.assertRaisesRegex(ValueError,"failed revalidation"):fleet.run()
        self.assertEqual(fleet.runner.engine.status,"FAILED")
        self.assertFalse(fleet.assignments);self.assertFalse(world.flow.outbound_claims)
        self.assertFalse(world.flow.carriers);self.assertEqual(world.flow.records["a"].state,"STORED")
        world.flow.validate()
