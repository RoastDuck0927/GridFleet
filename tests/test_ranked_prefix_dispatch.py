"""Ranked preflight must reproduce full-graph mixed fleet dispatch."""
from contextlib import nullcontext
import unittest
from unittest.mock import patch

from gridfleet.config import ScenarioConfig
from gridfleet.fleet_mixed_concurrent import FleetMixedConcurrentDispatcher
from gridfleet.initialize import initialize
from gridfleet.scenario import Scenario
from gridfleet.workload import Inbound,Outbound,Workload
from test_fleet_mixed import MAP

class NeverSaturates:
    def __init__(self,robots):pass
    def add(self,task_id,robots):pass
    @property
    def saturated(self):return False

class UnfilteredFleet(FleetMixedConcurrentDispatcher):
    def _outbound_eligible_robots(self,flow,free,at,ports):
        return {port:tuple(free) for port in ports}
    def _outbound_robot_reachability(self,flow,outbound_robots):
        return None

class RankedPrefixDispatchTests(unittest.TestCase):
    def test_real_mixed_fleet_matches_full_graph(self):
        def run(assignment,robots,seed,complete):
            work=Workload((Inbound("a",0,"in1"),Inbound("b",0,"in2")),
                (Outbound("i",0,"out1"),Outbound("j",0,"out2"),Outbound("k",0,"out1"),Outbound("l",0,"out2"),
                 Outbound("a",90,"out1"),Outbound("b",90,"out2")),("i","j","k","l"))
            world=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=robots,seed=seed,assignment=assignment)))
            fleet=(UnfilteredFleet if complete else FleetMixedConcurrentDispatcher)(world)
            override=patch("gridfleet.fleet_initial_concurrent.SaturatingPrefix",NeverSaturates) if complete else nullcontext()
            with override,patch.object(fleet,"_offer",wraps=fleet._offer) as calls:
                status=fleet.run();count=calls.call_count
            world.flow.validate()
            return (status,fleet.assignments,fleet.inbound_assignments,fleet.crossdock_assignments,
                    fleet.repositions,fleet.paths,fleet.workload_events.events,fleet.traffic_cycles,
                    world.inventory_timeline.intervals,
                    tuple((c.cargo_id,c.state,c.departed_time) for c in world.flow.records.values()),
                    tuple((r,m.battery.remaining_wh) for r,m in sorted(world.clock.meters.items()))),count
        improvements=0
        for assignment in ("hungarian","nearest"):
            for robots,seed in ((1,1),(2,1),(4,1),(6,2)):
                with self.subTest(assignment=assignment,robots=robots,seed=seed):
                    expected,full=run(assignment,robots,seed,True)
                    actual,prefix=run(assignment,robots,seed,False)
                    self.assertEqual(actual,expected)
                    self.assertLessEqual(prefix,full)
                    improvements+=prefix<full
        self.assertGreater(improvements,0)
