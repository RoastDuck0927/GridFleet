"""Real mixed execution is identical with deep-copy timeline projections."""
from copy import deepcopy
import unittest
from unittest.mock import patch

from gridfleet.config import ScenarioConfig
from gridfleet.fleet_mixed_concurrent import FleetMixedConcurrentDispatcher
from gridfleet.initialize import initialize
from gridfleet.inventory_time import InventoryTimeline
from gridfleet.scenario import Scenario
from gridfleet.workload import Inbound,Outbound,Workload
from test_fleet_mixed import MAP

class TimelineProjectionEquivalenceTests(unittest.TestCase):
    def test_real_mixed_execution_matches_deep_copy(self):
        def run(deep):
            work=Workload((Inbound("a",0,"in1"),Inbound("b",0,"in2")),
                (Outbound("i",0,"out1"),Outbound("j",0,"out2"),Outbound("a",90,"out1"),Outbound("b",90,"out2")),("i","j"))
            world=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=4,seed=1)))
            fleet=FleetMixedConcurrentDispatcher(world)
            if deep:
                with patch.object(InventoryTimeline,"copy_for_projection",lambda self:deepcopy(self)):
                    status=fleet.run()
            else:status=fleet.run()
            world.flow.validate()
            return (status,fleet.assignments,fleet.inbound_assignments,fleet.crossdock_assignments,
                    fleet.repositions,fleet.paths,fleet.workload_events.events,world.inventory_timeline.intervals,
                    tuple((c.cargo_id,c.state,c.departed_time) for c in world.flow.records.values()),
                    tuple((r,m.battery.remaining_wh) for r,m in sorted(world.clock.meters.items())))
        expected=run(True);actual=run(False)
        self.assertEqual(actual,expected);self.assertEqual(actual[0],"COMPLETED")
