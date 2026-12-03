"""A busy output port makes its outgoing proposals immediately infeasible."""
import unittest
from unittest.mock import patch
from types import SimpleNamespace

from gridfleet.config import ScenarioConfig
from gridfleet.fleet_mixed_concurrent import FleetMixedConcurrentDispatcher
from gridfleet.initialize import initialize
from gridfleet.scenario import Scenario
from gridfleet.workload import Inbound,Outbound,Workload
from test_fleet_mixed import MAP

class NoBusyFilter(FleetMixedConcurrentDispatcher):
    @staticmethod
    def _unavailable_outbound_ports(flow):
        return set()

class BusyOutboundFilterTests(unittest.TestCase):
    def test_busy_and_pending_ports_are_both_excluded(self):
        records={"a":SimpleNamespace(outbound_port="out2",pending_delivery_until=5),
                 "b":SimpleNamespace(outbound_port="out1",pending_delivery_until=None)}
        flow=SimpleNamespace(outbound_active={"out1":"b","out2":None},records=records)
        self.assertEqual(FleetMixedConcurrentDispatcher._unavailable_outbound_ports(flow),{"out1","out2"})

    def test_real_mixed_run_matches_without_filter(self):
        def run(cls):
            inbound=(Inbound("a",0,"in1"),Inbound("b",0,"in2"))
            outbound=(Outbound("i",0,"out1"),Outbound("j",0,"out2"),
                      Outbound("k",0,"out1"),Outbound("l",0,"out2"),
                      Outbound("a",90,"out1"),Outbound("b",90,"out2"))
            world=initialize(Scenario.create(MAP,Workload(inbound,outbound,("i","j","k","l")),ScenarioConfig(robot_count=4,seed=1)))
            fleet=cls(world)
            with patch.object(fleet,"_offer",wraps=fleet._offer) as outgoing,patch.object(fleet,"_offer_inbound",wraps=fleet._offer_inbound) as incoming:
                status=fleet.run();count=outgoing.call_count+incoming.call_count
            world.flow.validate()
            return (status,fleet.assignments,fleet.inbound_assignments,fleet.crossdock_assignments,fleet.repositions,
                    fleet.paths,fleet.workload_events.events,
                    tuple((c.cargo_id,c.state,c.departed_time) for c in world.flow.records.values()),
                    tuple((r,m.battery.remaining_wh) for r,m in sorted(world.clock.meters.items()))),count
        expected,without=run(NoBusyFilter);actual,filtered=run(FleetMixedConcurrentDispatcher)
        self.assertEqual(actual,expected);self.assertEqual(actual[0],"COMPLETED")
        self.assertLess(filtered,without)
