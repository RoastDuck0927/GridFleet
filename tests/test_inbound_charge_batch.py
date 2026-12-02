"""Compare real mixed fleet execution with and without inbound batch reuse."""
import unittest
from unittest.mock import patch
from gridfleet.config import ScenarioConfig
from gridfleet.fleet_mixed_concurrent import FleetMixedConcurrentDispatcher
from gridfleet.initialize import initialize
from gridfleet.occupancy import coverage
from gridfleet.scenario import Scenario
from gridfleet.workload import Inbound,Outbound,Workload
from test_fleet_mixed import MAP

class NoInboundReuse(FleetMixedConcurrentDispatcher):
    def _offer_inbound(self,robot,cargo,at):
        saved_routes=self._batch_inbound_charger_routes
        saved_geometry=self._batch_outbound_coverage
        self._batch_inbound_charger_routes=None;self._batch_outbound_coverage=None
        try:return super()._offer_inbound(robot,cargo,at)
        finally:
            self._batch_inbound_charger_routes=saved_routes
            self._batch_outbound_coverage=saved_geometry

class InboundChargeBatchTests(unittest.TestCase):
    def test_real_mixed_run_matches_without_reuse(self):
        def run(cls):
            work=Workload((Inbound("a",0,"in1"),Inbound("b",0,"in2")),
                (Outbound("i",0,"out1"),Outbound("j",0,"out2"),Outbound("a",90,"out1"),Outbound("b",90,"out2")),("i","j"))
            world=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=4,seed=1)))
            fleet=cls(world)
            with patch("gridfleet.fleet_initial_concurrent.coverage",wraps=coverage) as calls:
                status=fleet.run();count=calls.call_count
            world.flow.validate()
            return (status,fleet.assignments,fleet.inbound_assignments,fleet.crossdock_assignments,
                fleet.repositions,fleet.paths,fleet.workload_events.events,
                tuple((c.cargo_id,c.state,c.departed_time) for c in world.flow.records.values()),
                tuple((r,m.battery.remaining_wh) for r,m in sorted(world.clock.meters.items()))),count
        expected,without=run(NoInboundReuse);actual,with_reuse=run(FleetMixedConcurrentDispatcher)
        self.assertEqual(actual,expected);self.assertEqual(actual[0],"COMPLETED")
        self.assertLess(with_reuse,without)


    def test_route_cache_keys_include_time_and_clear_after_error(self):
        work=Workload((Inbound("a",0,"in1"),),(Outbound("a",0,"out1"),),())
        world=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=2,seed=1)))
        fleet=FleetMixedConcurrentDispatcher(world)
        world.flow.arrive("a",0);world.flow.admit("in1",0)
        cargo=world.flow.records["a"];robot=fleet.robots[0]
        fleet._batch_inbound_charger_routes={}
        with patch.object(fleet,"_charger_route",wraps=fleet._charger_route) as calls:
            first=fleet._offer_inbound(robot,cargo,0)
            def candidate_calls():return [call for call in calls.call_args_list if call.args[0]==robot]
            count=len(candidate_calls())
            self.assertGreater(count,0)
            self.assertEqual(fleet._offer_inbound(robot,cargo,0),first)
            self.assertEqual(len(candidate_calls()),count)
            fleet._offer_inbound(robot,cargo,1)
            self.assertGreater(len(candidate_calls()),count)
            count=len(candidate_calls())
            blocked=fleet._other_occupied(robot,0)|{(2,0)}
            with patch.object(fleet,"_other_occupied",return_value=blocked):
                fleet._offer_inbound(robot,cargo,0)
            self.assertGreater(len(candidate_calls()),count)
        fleet._batch_inbound_charger_routes=None
        with patch.object(fleet,"_offer_inbound",side_effect=RuntimeError("failure")):
            with self.assertRaisesRegex(RuntimeError,"failure"):
                fleet._additional_offers(world.clock,0,fleet.robots)
        self.assertIsNone(fleet._batch_inbound_charger_routes)
        self.assertIsNone(fleet._batch_outbound_coverage)
        self.assertIsNone(world.flow._allocation_cache)
