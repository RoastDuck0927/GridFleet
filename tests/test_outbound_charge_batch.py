"""Compare real outbound scheduling with and without batch route reuse."""
import unittest
from unittest.mock import patch
from gridfleet.config import ScenarioConfig
from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
from gridfleet.initialize import initialize
from gridfleet.scenario import Scenario
from gridfleet.workload import Outbound,Workload
import test_fleet_mixed

class NoRouteReuse(FleetInitialConcurrentDispatcher):
    def _offer(self,robot,cargo,at):
        saved=self._batch_outbound_charger_routes;self._batch_outbound_charger_routes=None
        try:return super()._offer(robot,cargo,at)
        finally:self._batch_outbound_charger_routes=saved

class OutboundChargeBatchTests(unittest.TestCase):
    def test_real_fleet_uses_same_routes_and_less_return_search(self):
        def run(cls):
            work=Workload((),tuple(Outbound(c,0,"out1") for c in ("a","b","c")),("a","b","c"))
            initial=initialize(Scenario.create(test_fleet_mixed.MAP,work,ScenarioConfig(robot_count=3,seed=1)))
            fleet=cls(initial)
            with patch.object(fleet,"_charger_route",wraps=fleet._charger_route) as calls:
                status=fleet.run();count=calls.call_count
            initial.flow.validate()
            outcome=(status,fleet.assignments,fleet.repositions,fleet.paths,fleet.workload_events.events,
                     tuple((c.cargo_id,c.state,c.departed_time) for c in initial.flow.records.values()),
                     tuple((r,m.battery.remaining_wh) for r,m in sorted(initial.clock.meters.items())))
            return outcome,count
        reference,uncached=run(NoRouteReuse);actual,cached=run(FleetInitialConcurrentDispatcher)
        self.assertEqual(actual,reference);self.assertEqual(actual[0],"COMPLETED")
        self.assertLess(cached,uncached)
