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
    def _charger_route(self,*args,**kwargs):
        saved=getattr(self,"_batch_outbound_coverage",None);self._batch_outbound_coverage=None
        try:return super()._charger_route(*args,**kwargs)
        finally:self._batch_outbound_coverage=saved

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

    def test_geometry_cache_requires_identical_timed_trajectory(self):
        from collections import OrderedDict
        from gridfleet.occupancy import coverage
        work=Workload((),(),())
        world=initialize(Scenario.create(test_fleet_mixed.MAP,work,ScenarioConfig(robot_count=2,seed=1)))
        from gridfleet.fleet_mixed_concurrent import FleetMixedConcurrentDispatcher
        fleet=FleetMixedConcurrentDispatcher(world);robot=fleet.robots[0];start=fleet._cell(robot,0)
        blocked={fleet._cell(fleet.robots[1],0)};fleet._batch_outbound_coverage=OrderedDict()
        with patch("gridfleet.fleet_initial_concurrent.coverage",wraps=coverage) as calls:
            first=fleet._charger_route(robot,start,10,blocked)
            self.assertIsNotNone(first);self.assertEqual(calls.call_count,1)
            self.assertEqual(fleet._charger_route(robot,start,10,blocked),first)
            self.assertEqual(calls.call_count,1)
            later=fleet._charger_route(robot,start,11,blocked)
            self.assertIsNotNone(later);self.assertEqual(calls.call_count,2)
            changed=blocked|{next(cell for cell in first[3] if cell!=start)}
            altered=fleet._charger_route(robot,start,10,changed)
            if altered is not None:self.assertFalse(altered[3]&changed)
        fleet._batch_outbound_coverage=None
