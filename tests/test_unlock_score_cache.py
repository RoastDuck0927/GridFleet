"""Verify unlock score reuse does not change real scheduling."""
from dataclasses import replace
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from gridfleet.config import ScenarioConfig
from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
from gridfleet.initialize import initialize
from gridfleet.scenario import Scenario
from gridfleet.serial_initial_dispatch import SerialInitialDispatcher
from gridfleet.workload import Outbound,Workload
from test_fleet_mixed import MAP

class NoUnlockReuse(FleetInitialConcurrentDispatcher):
    def _unlock_scores_for_state(self,flow):
        return {}

class UnlockScoreCacheTests(unittest.TestCase):
    def test_complete_inventory_snapshot_controls_invalidation(self):
        fleet=object.__new__(FleetInitialConcurrentDispatcher)
        fleet._unlock_cache_key=None;fleet._unlock_cache={}
        a=SimpleNamespace(cargo_id="a",cell=(1,1),outbound_port="out1",state="STORED")
        b=SimpleNamespace(cargo_id="b",cell=(1,2),outbound_port="out2",state="STORED")
        flow=SimpleNamespace(map=MAP,inventory={a.cell:"a",b.cell:"b"},records={"a":a,"b":b})
        cache=fleet._unlock_scores_for_state(flow);cache["a"]=7
        self.assertIs(fleet._unlock_scores_for_state(flow),cache)
        b.outbound_port="out1";changed=fleet._unlock_scores_for_state(flow)
        self.assertIsNot(changed,cache);self.assertNotIn("a",changed)
        changed["a"]=8;flow.inventory.pop(b.cell)
        self.assertNotIn("a",fleet._unlock_scores_for_state(flow))
        cache=fleet._unlock_scores_for_state(flow);cache["a"]=9
        b.state="DEPARTED";self.assertNotIn("a",fleet._unlock_scores_for_state(flow))
        flow.map=replace(MAP,grid=list(MAP.grid))
        first=fleet._unlock_scores_for_state(flow);first["a"]=10
        self.assertNotIn("a",fleet._unlock_scores_for_state(flow))

    def test_real_run_matches_uncached_scores(self):
        def run(cls):
            work=Workload((),tuple(Outbound(c,10+10*i,"out1") for i,c in enumerate(("a","b","c"))),("a","b","c"))
            world=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=3,seed=1)))
            fleet=cls(world)
            with patch.object(SerialInitialDispatcher,"_unblocks",wraps=SerialInitialDispatcher._unblocks) as calls:
                status=fleet.run();count=calls.call_count
            world.flow.validate()
            return (status,fleet.assignments,fleet.repositions,fleet.paths,fleet.workload_events.events,
                    tuple((c.cargo_id,c.state,c.departed_time) for c in world.flow.records.values()),
                    tuple((r,m.battery.remaining_wh) for r,m in sorted(world.clock.meters.items()))),count
        expected,without=run(NoUnlockReuse);actual,with_reuse=run(FleetInitialConcurrentDispatcher)
        self.assertEqual(actual,expected);self.assertEqual(actual[0],"COMPLETED")
        self.assertLess(with_reuse,without)
