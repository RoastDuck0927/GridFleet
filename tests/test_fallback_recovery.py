"""Fallback recovery uses real paths and never changes frozen safety rules."""
import unittest
from gridfleet.config import ScenarioConfig
from gridfleet.fleet_mixed_concurrent import FleetMixedConcurrentDispatcher
from gridfleet.initialize import initialize
from gridfleet.motion import Trajectory
from gridfleet.scenario import Scenario
from gridfleet.workload import Inbound,Outbound,Workload
from test_continuous_oracle import analytic_collision
from test_fleet_motion import independent_loaded_pallet_collision
from test_fleet_mixed import MAP

class FallbackRecoveryTests(unittest.TestCase):
    def work(self):
        return Workload((Inbound('a',0,'in1'),Inbound('b',0,'in2')),
            (Outbound('i',0,'out1'),Outbound('j',0,'out2'),Outbound('k',0,'out1'),Outbound('l',0,'out2'),
             Outbound('a',90,'out1'),Outbound('b',90,'out2')),('i','j','k','l'))

    def test_stalled_cases_complete_with_independent_safety_checks(self):
        for robots,seed in ((6,5),(8,2),(8,6)):
            with self.subTest(robots=robots,seed=seed):
                scenario=Scenario.create(MAP,self.work(),ScenarioConfig(robot_count=robots,seed=seed))
                world=initialize(scenario);fleet=FleetMixedConcurrentDispatcher(world)
                minimum={r:meter.battery.remaining_wh for r,meter in world.clock.meters.items()}
                def observe(clock,at,runner):
                    for robot,meter in clock.meters.items():minimum[robot]=min(minimum[robot],meter.battery.remaining_wh)
                fleet.runner.add_batch_finalizer(observe)
                self.assertEqual(fleet.run(),'COMPLETED');world.flow.validate()
                self.assertEqual(fleet.config,scenario.config)
                histories={r:Trajectory(tuple(s for p in fleet.paths[r] for s in p.segments),fleet.initial_positions[r],0) for r in fleet.robots}
                for i,robot in enumerate(fleet.robots):
                    for other in fleet.robots[i+1:]:self.assertFalse(analytic_collision(histories[robot],histories[other],.475,.475))
                loaded=[(cid,robot,pickup,end) for cid,robot,_,_,pickup,end in fleet.inbound_intervals+fleet.task_intervals]
                loaded.extend((cid,robot,at,end) for at,robot,cid,end in fleet.crossdock_conversions)
                for cid,robot,start,end in loaded:
                    for pallet in world.inventory_timeline.intervals:
                        if pallet.cargo_id!=cid:
                            self.assertFalse(independent_loaded_pallet_collision(histories[robot],pallet.cell,max(start,pallet.start),min(end,pallet.end)))
                for cargo in world.flow.records.values():
                    if cargo.departed_time is not None:self.assertGreaterEqual(cargo.departed_time,cargo.release_time)
                for robot,meter in world.clock.meters.items():
                    self.assertGreaterEqual(minimum[robot],meter.config.energy_reserve*meter.battery.capacity_wh)

    def test_preferred_charger_detour_falls_back_when_it_is_unavailable(self):
        from unittest.mock import patch
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        work=Workload((),(Outbound('i',0,'out1'),),('i',))
        scenario=Scenario.create(MAP,work,ScenarioConfig(robot_count=2,seed=1))
        fleet=FleetMixedConcurrentDispatcher(initialize(scenario));flow=fleet.clock.flow
        cell=flow.records['i'].cell
        robot=next(r for r in fleet.robots if fleet._position_cell(r,0)!=cell)
        start=fleet._position_cell(robot,0);fleet._fallback_base_config=scenario.config;calls=[];sentinel=object()
        def search(instance,r,origin,at,blocked,**kwargs):
            calls.append(set(blocked));return None if cell in blocked else sentinel
        with patch.object(FleetInitialConcurrentDispatcher,'_charger_route',autospec=True,side_effect=search):
            self.assertIs(fleet._charger_route(robot,start,0,set()),sentinel)
        self.assertEqual(calls,[{cell},set()])

    def test_fallback_starts_when_both_normal_searches_immediately_fail(self):
        from unittest.mock import patch
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        scenario=Scenario.create(MAP,Workload((),(),()),ScenarioConfig(robot_count=2,seed=1))
        fleet=FleetMixedConcurrentDispatcher(initialize(scenario));fleet.runner.engine.start();budgets=[]
        def try_search(runner):
            budgets.append(runner.config.max_local_recovery_attempts)
            return len(budgets)==3
        with patch.object(FleetInitialConcurrentDispatcher,'_clear_idle_blocker',autospec=True,side_effect=try_search):
            self.assertTrue(fleet._clear_idle_blocker())
        self.assertEqual(budgets,[10,10,80]);fleet._reset_alternative_recovery()
        self.assertEqual(fleet.config,scenario.config)

    def test_fallback_can_be_disabled_and_configuration_is_validated(self):
        scenario=Scenario.create(MAP,self.work(),ScenarioConfig(robot_count=8,seed=2,recovery_fallback_attempts=0))
        fleet=FleetMixedConcurrentDispatcher(initialize(scenario));self.assertEqual(fleet.run(),'STALLED')
        for value in (-1,1.5,True):
            with self.assertRaises(ValueError):ScenarioConfig(recovery_fallback_attempts=value)
