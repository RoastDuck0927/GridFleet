import unittest
from gridfleet.config import ScenarioConfig
from gridfleet.initialize import initialize
from gridfleet.scenario import Scenario
from gridfleet.storage import PlanningError,validate_temporal
from gridfleet.workload import Inbound,Outbound,Workload
from test_storage import MAP

class InitializationTests(unittest.TestCase):
    def test_initial_cargo_optimized_and_robots_reproducible(self):
        w=Workload((Inbound('new',0,'in'),),(Outbound('early',1,'out'),Outbound('late',10,'out'),Outbound('new',20,'out')),('early','late'))
        s=Scenario.create(MAP,w,ScenarioConfig(robot_count=2,seed=42))
        a=initialize(s);b=initialize(s)
        self.assertEqual(a.layout,b.layout);self.assertEqual(a.robot_positions,b.robot_positions)
        self.assertTrue(validate_temporal(MAP,a.layout.stocks).valid)
        positions={x.cargo_id:x.cell for x in a.layout.stocks}
        self.assertGreater(positions['early'][1],positions['late'][1])
        self.assertEqual(set(a.flow.inventory.values()),{'early','late'})
        self.assertEqual(len(set(a.robot_positions.values())),2)
        self.assertTrue(all(v.soc==1 for v in a.batteries.values()))
    def test_cannot_drop_excel_inventory_or_spawn_too_many_robots(self):
        w=Workload((),tuple(Outbound(str(i),i,'out') for i in range(4)),tuple(str(i) for i in range(4)))
        with self.assertRaises(PlanningError):initialize(Scenario.create(MAP,w,ScenarioConfig(robot_count=1)))
        with self.assertRaises(PlanningError):initialize(Scenario.create(MAP,Workload((),(),()),ScenarioConfig(robot_count=100)))

class ClearanceTests(unittest.TestCase):
    def test_under_pallet_clearance_includes_safety_margin(self):
        with self.assertRaises(ValueError):ScenarioConfig(robot_height=.24,pallet_clearance=.25,safety_margin=.05)
        self.assertEqual(ScenarioConfig().pallet_clearance,.25)

class PlanningConfigurationTests(unittest.TestCase):
    def test_initialized_flow_uses_frozen_dynamic_weights(self):
        from gridfleet.scenario import AlgorithmSettings
        from gridfleet.storage import DynamicWeights
        weights=DynamicWeights(inbound=1,outbound=0,depth=0,blocking=0,traffic=0)
        w=Workload((Inbound('x',0,'in'),),(Outbound('x',10,'out'),),())
        s=Scenario.create(MAP,w,ScenarioConfig(robot_count=1,storage_candidate_batch=3),AlgorithmSettings(dynamic_weights=weights))
        world=initialize(s);world.flow.arrive('x',0);world.flow.admit('in',0)
        result=world.flow.reserve('x',0)
        self.assertEqual(world.flow.storage_weights,weights)
        self.assertEqual(world.flow.storage_candidate_batch,3)
        self.assertEqual(result.cell,(1,2))
        self.assertAlmostEqual(result.score,dict(result.score_breakdown)['inbound'])

class InitializationFingerprintTests(unittest.TestCase):
    def test_modified_snapshot_is_not_trusted(self):
        from dataclasses import replace
        s=Scenario.create(MAP,Workload((),(),()),ScenarioConfig(robot_count=1))
        with self.assertRaises(ValueError):initialize(replace(s,content_hash='0'*64))

class InitializationProgressTests(unittest.TestCase):
    def test_progress_is_exposed_without_fabricated_results(self):
        w=Workload((),(Outbound('a',1,'out'),),('a',))
        scenario=Scenario.create(MAP,w,ScenarioConfig(robot_count=1));events=[]
        result=initialize(scenario,progress=events.append)
        self.assertEqual(len(events),1);self.assertEqual(events[0].completed,1)
        self.assertEqual(events[0].examined_candidates,result.layout.explored_candidates)

class IntegratedWorldInitializationTests(unittest.TestCase):
    def test_initial_world_clocks_inventory_and_energy_are_consistent(self):
        w=Workload((),(Outbound('a',10,'out'),),('a',))
        world=initialize(Scenario.create(MAP,w,ScenarioConfig(robot_count=1)))
        self.assertEqual({x.cell:x.cargo_id for x in world.inventory_timeline.intervals},world.flow.inventory)
        self.assertEqual(set(world.meters),set(world.reservations.robot_ids()))
        world.clock.advance(0,10,minimums={robot:0 for robot in world.meters})
        self.assertEqual((world.flow.time,world.reservations.now,world.inventory_timeline.now),(10,10,10))
        self.assertTrue(all(b.remaining_wh<500 for b in world.batteries.values()))
