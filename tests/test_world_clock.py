import unittest
from gridfleet.config import ScenarioConfig
from gridfleet.energy import Battery,EnergyMeter
from gridfleet.events import EventEngine
from gridfleet.flow import CargoFlow
from gridfleet.inventory_time import InventoryTimeline
from gridfleet.motion import build_trajectory
from gridfleet.reservations import ReservationTable
from gridfleet.storage import validate_temporal
from gridfleet.workload import Workload
from gridfleet.world_clock import WorldClock
from test_storage import MAP

class WorldClockTests(unittest.TestCase):
    def setup_world(self):
        flow=CargoFlow(MAP,Workload((),(),()),(),validate_temporal(MAP,()))
        table=ReservationTable(3,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        def stop(cell):return build_trajectory([cell],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2)
        table.commit('r1',stop((1,1)));table.commit('r2',stop((1,3)))
        meters={'r1':EnergyMeter(Battery(500,100),ScenarioConfig()),'r2':EnergyMeter(Battery(500,25.01),ScenarioConfig())}
        inventory=InventoryTimeline(MAP)
        return WorldClock(flow,table,meters,inventory)
    def test_energy_failure_preserves_every_world_clock(self):
        world=self.setup_world()
        with self.assertRaises(ValueError):world.advance(0,10,minimums={'r1':25,'r2':25})
        self.assertEqual((world.flow.time,world.table.now,world.inventory.now),(0,0,0))
        self.assertTrue(all(x.time==0 for x in world.meters.values()))
        self.assertEqual(world.meters['r2'].battery.remaining_wh,25.01)
    def test_event_engine_advances_all_or_none(self):
        world=self.setup_world()
        engine=EventEngine(lambda e,x:None,advance=lambda a,b:world.advance(a,b,minimums={'r1':0,'r2':0}))
        engine.schedule(10,0,'event');engine.start();engine.step()
        self.assertEqual((engine.time,world.flow.time,world.table.now,world.inventory.now),(10,10,10,10))
        self.assertTrue(all(x.time==10 for x in world.meters.values()))
        with self.assertRaises(ValueError):world.advance(10,11,minimums={'r1':0})
        self.assertEqual(world.flow.time,10)

class InventoryClockConsistencyTests(unittest.TestCase):
    def test_unapplied_inventory_change_prevents_clock_progress(self):
        from gridfleet.inventory_time import PalletInterval
        world=WorldClockTests().setup_world()
        world.inventory.add(PalletInterval('future',(1,2),5))
        with self.assertRaises(ValueError):world.advance(0,6,minimums={'r1':0,'r2':0})
        self.assertEqual(world.flow.time,0);self.assertEqual(world.inventory.now,0)

class ClockRollbackTests(unittest.TestCase):
    def test_unexpected_mid_commit_failure_restores_clocks_and_energy(self):
        from unittest.mock import patch
        world=WorldClockTests().setup_world();before={k:v.battery for k,v in world.meters.items()}
        with patch.object(world.table,'advance_to',side_effect=RuntimeError('injected failure')):
            with self.assertRaises(RuntimeError):world.advance(0,10,minimums={'r1':0,'r2':0})
        self.assertEqual((world.flow.time,world.table.now,world.inventory.now),(0,0,0))
        self.assertEqual({k:v.battery for k,v in world.meters.items()},before)
        self.assertTrue(all(v.time==0 for v in world.meters.values()))

class MotionEnergyConsistencyTests(unittest.TestCase):
    def test_idle_cannot_advance_across_movement(self):
        world=WorldClockTests().setup_world()
        move=build_trajectory([(1,1),(1,2)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2)
        world.table.replace_at_stop('r1',move,0)
        with self.assertRaises(ValueError):world.advance(0,move.end_time,minimums={'r1':0,'r2':0})
        self.assertEqual(world.flow.time,0);self.assertEqual(world.table.now,0)
        world.meters['r1'].transition('EMPTY_MOVE',0)
        world.advance(0,move.end_time,minimums={'r1':0,'r2':0})
        self.assertEqual(world.flow.time,move.end_time)
    def test_cannot_claim_loaded_motion_without_cargo(self):
        world=WorldClockTests().setup_world()
        move=build_trajectory([(1,1),(1,2)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2)
        world.table.replace_at_stop('r1',move,0);world.meters['r1'].transition('LOADED_MOVE',0)
        with self.assertRaises(ValueError):world.advance(0,move.end_time,minimums={'r1':0,'r2':0})
        self.assertEqual(world.flow.time,0)

class LoadedEnvelopeClockTests(unittest.TestCase):
    def test_carried_cargo_requires_pallet_sized_reservation(self):
        from gridfleet.workload import Inbound,Outbound
        flow=CargoFlow(MAP,Workload((Inbound('a',0,'in'),),(Outbound('a',0,'out'),),()),(),validate_temporal(MAP,()))
        flow.arrive('a',0);flow.admit('in',0);flow.lift_inbound('a','r',0,cross_dock=True)
        table=ReservationTable(3,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        stop=build_trajectory([(0,0)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2)
        table.commit('r',stop)
        meter=EnergyMeter(Battery(500,500),ScenarioConfig())
        clock=WorldClock(flow,table,{'r':meter},InventoryTimeline(MAP))
        with self.assertRaises(ValueError):clock.advance(0,1,minimums={'r':25})
        self.assertEqual(clock.flow.time,0)
        table.replace_at_stop('r',stop,0,half_row=.475,half_col=.475)
        clock.advance(0,1,minimums={'r':25})
        self.assertEqual(clock.flow.time,1)

class AtomicOperationClockTests(unittest.TestCase):
    def test_unprotected_lift_does_not_advance(self):
        world=WorldClockTests().setup_world();world.meters['r1'].transition('LIFT',0)
        with self.assertRaises(ValueError):world.advance(0,1,minimums={'r1':0,'r2':0})
        self.assertEqual(world.flow.time,0)
        stationary=build_trajectory([(1,1)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2)
        world.table.replace_at_stop('r1',stationary,0,locked_until=2)
        world.advance(0,1,minimums={'r1':0,'r2':0})
        self.assertEqual(world.flow.time,1)

class ClockAccountingRollbackTests(unittest.TestCase):
    def test_mid_commit_failure_restores_real_energy_statistics(self):
        from unittest.mock import patch
        world=WorldClockTests().setup_world();before={r:m._accounting_snapshot() for r,m in world.meters.items()}
        with patch.object(world.meters['r2'],'_commit_preview',side_effect=RuntimeError('injected accounting failure')):
            with self.assertRaises(RuntimeError):world.advance(0,10,minimums={'r1':0,'r2':0})
        self.assertEqual((world.flow.time,world.table.now,world.inventory.now),(0,0,0))
        self.assertEqual({r:m._accounting_snapshot() for r,m in world.meters.items()},before)

class ExecutedDistanceTests(unittest.TestCase):
    def test_piecewise_world_clock_integrates_actual_trajectory_distance(self):
        world=WorldClockTests().setup_world();meter=world.meters['r1']
        trajectory=build_trajectory([(1,1),(1,2)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2)
        world.table.replace_at_stop('r1',trajectory,0);meter.transition('EMPTY_MOVE',0)
        mid=trajectory.segments[0].profile.time_at_distance(.4)
        world.advance(0,mid,minimums={'r1':0,'r2':0})
        self.assertAlmostEqual(meter.empty_distance_m,.4)
        world.advance(mid,trajectory.end_time,minimums={'r1':0,'r2':0})
        self.assertAlmostEqual(meter.empty_distance_m,1);self.assertEqual(meter.loaded_distance_m,0)
        self.assertTrue(meter.distance_complete)
        self.assertAlmostEqual(meter.state_seconds['EMPTY_MOVE'],trajectory.end_time)
    def test_independent_energy_advance_marks_missing_distance_unknown(self):
        meter=EnergyMeter(Battery(500,100),ScenarioConfig())
        meter.transition('EMPTY_MOVE',0);meter.advance_to(1)
        self.assertFalse(meter.distance_complete);self.assertEqual(meter.empty_distance_m,0)
    def test_resource_report_never_fabricates_unobserved_motion_distance(self):
        from gridfleet.energy import advance_energy_batch
        from gridfleet.metrics import fleet_resource_report
        world=WorldClockTests().setup_world();meter=world.meters['r1']
        trajectory=build_trajectory([(1,1),(1,2)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2)
        world.table.replace_at_stop('r1',trajectory,0);meter.transition('EMPTY_MOVE',0)
        mid=trajectory.segments[0].profile.time_at_distance(.4)
        advance_energy_batch(world.meters,mid,minimums={'r1':0,'r2':0})
        world.flow.advance_to(mid);world.table.advance_to(mid);world.inventory.advance_to(mid)
        reports={item.robot_id:item for item in fleet_resource_report(world)}
        self.assertFalse(reports['r1'].distance_complete)
        self.assertIsNone(reports['r1'].empty_distance_m);self.assertIsNone(reports['r1'].total_distance_m)
        self.assertTrue(reports['r2'].distance_complete);self.assertEqual(reports['r2'].total_distance_m,0)
