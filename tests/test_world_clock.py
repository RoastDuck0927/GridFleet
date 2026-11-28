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
