import unittest
from gridfleet.energy import Battery, energy_for

class EnergyTests(unittest.TestCase):
    def test_power_and_charge_time(self):
        b=Battery(500,100)
        self.assertAlmostEqual(b.charge_time_to(.9,500),2520)
        self.assertEqual(b.charge(500,2520).remaining_wh,450)
        self.assertEqual(energy_for(150,3600),150)
    def test_budget_and_bounds(self):
        b=Battery(500,100)
        self.assertTrue(b.can_accept(40,20,15,.05,charger_reachable=True))
        self.assertFalse(b.can_accept(40,20,15.01,.05,charger_reachable=True))
        self.assertFalse(b.can_accept(0,0,0,.05,charger_reachable=False))
        with self.assertRaises(ValueError): b.consume(101)
        with self.assertRaises(ValueError): b.charge(500,3000)
        with self.assertRaises(ValueError): Battery(500,-.001)
        with self.assertRaises(ValueError): energy_for(-1,1)

class EnergyOverflowTests(unittest.TestCase):
    def test_overflow_is_not_reported_as_valid_energy(self):
        with self.assertRaises(ValueError): energy_for(1e308,1e308)

class ChargingStationTests(unittest.TestCase):
    def test_exclusive_empty_and_release_only_after_exit(self):
        from gridfleet.motion import build_trajectory
        from gridfleet.energy import EnergyMeter
        from gridfleet.config import ScenarioConfig
        station,table=station_fixture()
        with self.assertRaises(ValueError):station.enter('r',loaded=True,table=table,at=0)
        station.enter('r',loaded=False,table=table,at=0)
        with self.assertRaises(ValueError):station.enter('other',loaded=False,table=table,at=0)
        meter=EnergyMeter(Battery(500,50),ScenarioConfig(),robot_id='r')
        meter.transition('CHARGING',0,station=station,loaded=False,table=table)
        budget=dict(task_wh=20,to_charger_wh=10,waiting_wh=1,reserve_fraction=.05,charger_reachable=True)
        meter.transition('IDLE',360,exit_budget=budget);table.advance_to(360)
        with self.assertRaises(ValueError):station.release_after_exit('r',meter,table=table,at=360,loaded=False,**budget)
        with self.assertRaises(ValueError):meter.transition('LOADED_MOVE',360)
        leave=build_trajectory([(1,0),(1,1)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2,start_time=360)
        table.replace_at_stop('r',leave,360);meter.transition('EMPTY_MOVE',360)
        at=leave.end_time+.02;table.advance_to(at);meter.advance_to(at)
        station.release_after_exit('r',meter,table=table,at=at,loaded=False,**budget)
        self.assertIsNone(station.occupant)

class ChargerSelectionTests(unittest.TestCase):
    def test_wait_and_arrival_energy_affect_station_choice(self):
        from gridfleet.energy import ChargerOption, select_charger
        b=Battery(500,100)
        options=(ChargerOption('near',10,1000,500,True),ChargerOption('far',100,0,500,True),
                 ChargerOption('unreachable',1,0,500,False))
        choice=select_charger(b,options,empty_power_w=100,idle_power_w=10,reserve_fraction=.05,target_soc=.9)
        self.assertEqual(choice.id,'far')
        self.assertAlmostEqual(choice.travel_energy_wh,100*100/3600)
        self.assertIsNone(select_charger(Battery(500,25),options,empty_power_w=100,idle_power_w=10,reserve_fraction=.05,target_soc=.9))
    def test_trajectory_includes_turn_and_operation_energy(self):
        from gridfleet.motion import build_trajectory
        from gridfleet.energy import trajectory_energy
        t=build_trajectory([(1,1),(1,2),(2,2)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2,direction_change_time=3)
        expected=(sum(s.profile.duration for s in t.segments)*100+3*10+2*200)/3600
        self.assertAlmostEqual(trajectory_energy(t,move_power_w=100,idle_power_w=10,operation_power_w=200,operation_seconds=2),expected)

class ThresholdTests(unittest.TestCase):
    def test_fixed_threshold_includes_boundary(self):
        from gridfleet.energy import charge_required
        self.assertTrue(charge_required(Battery(500,100)))
        self.assertFalse(charge_required(Battery(500,101)))
        with self.assertRaises(ValueError):charge_required(Battery(500,100),float('nan'))

class ConservativePowerTests(unittest.TestCase):
    def test_route_budget_never_underestimates_idle_power(self):
        from gridfleet.energy import ChargerOption,select_charger
        choice=select_charger(Battery(500,100),(ChargerOption('c',3600,0,500,True),),
             empty_power_w=10,idle_power_w=100,reserve_fraction=0,target_soc=.9)
        self.assertEqual(choice.travel_energy_wh,100)

class ChargerPathTests(unittest.TestCase):
    def test_real_empty_path_and_wait_drive_station_choice(self):
        from gridfleet.energy import choose_charger_route
        from gridfleet.map import WarehouseMap
        from gridfleet.config import ScenarioConfig
        m=WarehouseMap.from_dict({'schemaVersion':1,'rows':3,'cols':5,'cellSizeMeters':1,
            'grid':['IAAAO','ASSSA','CACAA'],
            'facilities':[{'id':'i','row':0,'col':0,'type':'INBOUND'},
              {'id':'o','row':0,'col':4,'type':'OUTBOUND'},
              {'id':'c1','row':2,'col':0,'type':'CHARGING'},
              {'id':'c2','row':2,'col':2,'type':'CHARGING'}]})
        result=choose_charger_route(m,(1,4),Battery(500,100),ScenarioConfig(),start_time=5,
                                    estimated_waits={'c1':0,'c2':2000})
        self.assertEqual(result.station_id,'c1')
        self.assertEqual(result.path[0],(1,4));self.assertEqual(result.path[-1],(2,0))
        self.assertGreater(result.travel_energy_wh,0)
        self.assertIsNone(choose_charger_route(m,(1,4),Battery(500,25),ScenarioConfig(),start_time=5,
                                    estimated_waits={'c1':0,'c2':0}))

class RuntimeEnergyTests(unittest.TestCase):
    def test_piecewise_power_and_refusal_are_atomic(self):
        from gridfleet.energy import EnergyMeter
        from gridfleet.config import ScenarioConfig
        meter=EnergyMeter(Battery(500,500),ScenarioConfig())
        meter.transition('LOADED_MOVE',10)
        meter.transition('WAIT',3610)
        self.assertAlmostEqual(meter.battery.remaining_wh,500-10*10/3600-150)
        previous=meter.battery
        with self.assertRaises(ValueError):meter.advance_to(3620,minimum_remaining_wh=previous.remaining_wh-.001)
        self.assertEqual(meter.battery,previous);self.assertEqual(meter.time,3610)
        with self.assertRaises(ValueError):meter.transition('INVALID',3620)
        self.assertEqual(meter.time,3610)

    def test_overcharge_is_rejected_not_clamped(self):
        from gridfleet.energy import EnergyMeter
        from gridfleet.config import ScenarioConfig
        station,table=station_fixture();station.enter('r',loaded=False,table=table,at=0)
        meter=EnergyMeter(Battery(500,499),ScenarioConfig(),robot_id='r');meter.transition('CHARGING',0,station=station,loaded=False,table=table)
        with self.assertRaises(ValueError):meter.advance_to(10)
        self.assertEqual(meter.battery.remaining_wh,499);self.assertEqual(meter.time,0)

class EnergyEventIntegrationTests(unittest.TestCase):
    def test_wait_budget_failure_stops_event_before_time_advances(self):
        from gridfleet.energy import EnergyMeter
        from gridfleet.config import ScenarioConfig
        from gridfleet.events import EventEngine
        meter=EnergyMeter(Battery(500,25.01),ScenarioConfig())
        engine=EventEngine(lambda e,x:None,advance=lambda before,after:meter.advance_to(after,minimum_remaining_wh=25))
        engine.schedule(10,0,'arrival');engine.start()
        with self.assertRaises(ValueError):engine.step()
        self.assertEqual(engine.status,'FAILED');self.assertEqual(engine.time,0)
        self.assertEqual(meter.time,0);self.assertEqual(meter.battery.remaining_wh,25.01)

class BatchEnergyTests(unittest.TestCase):
    def test_one_unsafe_robot_prevents_all_clock_and_energy_updates(self):
        from gridfleet.energy import EnergyMeter,advance_energy_batch
        from gridfleet.config import ScenarioConfig
        a=EnergyMeter(Battery(500,100),ScenarioConfig());b=EnergyMeter(Battery(500,25.01),ScenarioConfig())
        before=(a.battery,b.battery)
        with self.assertRaises(ValueError):advance_energy_batch({'a':a,'b':b},10,minimums={'a':25,'b':25})
        self.assertEqual((a.battery,b.battery),before);self.assertEqual((a.time,b.time),(0,0))
        advance_energy_batch({'a':a,'b':b},10,minimums={'a':0,'b':0})
        self.assertEqual((a.time,b.time),(10,10))
        self.assertAlmostEqual(a.battery.remaining_wh,100-100/3600)
    def test_duplicate_or_unsynchronized_meters_rejected(self):
        from gridfleet.energy import EnergyMeter,advance_energy_batch
        from gridfleet.config import ScenarioConfig
        a=EnergyMeter(Battery(500,100),ScenarioConfig());b=EnergyMeter(Battery(500,100),ScenarioConfig(),initial_time=1)
        with self.assertRaises(ValueError):advance_energy_batch({'a':a,'b':a},1)
        with self.assertRaises(ValueError):advance_energy_batch({'a':a,'b':b},2)

class MeterChargingSafetyTests(unittest.TestCase):
    def test_charging_requires_station_and_safe_exit(self):
        from gridfleet.energy import EnergyMeter,ChargingStation
        from gridfleet.config import ScenarioConfig
        station,table=station_fixture();meter=EnergyMeter(Battery(500,100),ScenarioConfig(),robot_id='r')
        with self.assertRaises(ValueError):meter.transition('CHARGING',0)
        station.enter('r',loaded=False,table=table,at=0)
        with self.assertRaises(ValueError):meter.transition('CHARGING',0,station=station,loaded=True,table=table)
        meter.transition('CHARGING',0,station=station,loaded=False,table=table)
        budget=dict(task_wh=20,to_charger_wh=10,waiting_wh=1,reserve_fraction=.05,charger_reachable=False)
        with self.assertRaises(ValueError):meter.transition('IDLE',360,exit_budget=budget)
        self.assertEqual(meter.time,0);self.assertEqual(station.occupant,'r')
        budget['charger_reachable']=True
        meter.transition('IDLE',360,exit_budget=budget)
        self.assertEqual(meter.battery.remaining_wh,150);self.assertEqual(station.occupant,'r')


def station_fixture():
    from gridfleet.energy import ChargingStation
    from gridfleet.motion import build_trajectory
    from gridfleet.reservations import ReservationTable
    from test_storage import MAP
    table=ReservationTable(3,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
    stop=build_trajectory([(1,0)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2)
    table.commit('r',stop)
    return ChargingStation('charge',500,warehouse_map=MAP),table

class ChargingMapTests(unittest.TestCase):
    def test_station_rejects_same_size_different_map(self):
        from gridfleet.energy import ChargingStation
        from gridfleet.map import WarehouseMap
        from gridfleet.motion import build_trajectory
        from gridfleet.reservations import ReservationTable
        from test_storage import MAP
        other=MAP.to_dict();other['grid'][1]='CAASSO'
        m2=WarehouseMap.from_dict(other)
        table=ReservationTable(3,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=m2)
        table.commit('r',build_trajectory([(1,0)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2))
        station=ChargingStation('charge',500,warehouse_map=MAP)
        with self.assertRaises(ValueError):station.enter('r',loaded=False,table=table,at=0)

class ChargingMovementTests(unittest.TestCase):
    def test_cannot_integrate_charge_during_reserved_motion(self):
        from gridfleet.energy import EnergyMeter
        from gridfleet.config import ScenarioConfig
        from gridfleet.motion import Trajectory,build_trajectory
        station,table=station_fixture();station.enter('r',loaded=False,table=table,at=0)
        meter=EnergyMeter(Battery(500,100),ScenarioConfig(),robot_id='r')
        meter.transition('CHARGING',0,station=station,loaded=False,table=table)
        moving=build_trajectory([(1,0),(1,1)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2,start_time=10)
        future=Trajectory(moving.segments,moving.initial,0)
        table.replace_at_stop('r',future,0)
        with self.assertRaises(ValueError):meter.advance_to(11)
        self.assertEqual(meter.time,0);self.assertEqual(meter.battery.remaining_wh,100)

class EnergyAccountingTests(unittest.TestCase):
    def test_actual_state_durations_and_energy_survive_failed_advance(self):
        from gridfleet.energy import EnergyMeter
        from gridfleet.config import ScenarioConfig
        meter=EnergyMeter(Battery(500,500),ScenarioConfig())
        meter.transition('EMPTY_MOVE',0);meter.advance_to(36)
        meter.transition('WAIT',36);meter.advance_to(72)
        self.assertAlmostEqual(meter.state_seconds['EMPTY_MOVE'],36)
        self.assertAlmostEqual(meter.state_seconds['WAIT'],36)
        self.assertAlmostEqual(meter.consumed_wh,1.1);self.assertEqual(meter.charged_wh,0)
        snapshot=meter._accounting_snapshot()
        with self.assertRaises(ValueError):meter.advance_to(100,minimum_remaining_wh=meter.battery.remaining_wh)
        self.assertEqual(meter._accounting_snapshot(),snapshot)
    def test_real_charging_records_input_separately_from_consumption(self):
        from gridfleet.energy import EnergyMeter
        from gridfleet.config import ScenarioConfig
        station,table=station_fixture();station.enter('r',loaded=False,table=table,at=0)
        meter=EnergyMeter(Battery(500,100),ScenarioConfig(),robot_id='r')
        meter.transition('CHARGING',0,station=station,loaded=False,table=table)
        meter.advance_to(360);table.advance_to(360)
        self.assertEqual(meter.state_seconds['CHARGING'],360)
        self.assertAlmostEqual(meter.charged_wh,50);self.assertEqual(meter.consumed_wh,0)
    def test_batch_commit_failure_rolls_back_all_accounting(self):
        from unittest.mock import patch
        from gridfleet.energy import EnergyMeter,advance_energy_batch
        from gridfleet.config import ScenarioConfig
        a=EnergyMeter(Battery(500,100),ScenarioConfig());b=EnergyMeter(Battery(500,100),ScenarioConfig())
        before={key:meter._accounting_snapshot() for key,meter in {'a':a,'b':b}.items()}
        with patch.object(b,'_commit_preview',side_effect=RuntimeError('injected accounting failure')):
            with self.assertRaises(RuntimeError):advance_energy_batch({'a':a,'b':b},10)
        self.assertEqual(a._accounting_snapshot(),before['a']);self.assertEqual(b._accounting_snapshot(),before['b'])
