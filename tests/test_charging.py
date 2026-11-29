import unittest
from gridfleet.charging import ChargingCoordinator
from gridfleet.config import ScenarioConfig
from gridfleet.energy import Battery,ChargingStation,EnergyMeter
from gridfleet.flow import CargoFlow
from gridfleet.inventory_time import InventoryTimeline
from gridfleet.motion import build_trajectory
from gridfleet.reservations import ReservationTable
from gridfleet.storage import validate_temporal
from gridfleet.workload import Inbound,Outbound,Workload
from gridfleet.world_clock import WorldClock
from test_storage import MAP

class ChargingIntegrationTests(unittest.TestCase):
    def build(self,workload):
        flow=CargoFlow(MAP,workload,(),validate_temporal(MAP,()))
        table=ReservationTable(3,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        def trajectory(path,start=0):return build_trajectory(path,cell_size=1,acceleration=.5,deceleration=.5,max_speed=2,start_time=start)
        table.commit('r',trajectory([(1,0)]))
        meter=EnergyMeter(Battery(500,100),ScenarioConfig(),robot_id='r')
        station=ChargingStation('charge',500,warehouse_map=MAP)
        return flow,table,meter,station,trajectory
    def test_actual_cargo_blocks_charge_even_without_user_flag(self):
        w=Workload((Inbound('a',0,'in'),),(Outbound('a',0,'out'),),())
        flow,table,meter,station,_=self.build(w)
        flow.arrive('a',0);flow.admit('in',0);flow.lift_inbound('a','r',0,cross_dock=True)
        coordinator=ChargingCoordinator(flow,table,{'r':meter},{'charge':station})
        with self.assertRaises(ValueError):coordinator.enter('r','charge',0)
        self.assertIsNone(station.occupant)
    def test_charge_stop_exit_and_release_follow_real_clocks(self):
        flow,table,meter,station,trajectory=self.build(Workload((),(),()))
        coordinator=ChargingCoordinator(flow,table,{'r':meter},{'charge':station})
        world=WorldClock(flow,table,{'r':meter},InventoryTimeline(MAP))
        coordinator.enter('r','charge',0);coordinator.start('r','charge',0)
        world.advance(0,360,minimums={'r':0})
        budget=dict(task_wh=20,to_charger_wh=10,waiting_wh=1,reserve_fraction=.05,charger_reachable=True)
        coordinator.stop('r',360,exit_budget=budget)
        self.assertEqual(station.occupant,'r')
        with self.assertRaises(ValueError):coordinator.release_after_exit('r','charge',360,exit_budget=budget)
        route=trajectory([(1,0),(1,1)],360);table.replace_at_stop('r',route,360);meter.transition('EMPTY_MOVE',360)
        world.advance(360,route.end_time,minimums={'r':25});meter.transition('IDLE',route.end_time)
        end=route.end_time+.02;world.advance(route.end_time,end,minimums={'r':25})
        coordinator.release_after_exit('r','charge',end,exit_budget=budget)
        self.assertIsNone(station.occupant)

class ChargingCargoExclusionTests(unittest.TestCase):
    def test_robot_inside_station_cannot_be_assigned_cargo(self):
        w=Workload((Inbound('a',0,'in'),),(Outbound('a',0,'out'),),())
        flow,table,meter,station,_=ChargingIntegrationTests().build(w)
        coordinator=ChargingCoordinator(flow,table,{'r':meter},{'charge':station})
        coordinator.enter('r','charge',0)
        flow.arrive('a',0);flow.admit('in',0)
        with self.assertRaises(ValueError):flow.lift_inbound('a','r',0,cross_dock=True)
        self.assertEqual(flow.records['a'].state,'AT_INBOUND')
        self.assertEqual(flow.charging_robots['r'],'charge');flow.validate()

class ChargingMovementIntegrationTests(unittest.TestCase):
    def test_world_does_not_advance_through_moving_while_charging(self):
        from gridfleet.motion import Trajectory
        flow,table,meter,station,trajectory=ChargingIntegrationTests().build(Workload((),(),()))
        coordinator=ChargingCoordinator(flow,table,{'r':meter},{'charge':station})
        world=WorldClock(flow,table,{'r':meter},InventoryTimeline(MAP))
        coordinator.enter('r','charge',0);coordinator.start('r','charge',0)
        move=trajectory([(1,0),(1,1)],10);future=Trajectory(move.segments,move.initial,0)
        table.replace_at_stop('r',future,0)
        with self.assertRaises(ValueError):world.advance(0,11,minimums={'r':0})
        self.assertEqual((flow.time,table.now,meter.time),(0,0,0))
        self.assertEqual(meter.battery.remaining_wh,100);self.assertEqual(station.occupant,'r')

class ChargingStateConsistencyTests(unittest.TestCase):
    def test_handling_state_inside_station_cannot_advance(self):
        flow,table,meter,station,_=ChargingIntegrationTests().build(Workload((),(),()))
        coordinator=ChargingCoordinator(flow,table,{'r':meter},{'charge':station})
        world=WorldClock(flow,table,{'r':meter},InventoryTimeline(MAP))
        coordinator.enter('r','charge',0);meter.transition('LIFT',0)
        with self.assertRaises(ValueError):world.advance(0,1,minimums={'r':0})
        self.assertEqual(world.flow.time,0);self.assertEqual(station.occupant,'r')

class ChargingExitEventTests(unittest.TestCase):
    def test_exit_remains_occupied_until_real_envelope_clearance(self):
        from gridfleet.motion_execution import MotionExecution
        from gridfleet.shared_execution import SharedExecution
        flow,table,meter,station,trajectory=ChargingIntegrationTests().build(Workload((),(),()))
        coordinator=ChargingCoordinator(flow,table,{'r':meter},{'charge':station})
        world=WorldClock(flow,table,{'r':meter},InventoryTimeline(MAP))
        coordinator.enter('r','charge',0);coordinator.start('r','charge',0);world.advance(0,360,minimums={'r':25})
        budget=dict(task_wh=0,to_charger_wh=0,waiting_wh=0,reserve_fraction=.05,charger_reachable=True)
        plan,clearance=coordinator.plan_exit('r','charge',(1,1),360,exit_budget=budget)
        self.assertEqual(station.occupant,'r');self.assertEqual(flow.charging_robots,{'r':'charge'})
        with self.assertRaises(ValueError):coordinator.release_after_exit('r','charge',360,exit_budget=budget)
        motion=MotionExecution(world,'r',minimums={'r':25});runner=SharedExecution(world,[motion],minimums={'r':25})
        released=[]
        def clear(world,at,shared):
            coordinator.release_after_exit('r','charge',at,exit_budget=budget);released.append(at)
        runner.schedule_action(clearance,0,clear);runner.run()
        self.assertEqual(released,[clearance]);self.assertIsNone(station.occupant);self.assertEqual(flow.charging_robots,{})
        self.assertEqual(plan.trajectory.position_at(world.flow.time),(1.5,1.5))
    def test_failed_exit_budget_keeps_charging_and_original_plan(self):
        flow,table,meter,station,trajectory=ChargingIntegrationTests().build(Workload((),(),()))
        coordinator=ChargingCoordinator(flow,table,{'r':meter},{'charge':station})
        coordinator.enter('r','charge',0);coordinator.start('r','charge',0);old=table.get('r')
        budget=dict(task_wh=1000,to_charger_wh=0,waiting_wh=0,reserve_fraction=.05,charger_reachable=True)
        with self.assertRaises(ValueError):coordinator.plan_exit('r','charge',(1,1),0,exit_budget=budget)
        self.assertEqual(table.get('r'),old);self.assertEqual(meter.state,'CHARGING');self.assertEqual(station.occupant,'r')

class ScheduledChargingTests(unittest.TestCase):
    def test_real_20_to_90_percent_charge_uses_logical_events(self):
        from gridfleet.shared_execution import SharedExecution
        flow,table,meter,station,trajectory=ChargingIntegrationTests().build(Workload((),(),()))
        coordinator=ChargingCoordinator(flow,table,{'r':meter},{'charge':station})
        world=WorldClock(flow,table,{'r':meter},InventoryTimeline(MAP));runner=SharedExecution(world,[],minimums={'r':25})
        budget=dict(task_wh=20,to_charger_wh=10,waiting_wh=1,reserve_fraction=.05,charger_reachable=True)
        event=coordinator.schedule_charge(runner,'r','charge',0,target_soc=.9,exit_budget=budget)
        samples=[];runner.schedule_action(1000,1,lambda world,at,shared:samples.append(world.meters['r'].battery.remaining_wh))
        self.assertEqual(event.time,2520);runner.run()
        self.assertAlmostEqual(samples[0],100+500*1000/3600)
        self.assertAlmostEqual(meter.battery.remaining_wh,450);self.assertEqual(meter.state,'IDLE')
        self.assertEqual(station.occupant,'r');self.assertEqual(flow.charging_robots,{'r':'charge'})
