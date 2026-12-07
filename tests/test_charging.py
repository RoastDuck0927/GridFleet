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

class RealChargingQueueTests(unittest.TestCase):
    def test_two_vehicles_wait_fifo_until_actual_station_clearance(self):
        from gridfleet.charging_queue import ChargingQueue
        from gridfleet.motion_execution import MotionExecution
        from gridfleet.shared_execution import SharedExecution
        from gridfleet.world_transactions import WorldTransactions
        from test_fleet_motion import MAP as OPEN_MAP
        conf=ScenarioConfig();flow=CargoFlow(OPEN_MAP,Workload((),(),()),(),validate_temporal(OPEN_MAP,()))
        table=ReservationTable(4,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=OPEN_MAP)
        def build(cell):return build_trajectory([cell],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2)
        table.commit('r1',build((2,2)));table.commit('r2',build((0,2)))
        meters={r:EnergyMeter(Battery(500,100),conf,robot_id=r) for r in ('r1','r2')}
        world=WorldClock(flow,table,meters,InventoryTimeline(OPEN_MAP));tx=WorldTransactions(world)
        station=ChargingStation('charge',500,warehouse_map=OPEN_MAP)
        coordinator=ChargingCoordinator(flow,table,meters,{'charge':station});queue=ChargingQueue(tx,coordinator)
        queue.request('r1','charge',0);queue.request('r2','charge',0)
        with self.assertRaises(ValueError):tx.plan_empty_trip('r2',(2,0),0,to_charger_wh=0,waiting_wh=0,charger_reachable=True,charging_request_station='charge')
        with self.assertRaises(ValueError):tx.plan_empty_trip('r2',(0,3),0,to_charger_wh=0,waiting_wh=0,charger_reachable=True)
        robot,plan=queue.grant_next('charge',0);self.assertEqual(robot,'r1')
        with self.assertRaises(ValueError):queue.arrive('r1','charge',0)
        self.assertEqual(queue.grants,{'charge':'r1'})
        with self.assertRaises(ValueError):tx.plan_empty_trip('r1',(2,0),0,to_charger_wh=0,waiting_wh=0,charger_reachable=True,charging_request_station='charge')
        with self.assertRaises(ValueError):queue.grant_next('charge',0)
        with self.assertRaises(ValueError):queue.cancel_waiting('r1','charge',0)
        motion=MotionExecution(world,'r1',minimums={'r1':25,'r2':25});runner=SharedExecution(world,[motion],minimums={'r1':25,'r2':25})
        queue.bind_runner(runner,base_minimums={'r1':25,'r2':25});runner.run();queue.arrive('r1','charge',world.flow.time)
        self.assertEqual(station.occupant,'r1');self.assertEqual(tuple(queue.queues['charge']),('r2',))
        runner=SharedExecution(world,[],minimums={'r1':25,'r2':25})
        queue.bind_runner(runner,base_minimums={'r1':25,'r2':25})
        budget=dict(task_wh=0,to_charger_wh=1,waiting_wh=0,reserve_fraction=.05,charger_reachable=True)
        coordinator.start('r1','charge',world.flow.time)
        # The real power ledger and shared clock determine charge completion.
        stop_at=world.flow.time+meters['r1'].battery.charge_time_to(.9,station.power_w)
        runner.schedule_action(stop_at,0,lambda current,when,shared:coordinator.stop('r1',when,exit_budget=budget))
        runner.run()
        with self.assertRaises(ValueError):queue.grant_next('charge',world.flow.time)
        plan,clearance=coordinator.plan_exit('r1','charge',(1,0),world.flow.time,exit_budget=budget)
        exit_motion=MotionExecution(world,'r1',minimums={'r1':25,'r2':25})
        runner=SharedExecution(world,[exit_motion],minimums={'r1':25,'r2':25})
        queue.bind_runner(runner,base_minimums={'r1':25,'r2':25})
        runner.schedule_action(clearance,0,lambda current,when,shared:coordinator.release_after_exit('r1','charge',when,exit_budget=budget))
        runner.run();self.assertIsNone(station.occupant)
        robot,plan2=queue.grant_next('charge',world.flow.time);self.assertEqual(robot,'r2')
        motion=MotionExecution(world,'r2',minimums={'r1':25,'r2':25});runner=SharedExecution(world,[motion],minimums={'r1':25,'r2':25})
        queue.bind_runner(runner,base_minimums={'r1':25,'r2':25});runner.run();queue.arrive('r2','charge',world.flow.time)
        self.assertEqual(station.occupant,'r2');self.assertEqual(flow.charging_requests,{})
        self.assertEqual(flow.charging_robots,{'r2':'charge'})
    def test_stale_grant_version_blocks_clock_and_station_entry(self):
        from gridfleet.charging_queue import ChargingQueue
        from gridfleet.world_transactions import WorldTransactions
        from test_fleet_motion import MAP as OPEN_MAP
        conf=ScenarioConfig();flow=CargoFlow(OPEN_MAP,Workload((),(),()),(),validate_temporal(OPEN_MAP,()))
        table=ReservationTable(4,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=OPEN_MAP)
        stationary=build_trajectory([(2,2)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2)
        table.commit('r',stationary);meter=EnergyMeter(Battery(500,100),conf,robot_id='r')
        world=WorldClock(flow,table,{'r':meter},InventoryTimeline(OPEN_MAP));tx=WorldTransactions(world)
        station=ChargingStation('charge',500,warehouse_map=OPEN_MAP);coord=ChargingCoordinator(flow,table,{'r':meter},{'charge':station})
        queue=ChargingQueue(tx,coord);queue.request('r','charge',0);queue.grant_next('charge',0)
        table.replace_at_stop('r',stationary,0)
        with self.assertRaisesRegex(ValueError,'charging approach reservation version'):
            world.advance(0,1,minimums={'r':25})
        with self.assertRaises(ValueError):queue.arrive('r','charge',0)
        self.assertEqual(world.flow.time,0);self.assertIsNone(station.occupant);self.assertEqual(queue.grants,{'charge':'r'})
    def test_waiting_robot_cannot_take_cargo(self):
        from gridfleet.charging_queue import ChargingQueue
        from gridfleet.world_transactions import WorldTransactions
        w=Workload((Inbound('a',0,'in'),),(Outbound('a',0,'out'),),())
        flow,table,meter,station,trajectory=ChargingIntegrationTests().build(w)
        world=WorldClock(flow,table,{'r':meter},InventoryTimeline(MAP));coord=ChargingCoordinator(flow,table,{'r':meter},{'charge':station})
        queue=ChargingQueue(WorldTransactions(world),coord);queue.request('r','charge',0)
        flow.arrive('a',0);flow.admit('in',0)
        with self.assertRaises(ValueError):flow.lift_inbound('a','r',0,cross_dock=True)
        self.assertEqual(flow.records['a'].state,'AT_INBOUND');self.assertEqual(flow.charging_requests,{'r':'charge'})
    def test_waiting_queue_stops_before_losing_charger_reachability(self):
        from gridfleet.charging_queue import ChargingQueue
        from gridfleet.shared_execution import SharedExecution
        from gridfleet.world_transactions import WorldTransactions
        from test_fleet_motion import MAP as OPEN_MAP
        conf=ScenarioConfig(idle_power=1000);flow=CargoFlow(OPEN_MAP,Workload((),(),()),(),validate_temporal(OPEN_MAP,()))
        table=ReservationTable(4,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=OPEN_MAP)
        table.commit('r',build_trajectory([(2,2)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2))
        meter=EnergyMeter(Battery(500,25.5),conf,robot_id='r');world=WorldClock(flow,table,{'r':meter},InventoryTimeline(OPEN_MAP))
        station=ChargingStation('charge',500,warehouse_map=OPEN_MAP);coord=ChargingCoordinator(flow,table,{'r':meter},{'charge':station})
        queue=ChargingQueue(WorldTransactions(world),coord);queue.request('r','charge',0)
        runner=SharedExecution(world,[],minimums={'r':25});queue.bind_runner(runner,base_minimums={'r':25})
        runner.schedule_action(5,0,lambda current,when,shared:None)
        with self.assertRaises(ValueError):runner.run()
        self.assertEqual(world.flow.time,0);self.assertEqual(meter.battery.remaining_wh,25.5)
        self.assertEqual(tuple(queue.queues['charge']),('r',));self.assertIsNone(station.occupant)
    def test_failed_approach_keeps_fifo_request_and_original_reservation(self):
        from gridfleet.charging_queue import ChargingQueue
        from gridfleet.world_transactions import WorldTransactions
        conf=ScenarioConfig();flow=CargoFlow(MAP,Workload((),(),()),(),validate_temporal(MAP,()))
        table=ReservationTable(3,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        def stop(cell):return build_trajectory([cell],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2)
        table.commit('r1',stop((1,2)));table.commit('r2',stop((1,1)))
        meters={r:EnergyMeter(Battery(500,100),conf,robot_id=r) for r in ('r1','r2')}
        world=WorldClock(flow,table,meters,InventoryTimeline(MAP));station=ChargingStation('charge',500,warehouse_map=MAP)
        queue=ChargingQueue(WorldTransactions(world),ChargingCoordinator(flow,table,meters,{'charge':station}))
        queue.request('r1','charge',0);old=table.get('r1')
        with self.assertRaises(ValueError):queue.grant_next('charge',0)
        self.assertEqual(table.get('r1'),old);self.assertEqual(tuple(queue.queues['charge']),('r1',))
        self.assertEqual(queue.grants,{});self.assertEqual(flow.charging_requests,{'r1':'charge'})
        self.assertEqual(flow.charging_grant_versions,{});flow.validate()
    def test_other_entry_is_blocked_while_station_approach_is_granted(self):
        from gridfleet.charging_queue import ChargingQueue
        from gridfleet.world_transactions import WorldTransactions
        from test_fleet_motion import MAP as OPEN_MAP
        conf=ScenarioConfig();flow=CargoFlow(OPEN_MAP,Workload((),(),()),(),validate_temporal(OPEN_MAP,()))
        table=ReservationTable(4,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=OPEN_MAP)
        def stop(cell):return build_trajectory([cell],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2)
        table.commit('r1',stop((2,2)));table.commit('r2',stop((0,3)))
        meters={r:EnergyMeter(Battery(500,100),conf,robot_id=r) for r in ('r1','r2')}
        world=WorldClock(flow,table,meters,InventoryTimeline(OPEN_MAP));station=ChargingStation('charge',500,warehouse_map=OPEN_MAP)
        coord=ChargingCoordinator(flow,table,meters,{'charge':station});queue=ChargingQueue(WorldTransactions(world),coord)
        queue.request('r1','charge',0);queue.grant_next('charge',0)
        with self.assertRaisesRegex(ValueError,'unavailable'):coord.enter('r2','charge',0)
        self.assertEqual(queue.grants,{'charge':'r1'});self.assertIsNone(station.occupant)

class AutomaticFleetChargingTests(unittest.TestCase):
    def test_two_low_energy_robots_charge_fifo_and_clear_station(self):
        from gridfleet.fleet_charging import FleetChargingRunner
        from test_fleet_motion import MAP as OPEN_MAP
        conf=ScenarioConfig();flow=CargoFlow(OPEN_MAP,Workload((),(),()),(),validate_temporal(OPEN_MAP,()))
        table=ReservationTable(4,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=OPEN_MAP)
        def stop(cell):return build_trajectory([cell],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2)
        table.commit('r1',stop((2,2)));table.commit('r2',stop((0,2)))
        meters={r:EnergyMeter(Battery(500,100),conf,robot_id=r) for r in ('r1','r2')}
        world=WorldClock(flow,table,meters,InventoryTimeline(OPEN_MAP));runner=FleetChargingRunner(world,['r1','r2'])
        self.assertEqual(runner.run(),'COMPLETED');self.assertEqual([x[0] for x in runner.sessions],['r1','r2'])
        from gridfleet.motion import Trajectory
        from test_continuous_oracle import analytic_collision
        histories=[Trajectory(tuple(s for path in runner.paths[r] for s in path.segments),runner.initial_positions[r],0) for r in runner.robots]
        self.assertFalse(analytic_collision(histories[0],histories[1],.4,.4))
        self.assertLessEqual(runner.sessions[0][3],runner.sessions[1][2])
        self.assertTrue(all(abs(after-before-conf.charging_power*(end-start)/3600)<1e-7 for _,_,start,end,before,after in runner.sessions))
        self.assertTrue(all(m.battery.soc>conf.charge_low for m in meters.values()))
        self.assertEqual(flow.charging_requests,{});self.assertEqual(flow.charging_grants,{})
        self.assertEqual(flow.charging_robots,{});self.assertTrue(all(s.occupant is None for s in runner.coordinator.stations.values()))
    def test_lower_energy_new_request_charges_first_with_safe_waits(self):
        from gridfleet.fleet_charging import FleetChargingRunner
        from test_fleet_motion import MAP as OPEN_MAP
        from gridfleet.motion import Trajectory
        from test_continuous_oracle import analytic_collision
        conf=ScenarioConfig();flow=CargoFlow(OPEN_MAP,Workload((),(),()),(),validate_temporal(OPEN_MAP,()))
        table=ReservationTable(4,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=OPEN_MAP)
        def stop(cell):return build_trajectory([cell],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2)
        table.commit('r1',stop((2,2)));table.commit('r2',stop((0,2)))
        meters={r:EnergyMeter(Battery(500,energy),conf,robot_id=r) for r,energy in (('r1',100),('r2',30))}
        world=WorldClock(flow,table,meters,InventoryTimeline(OPEN_MAP));fleet=FleetChargingRunner(world,['r1','r2'])
        observed=[]
        fleet.runner.add_after_batch(lambda current,at,runner:observed.extend((r,m.battery.remaining_wh) for r,m in current.meters.items()))
        self.assertEqual(fleet.run(),'COMPLETED');self.assertEqual([item[0] for item in fleet.sessions],['r2','r1'])
        self.assertTrue(all(energy>=conf.energy_reserve*conf.battery_capacity_wh for _,energy in observed))
        histories=[Trajectory(tuple(s for path in fleet.paths[r] for s in path.segments),fleet.initial_positions[r],0) for r in fleet.robots]
        self.assertFalse(analytic_collision(histories[0],histories[1],.4,.4))
        self.assertEqual(flow.charging_requests,{});self.assertEqual(flow.charging_robots,{})
        flow.validate()
    def test_two_stations_can_charge_vehicles_concurrently(self):
        from gridfleet.fleet_charging import FleetChargingRunner
        from gridfleet.map import WarehouseMap
        from gridfleet.motion import Trajectory
        from test_continuous_oracle import analytic_collision
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,
            'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','CAAAAAC'],
            'facilities':[{'id':'in','row':0,'col':0,'type':'INBOUND'},
                          {'id':'out','row':0,'col':6,'type':'OUTBOUND'},
                          {'id':'left','row':4,'col':0,'type':'CHARGING'},
                          {'id':'right','row':4,'col':6,'type':'CHARGING'}]})
        conf=ScenarioConfig();flow=CargoFlow(warehouse,Workload((),(),()),(),validate_temporal(warehouse,()))
        table=ReservationTable(5,7,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=warehouse)
        def stop(cell):return build_trajectory([cell],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2)
        table.commit('r1',stop((3,1)));table.commit('r2',stop((3,5)))
        meters={r:EnergyMeter(Battery(500,100),conf,robot_id=r) for r in ('r1','r2')}
        world=WorldClock(flow,table,meters,InventoryTimeline(warehouse));runner=FleetChargingRunner(world,['r1','r2'])
        self.assertEqual(runner.run(),'COMPLETED');self.assertEqual({session[1] for session in runner.sessions},{'left','right'})
        a,b=runner.sessions;self.assertLess(max(a[2],b[2]),min(a[3],b[3]))
        histories=[Trajectory(tuple(s for path in runner.paths[r] for s in path.segments),runner.initial_positions[r],0) for r in runner.robots]
        self.assertFalse(analytic_collision(histories[0],histories[1],.4,.4))
    def test_safe_early_stop_invalidates_old_charge_completion(self):
        from gridfleet.fleet_charging import FleetChargingRunner
        from test_fleet_motion import MAP as OPEN_MAP
        conf=ScenarioConfig();flow=CargoFlow(OPEN_MAP,Workload((),(),()),(),validate_temporal(OPEN_MAP,()))
        table=ReservationTable(4,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=OPEN_MAP)
        table.commit('r',build_trajectory([(2,2)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2))
        meter=EnergyMeter(Battery(500,100),conf,robot_id='r');world=WorldClock(flow,table,{'r':meter},InventoryTimeline(OPEN_MAP))
        fleet=FleetChargingRunner(world,['r'])
        budget=dict(task_wh=0,to_charger_wh=1,waiting_wh=0,reserve_fraction=.05,charger_reachable=True)
        def interrupt(current,at,runner):fleet.coordinator.stop('r',at,exit_budget=budget)
        fleet.runner.schedule_action(500,0,interrupt)
        self.assertEqual(fleet.run(),'COMPLETED');self.assertEqual(len(fleet.sessions),1)
        self.assertAlmostEqual(fleet.sessions[0][3],500);self.assertLess(fleet.sessions[0][5],450)
        self.assertLess(world.flow.time,1000);self.assertEqual(flow.charging_robots,{})
    def test_unsafe_early_stop_keeps_original_charge_event(self):
        from gridfleet.fleet_charging import FleetChargingRunner
        from test_fleet_motion import MAP as OPEN_MAP
        conf=ScenarioConfig();flow=CargoFlow(OPEN_MAP,Workload((),(),()),(),validate_temporal(OPEN_MAP,()))
        table=ReservationTable(4,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=OPEN_MAP)
        table.commit('r',build_trajectory([(2,2)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2))
        meter=EnergyMeter(Battery(500,100),conf,robot_id='r');world=WorldClock(flow,table,{'r':meter},InventoryTimeline(OPEN_MAP))
        fleet=FleetChargingRunner(world,['r']);seen=[]
        budget=dict(task_wh=1000,to_charger_wh=1,waiting_wh=0,reserve_fraction=.05,charger_reachable=True)
        def interrupt(current,at,runner):
            with self.assertRaises(ValueError):fleet.coordinator.stop('r',at,exit_budget=budget)
            seen.append(meter.state)
        fleet.runner.schedule_action(100,0,interrupt)
        self.assertEqual(fleet.run(),'COMPLETED');self.assertEqual(seen,['CHARGING'])
        self.assertAlmostEqual(fleet.sessions[0][5],450);self.assertEqual(flow.charging_robots,{})

    def test_attach_to_running_clock_and_add_later_charging_job(self):
        from gridfleet.fleet_charging import FleetChargingRunner
        from gridfleet.shared_execution import SharedExecution
        from test_fleet_motion import MAP as OPEN_MAP
        conf=ScenarioConfig();flow=CargoFlow(OPEN_MAP,Workload((),(),()),(),validate_temporal(OPEN_MAP,()))
        table=ReservationTable(4,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=OPEN_MAP)
        def stop(cell):return build_trajectory([cell],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2)
        table.commit('r1',stop((2,2)));table.commit('r2',stop((0,2)))
        meters={'r1':EnergyMeter(Battery(500,100),conf,robot_id='r1'),
                'r2':EnergyMeter(Battery(500,300),conf,robot_id='r2')}
        world=WorldClock(flow,table,meters,InventoryTimeline(OPEN_MAP))
        shared=SharedExecution(world,[],minimums={'r1':25,'r2':25});fleets=[]
        def attach(current,at,runner):fleets.append(FleetChargingRunner(current,['r1'],runner=runner))
        def reject_partial(current,at,runner):
            with self.assertRaises(ValueError):fleets[0].add_robots(['r2','r1'],at)
            self.assertNotIn('r2',fleets[0].phase)
            self.assertNotIn('r2',fleets[0].paths)
        def add(current,at,runner):fleets[0].add_robots(['r2'],at)
        shared.schedule_action(1,20,attach);shared.schedule_action(10,20,reject_partial)
        shared.schedule_action(2000,20,add);shared.run()
        fleet=fleets[0]
        phase_before=dict(fleet.phase)
        with self.assertRaises(ValueError):fleet.add_robots(['r1'],world.flow.time)
        self.assertEqual(fleet.phase,phase_before)
        self.assertEqual([session[0] for session in fleet.sessions],['r1','r2'])
        self.assertTrue(all(state=='DONE' for state in fleet.phase.values()))
        self.assertTrue(all(after>before for _,_,_,_,before,after in fleet.sessions))
        self.assertEqual(flow.charging_requests,{});self.assertEqual(flow.charging_robots,{})

class FleetChargingPauseTests(unittest.TestCase):
    def test_real_charging_pauses_and_resumes_without_early_stop(self):
        from gridfleet.fleet_charging import FleetChargingRunner
        from test_fleet_motion import MAP as OPEN_MAP
        c=ScenarioConfig();flow=CargoFlow(OPEN_MAP,Workload((),(),()),(),validate_temporal(OPEN_MAP,()))
        table=ReservationTable(4,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=OPEN_MAP)
        table.commit('r',build_trajectory([(2,2)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2))
        meter=EnergyMeter(Battery(500,100),c,robot_id='r');world=WorldClock(flow,table,{'r':meter},InventoryTimeline(OPEN_MAP))
        fleet=FleetChargingRunner(world,['r']);fleet.runner.schedule_action(100,20,lambda world,at,shared:shared.engine.pause())
        self.assertEqual(fleet.run(),'PAUSED');self.assertEqual(world.flow.time,100)
        self.assertEqual(meter.state,'CHARGING');self.assertEqual(len(fleet.sessions),0)
        paused=meter.battery.remaining_wh
        with self.assertRaises(ValueError):fleet.run()
        self.assertEqual(meter.battery.remaining_wh,paused)
        fleet.runner.engine.resume();self.assertEqual(fleet.run(),'COMPLETED')
        self.assertEqual(len(fleet.sessions),1);self.assertAlmostEqual(fleet.sessions[0][5],450)
        from gridfleet.metrics import fleet_resource_report
        report=fleet_resource_report(world)[0];session=fleet.sessions[0]
        self.assertAlmostEqual(dict(report.state_seconds)['CHARGING'],session[3]-session[2])
        self.assertAlmostEqual(report.charged_wh,session[5]-session[4])
        self.assertAlmostEqual(report.charging_fraction,(session[3]-session[2])/world.flow.time)
        self.assertEqual(report.productive_utilization,0)
        self.assertEqual(flow.charging_robots,{})
