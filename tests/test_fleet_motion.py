import unittest
from gridfleet.config import ScenarioConfig
from gridfleet.energy import Battery,EnergyMeter
from gridfleet.flow import CargoFlow
from gridfleet.inventory_time import InventoryTimeline
from gridfleet.map import WarehouseMap
from gridfleet.motion import build_trajectory
from gridfleet.motion_execution import FleetMotionExecution
from gridfleet.reservations import ReservationTable
from gridfleet.storage import validate_temporal
from gridfleet.workload import Workload
from gridfleet.world_clock import WorldClock

MAP=WarehouseMap.from_dict({'schemaVersion':1,'rows':4,'cols':6,'cellSizeMeters':1,
    'grid':['IAAAAA','AASAAO','CAAAAA','XXXXXX'],
    'facilities':[{'id':'in','row':0,'col':0,'type':'INBOUND'},
                  {'id':'out','row':1,'col':5,'type':'OUTBOUND'},
                  {'id':'charge','row':2,'col':0,'type':'CHARGING'}]})

class FleetMotionTests(unittest.TestCase):
    def prepare(self,short_second=False):
        flow=CargoFlow(MAP,Workload((),(),()),(),validate_temporal(MAP,()))
        table=ReservationTable(4,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        def build(path):return build_trajectory(path,cell_size=1,acceleration=.5,deceleration=.5,max_speed=2)
        table.commit('r1',build([(0,1)]));table.commit('r2',build([(2,1)]))
        p1=table.replace_at_stop('r1',build([(0,1),(0,2),(0,3),(0,4)]),0)
        p2=table.replace_at_stop('r2',build([(2,1),(2,2)] if short_second else [(2,1),(2,2),(2,3),(2,4)]),0)
        meters={r:EnergyMeter(Battery(500,500),ScenarioConfig(),robot_id=r) for r in ('r1','r2')}
        return WorldClock(flow,table,meters,InventoryTimeline(MAP)),p1,p2
    def test_two_robots_execute_at_same_logical_time(self):
        clock,p1,p2=self.prepare();execution=FleetMotionExecution(clock,['r1','r2'],minimums={'r1':25,'r2':25})
        end=execution.run()
        self.assertEqual(end,p1.trajectory.end_time);self.assertEqual(end,p2.trajectory.end_time)
        self.assertEqual(p1.trajectory.position_at(end),(0.5,4.5));self.assertEqual(p2.trajectory.position_at(end),(2.5,4.5))
        self.assertTrue(all(m.battery.remaining_wh<500 for m in clock.meters.values()))
        self.assertEqual(execution.engine.status,'COMPLETED')
    def test_shorter_route_finishes_while_other_robot_continues(self):
        clock,p1,p2=self.prepare(short_second=True)
        end=FleetMotionExecution(clock,['r1','r2'],minimums={'r1':25,'r2':25}).run()
        self.assertGreater(p1.trajectory.end_time,p2.trajectory.end_time)
        self.assertEqual(end,p1.trajectory.end_time);self.assertEqual(clock.meters['r2'].state,'IDLE')
    def test_one_unsafe_energy_floor_blocks_both(self):
        clock,p1,p2=self.prepare();execution=FleetMotionExecution(clock,['r1','r2'],minimums={'r1':25,'r2':500})
        with self.assertRaises(ValueError):execution.run()
        self.assertEqual(clock.flow.time,0);self.assertEqual(clock.meters['r1'].battery.remaining_wh,500)
        self.assertEqual(clock.meters['r2'].battery.remaining_wh,500)

class SharedExecutionTests(unittest.TestCase):
    def test_lift_continues_to_motion_while_another_vehicle_moves(self):
        from gridfleet.dstar import for_task
        from gridfleet.motion import Trajectory
        from gridfleet.motion_execution import MotionExecution
        from gridfleet.operation_execution import OperationExecution
        from gridfleet.shared_execution import SharedExecution
        from gridfleet.workload import Inbound,Outbound
        from gridfleet.world_transactions import WorldTransactions
        conf=ScenarioConfig();work=Workload((Inbound('a',0,'in'),),(Outbound('a',100,'out'),),())
        flow=CargoFlow(MAP,work,(),validate_temporal(MAP,()));flow.arrive('a',0);flow.admit('in',0);cell=flow.reserve('a',0).cell
        table=ReservationTable(4,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        def build(path,start=0):return build_trajectory(path,cell_size=1,acceleration=.5,deceleration=.5,max_speed=2,direction_change_time=1,start_time=start)
        table.commit('r1',build([(0,0)]));table.commit('r2',build([(2,1)]))
        p2=table.replace_at_stop('r2',build([(2,1),(2,2),(2,3),(2,4)]),0)
        meters={r:EnergyMeter(Battery(500,500),conf,robot_id=r) for r in ('r1','r2')}
        clock=WorldClock(flow,table,meters,InventoryTimeline(MAP));tx=WorldTransactions(clock)
        path=for_task(MAP,(0,0),cell,loaded=True,inventory=set(),allowed_facilities=frozenset({'in'})).path()
        move=build(path,conf.lift_time);future=Trajectory(move.segments,move.initial,0)
        plan=tx.begin_inbound_lift('a','r1',0,trajectory=future,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        floors={'r1':30,'r2':30}
        operation=OperationExecution(tx,'a','r1',minimums=floors,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        motion=MotionExecution(clock,'r2',minimums=floors)
        execution=SharedExecution(clock,[operation,motion],minimums=floors,continue_after_lift=True)
        end=execution.run()
        self.assertEqual(end,max(plan.trajectory.end_time,p2.trajectory.end_time))
        self.assertEqual(flow.carriers,{'r1':'a'});self.assertIsNone(flow.inbound_active['in'])
        self.assertEqual(plan.trajectory.position_at(end),((cell[0]+.5),(cell[1]+.5)))
        self.assertEqual(execution.engine.status,'COMPLETED')

class DeferredStopSafetyTests(unittest.TestCase):
    def test_future_pallet_blocks_indefinite_loaded_stop(self):
        from gridfleet.inventory_time import PalletInterval
        from gridfleet.workload import Inbound,Outbound
        from gridfleet.world_transactions import WorldTransactions
        conf=ScenarioConfig();work=Workload((Inbound('a',0,'in'),),(Outbound('a',100,'out'),),())
        flow=CargoFlow(MAP,work,(),validate_temporal(MAP,()));flow.arrive('a',0);flow.admit('in',0);flow.reserve('a',0);flow.lift_inbound('a','r',0)
        table=ReservationTable(4,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        def build(path):return build_trajectory(path,cell_size=1,acceleration=.5,deceleration=.5,max_speed=2,direction_change_time=1)
        table.commit('r',build([(1,1)]),half_row=.475,half_col=.475)
        plan=table.replace_at_stop('r',build([(1,1),(1,2),(0,2)]),0,half_row=.475,half_col=.475)
        timeline=InventoryTimeline(MAP);timeline.add(PalletInterval('future',(1,2),10))
        meter=EnergyMeter(Battery(500,500),conf,robot_id='r');clock=WorldClock(flow,table,{'r':meter},timeline)
        meter.transition('LOADED_MOVE',0);clock.advance(0,1,minimums={'r':30})
        with self.assertRaises(ValueError):WorldTransactions(clock).stop_after_current_segment('r',1,minimums={'r':30})
        self.assertEqual(clock.flow.time,1);self.assertEqual(table.get('r'),plan);self.assertEqual(flow.carriers,{'r':'a'})

class DynamicSharedExecutionTests(unittest.TestCase):
    def test_new_reservation_can_join_while_other_vehicle_is_moving(self):
        from gridfleet.motion_execution import MotionExecution
        from gridfleet.shared_execution import SharedExecution
        clock,p1,p2=FleetMotionTests().prepare(short_second=True);floors={'r1':25,'r2':25}
        first=[MotionExecution(clock,r,minimums=floors) for r in ('r1','r2')]
        shared=SharedExecution(clock,first,minimums=floors);shared.start()
        shared.step();shared.step()
        now=clock.flow.time
        self.assertEqual(now,p2.trajectory.end_time);self.assertLess(now,p1.trajectory.end_time)
        reverse=build_trajectory([(2,2),(2,1)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2,start_time=now)
        new_plan=clock.table.replace_at_stop('r2',reverse,now)
        shared.add(MotionExecution(clock,'r2',minimums=floors))
        end=shared.run()
        self.assertEqual(end,new_plan.trajectory.end_time);self.assertEqual(clock.meters['r1'].state,'IDLE')
        self.assertEqual(new_plan.trajectory.position_at(end),(2.5,1.5))

class ExternalEventsTests(unittest.TestCase):
    def test_future_arrival_and_release_are_processed_without_busy_wait(self):
        from gridfleet.shared_execution import SharedExecution
        from gridfleet.workload import Inbound,Outbound
        work=Workload((Inbound('a',5,'in'),),(Outbound('a',10,'out'),),())
        flow=CargoFlow(MAP,work,(),validate_temporal(MAP,()))
        table=ReservationTable(4,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        table.commit('r',build_trajectory([(1,1)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2))
        clock=WorldClock(flow,table,{'r':EnergyMeter(Battery(500,500),ScenarioConfig(),robot_id='r')},InventoryTimeline(MAP))
        observed=[];shared=SharedExecution(clock,[],minimums={'r':25})
        def arrival(world,at,runner):
            world.flow.arrive('a',at);world.flow.admit('in',at)
            observed.append((at,world.flow.records['a'].state))
        def release(world,at,runner):
            observed.append((at,at>=world.flow.records['a'].release_time))
        shared.schedule_action(5,0,arrival);shared.schedule_action(10,0,release)
        end=shared.run()
        self.assertEqual(end,10);self.assertEqual(observed,[(5.0,'AT_INBOUND'),(10.0,True)])
        self.assertEqual(len(shared.engine.processed),2)

class WorkloadEventTests(unittest.TestCase):
    def test_simultaneous_arrivals_remain_fifo_and_admit_after_actual_lift(self):
        from gridfleet.dstar import for_task
        from gridfleet.motion import Trajectory
        from gridfleet.operation_execution import OperationExecution
        from gridfleet.shared_execution import SharedExecution
        from gridfleet.workload import Inbound,Outbound
        from gridfleet.workload_events import WorkloadEvents
        from gridfleet.world_transactions import WorldTransactions
        conf=ScenarioConfig(lift_time=0)
        work=Workload((Inbound('a',5,'in'),Inbound('b',5,'in')),(Outbound('b',60,'out'),Outbound('a',50,'out')),())
        flow=CargoFlow(MAP,work,(),validate_temporal(MAP,()))
        table=ReservationTable(4,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        def build(path,start):return build_trajectory(path,cell_size=1,acceleration=.5,deceleration=.5,max_speed=2,direction_change_time=1,start_time=start)
        table.commit('r',build([(0,0)],0));clock=WorldClock(flow,table,{'r':EnergyMeter(Battery(500,500),conf,robot_id='r')},InventoryTimeline(MAP))
        shared=SharedExecution(clock,[],minimums={'r':30},continue_after_lift=True);events=WorkloadEvents(shared,work);tx=WorldTransactions(clock)
        def lift(world,at,runner):
            self.assertEqual(world.flow.inbound_active['in'],'a');self.assertEqual(tuple(world.flow.queues['in']),('b',))
            cell=world.flow.reserve('a',at).cell
            path=for_task(MAP,(0,0),cell,loaded=True,inventory=set(),allowed_facilities=frozenset({'in'})).path()
            move=build(path,at);trajectory=Trajectory(move.segments,move.initial,at)
            tx.begin_inbound_lift('a','r',at,trajectory=trajectory,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
            runner.add(OperationExecution(tx,'a','r',minimums={'r':30},to_charger_wh=5,waiting_wh=0,charger_reachable=True))
        shared.schedule_action(6,20,lift);shared.run()
        self.assertEqual(flow.inbound_active['in'],'b');self.assertEqual(flow.carriers,{'r':'a'})
        self.assertEqual([e for e in events.events if e[1]=='ARRIVE'],[(5.0,'ARRIVE','a'),(5.0,'ARRIVE','b')])
        self.assertIn((6.0,'ADMIT','b'),events.events)
    def test_crossdock_port_processing_departure_is_scheduled_at_real_time(self):
        from gridfleet.dstar import for_task
        from gridfleet.motion import Trajectory
        from gridfleet.operation_execution import OperationExecution
        from gridfleet.shared_execution import SharedExecution
        from gridfleet.workload import Inbound,Outbound
        from gridfleet.workload_events import WorkloadEvents
        from gridfleet.world_transactions import WorldTransactions
        conf=ScenarioConfig();work=Workload((Inbound('a',0,'in'),),(Outbound('a',0,'out'),),())
        flow=CargoFlow(MAP,work,(),validate_temporal(MAP,()))
        table=ReservationTable(4,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        def build(path,start):return build_trajectory(path,cell_size=1,acceleration=.5,deceleration=.5,max_speed=2,direction_change_time=1,start_time=start)
        table.commit('r',build([(0,0)],0));meter=EnergyMeter(Battery(500,500),conf,robot_id='r')
        clock=WorldClock(flow,table,{'r':meter},InventoryTimeline(MAP));tx=WorldTransactions(clock)
        shared=SharedExecution(clock,[],minimums={'r':30},continue_after_lift=True);events=WorkloadEvents(shared,work)
        def begin(world,at,runner):
            path=for_task(MAP,(0,0),(1,5),loaded=True,inventory=set(),allowed_facilities=frozenset({'in','out'})).path()
            move=build(path,at+conf.lift_time);trajectory=Trajectory(move.segments,move.initial,at)
            tx.begin_crossdock_lift('a','r',at,trajectory=trajectory,to_charger_wh=5,waiting_wh=0,charger_reachable=True,allow_unreserved=True)
            runner.add(OperationExecution(tx,'a','r',minimums={'r':30},to_charger_wh=5,waiting_wh=0,charger_reachable=True))
        def deliver(world,at,runner):
            if world.flow.records['a'].state=='CARRIED_OUTBOUND' and meter.state=='IDLE' and 'r' not in runner.members:
                tx.begin_delivery_drop('a','r',at,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
                runner.add(OperationExecution(tx,'a','r',minimums={'r':30},to_charger_wh=5,waiting_wh=0,charger_reachable=True))
        shared.schedule_action(0,20,begin);shared.add_after_batch(deliver);shared.run()
        cargo=flow.records['a'];self.assertEqual(cargo.state,'DEPARTED')
        self.assertEqual(cargo.departed_time,cargo.outbound_started+flow.processing_time)
        self.assertIn((cargo.departed_time,'DEPART','a'),events.events)

class DirectDispatcherTests(unittest.TestCase):
    def test_single_released_order_runs_autonomously_to_departure(self):
        from gridfleet.direct_dispatch import DirectCrossdockDispatcher
        from gridfleet.workload import Inbound,Outbound
        work=Workload((Inbound('a',5,'in'),),(Outbound('a',3,'out'),),())
        flow=CargoFlow(MAP,work,(),validate_temporal(MAP,()))
        table=ReservationTable(4,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        table.commit('r',build_trajectory([(0,0)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2))
        clock=WorldClock(flow,table,{'r':EnergyMeter(Battery(500,500),ScenarioConfig(),robot_id='r')},InventoryTimeline(MAP))
        dispatcher=DirectCrossdockDispatcher(clock,work)
        self.assertEqual(dispatcher.run(),'COMPLETED')
        cargo=flow.records['a'];self.assertEqual(cargo.state,'DEPARTED')
        self.assertGreaterEqual(cargo.outbound_started,cargo.release_time)
        self.assertEqual(cargo.departed_time,cargo.outbound_started+flow.processing_time)
        self.assertLess(clock.meters['r'].battery.remaining_wh,500)
        self.assertIn((cargo.departed_time,'DEPART','a'),dispatcher.workload_events.events)
    def test_out_of_scope_unreleased_order_is_rejected_before_execution(self):
        from gridfleet.direct_dispatch import DirectCrossdockDispatcher
        from gridfleet.workload import Inbound,Outbound
        work=Workload((Inbound('a',0,'in'),),(Outbound('a',3,'out'),),())
        flow=CargoFlow(MAP,work,(),validate_temporal(MAP,()))
        table=ReservationTable(4,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        table.commit('r',build_trajectory([(0,0)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2))
        clock=WorldClock(flow,table,{'r':EnergyMeter(Battery(500,500),ScenarioConfig(),robot_id='r')},InventoryTimeline(MAP))
        with self.assertRaises(ValueError):DirectCrossdockDispatcher(clock,work)
        self.assertEqual(flow.records['a'].state,'NOT_ARRIVED');self.assertEqual(flow.time,0)
    def test_waiting_that_requires_charging_is_rejected_before_time_advances(self):
        from gridfleet.direct_dispatch import DirectCrossdockDispatcher
        from gridfleet.workload import Inbound,Outbound
        work=Workload((Inbound('a',10,'in'),),(Outbound('a',0,'out'),),())
        flow=CargoFlow(MAP,work,(),validate_temporal(MAP,()))
        table=ReservationTable(4,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        table.commit('r',build_trajectory([(0,0)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2))
        clock=WorldClock(flow,table,{'r':EnergyMeter(Battery(500,100.01),ScenarioConfig(),robot_id='r')},InventoryTimeline(MAP))
        with self.assertRaisesRegex(ValueError,'charging is required'):
            DirectCrossdockDispatcher(clock,work)
        self.assertEqual(clock.flow.time,0);self.assertEqual(flow.records['a'].state,'NOT_ARRIVED')
    def test_robot_drives_to_inbound_before_autonomous_crossdock(self):
        from gridfleet.direct_dispatch import DirectCrossdockDispatcher
        from gridfleet.workload import Inbound,Outbound
        work=Workload((Inbound('a',0,'in'),),(Outbound('a',0,'out'),),())
        flow=CargoFlow(MAP,work,(),validate_temporal(MAP,()))
        table=ReservationTable(4,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        table.commit('r',build_trajectory([(2,2)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2))
        clock=WorldClock(flow,table,{'r':EnergyMeter(Battery(500,500),ScenarioConfig(),robot_id='r')},InventoryTimeline(MAP))
        dispatcher=DirectCrossdockDispatcher(clock,work)
        self.assertEqual(dispatcher.run(),'COMPLETED');self.assertEqual(flow.records['a'].state,'DEPARTED')
        processed=dispatcher.runner.engine.processed
        self.assertLess(next(e.time for e in processed if e.kind=='MOVE'),next(e.time for e in processed if e.kind=='CROSSDOCK_LIFT'))

class SingleOrderDispatcherTests(unittest.TestCase):
    def run_order(self,release,start=(0,0)):
        from gridfleet.single_order_dispatch import SingleOrderDispatcher
        from gridfleet.workload import Inbound,Outbound
        work=Workload((Inbound('a',0,'in'),),(Outbound('a',release,'out'),),())
        flow=CargoFlow(MAP,work,(),validate_temporal(MAP,()))
        table=ReservationTable(4,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        table.commit('r',build_trajectory([start],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2))
        clock=WorldClock(flow,table,{'r':EnergyMeter(Battery(500,500),ScenarioConfig(),robot_id='r')},InventoryTimeline(MAP))
        dispatcher=SingleOrderDispatcher(clock,work)
        self.assertEqual(dispatcher.run(),'COMPLETED');self.assertEqual(flow.records['a'].state,'DEPARTED')
        self.assertGreaterEqual(flow.records['a'].outbound_started,release)
        return clock,dispatcher
    def test_normal_storage_wait_and_formal_outbound(self):
        clock,dispatcher=self.run_order(100)
        cargo=clock.flow.records['a'];self.assertIsNotNone(cargo.stored_at);self.assertLess(cargo.stored_at,100)
        self.assertEqual(len(clock.inventory.intervals),1);self.assertGreaterEqual(clock.inventory.intervals[0].end,100)
    def test_release_during_inbound_transport_converts_without_storage(self):
        clock,dispatcher=self.run_order(1)
        self.assertIsNone(clock.flow.records['a'].stored_at);self.assertEqual(clock.inventory.intervals,())
    def test_already_released_direct_crossdock(self):
        clock,dispatcher=self.run_order(0)
        self.assertIsNone(clock.flow.records['a'].stored_at);self.assertEqual(clock.inventory.intervals,())
    def test_release_before_pickup_converts_reserved_order(self):
        clock,dispatcher=self.run_order(1,start=(2,2))
        self.assertIsNone(clock.flow.records['a'].stored_at);self.assertEqual(clock.inventory.intervals,())
    def test_low_initial_soc_charges_then_completes_real_order(self):
        from gridfleet.single_order_dispatch import SingleOrderDispatcher
        from gridfleet.workload import Inbound,Outbound
        work=Workload((Inbound('a',0,'in'),),(Outbound('a',0,'out'),),())
        flow=CargoFlow(MAP,work,(),validate_temporal(MAP,()))
        table=ReservationTable(4,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        table.commit('r',build_trajectory([(2,2)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2))
        meter=EnergyMeter(Battery(500,100),ScenarioConfig(),robot_id='r')
        clock=WorldClock(flow,table,{'r':meter},InventoryTimeline(MAP));dispatcher=SingleOrderDispatcher(clock,work)
        self.assertEqual(dispatcher.run(),'COMPLETED');self.assertEqual(flow.records['a'].state,'DEPARTED')
        self.assertGreater(flow.time,2520);self.assertGreater(meter.battery.remaining_wh,400)
        self.assertTrue(all(station.occupant is None for station in dispatcher.charging.stations.values()))
        self.assertEqual(flow.charging_robots,{})
    def test_long_wait_before_arrival_triggers_real_charging(self):
        from gridfleet.single_order_dispatch import SingleOrderDispatcher
        from gridfleet.workload import Inbound,Outbound
        work=Workload((Inbound('a',2000,'in'),),(Outbound('a',2000,'out'),),())
        flow=CargoFlow(MAP,work,(),validate_temporal(MAP,()))
        table=ReservationTable(4,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        table.commit('r',build_trajectory([(2,2)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2))
        conf=ScenarioConfig(idle_power=1000);meter=EnergyMeter(Battery(500,500),conf,robot_id='r')
        clock=WorldClock(flow,table,{'r':meter},InventoryTimeline(MAP));dispatcher=SingleOrderDispatcher(clock,work)
        self.assertEqual(dispatcher.run(),'COMPLETED');self.assertEqual(flow.records['a'].state,'DEPARTED')
        self.assertGreater(flow.time,3000);self.assertGreater(meter.battery.remaining_wh,300)
        self.assertTrue(all(station.occupant is None for station in dispatcher.charging.stations.values()))
    def test_long_storage_wait_charges_and_returns_for_outbound(self):
        from gridfleet.single_order_dispatch import SingleOrderDispatcher
        from gridfleet.workload import Inbound,Outbound
        work=Workload((Inbound('a',0,'in'),),(Outbound('a',2000,'out'),),())
        flow=CargoFlow(MAP,work,(),validate_temporal(MAP,()))
        table=ReservationTable(4,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        table.commit('r',build_trajectory([(0,0)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2))
        conf=ScenarioConfig(idle_power=1000);meter=EnergyMeter(Battery(500,500),conf,robot_id='r')
        clock=WorldClock(flow,table,{'r':meter},InventoryTimeline(MAP));dispatcher=SingleOrderDispatcher(clock,work)
        self.assertEqual(dispatcher.run(),'COMPLETED');self.assertEqual(flow.records['a'].state,'DEPARTED')
        self.assertIsNotNone(flow.records['a'].stored_at);self.assertGreater(flow.time,3000)
        self.assertGreaterEqual(clock.inventory.intervals[0].end,2000)
    def test_very_long_wait_runs_multiple_real_charging_sessions(self):
        from gridfleet.single_order_dispatch import SingleOrderDispatcher
        from gridfleet.workload import Inbound,Outbound
        work=Workload((Inbound('a',10000,'in'),),(Outbound('a',10000,'out'),),())
        flow=CargoFlow(MAP,work,(),validate_temporal(MAP,()))
        table=ReservationTable(4,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        table.commit('r',build_trajectory([(2,2)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2))
        conf=ScenarioConfig(idle_power=1000);meter=EnergyMeter(Battery(500,500),conf,robot_id='r')
        clock=WorldClock(flow,table,{'r':meter},InventoryTimeline(MAP));dispatcher=SingleOrderDispatcher(clock,work)
        self.assertEqual(dispatcher.run(),'COMPLETED');self.assertEqual(flow.records['a'].state,'DEPARTED')
        self.assertGreaterEqual(len(dispatcher.charge_sessions),2)
        for station,start,end,before,after in dispatcher.charge_sessions:
            self.assertAlmostEqual(after-before,conf.charging_power*(end-start)/3600,places=7)

class InitialOrderDispatcherTests(unittest.TestCase):
    def test_optimized_initial_pallet_runs_to_formal_outbound(self):
        from gridfleet.initial_order_dispatch import SingleInitialDispatcher
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.workload import Outbound
        work=Workload((),(Outbound('initial',100,'out'),),('initial',))
        initialized=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=1)))
        self.assertEqual(len(initialized.layout.evidence),1);self.assertGreater(initialized.layout.explored_candidates,0)
        cell=initialized.layout.stocks[0].cell;dispatcher=SingleInitialDispatcher(initialized)
        self.assertEqual(dispatcher.run(),'COMPLETED')
        cargo=initialized.flow.records['initial'];self.assertEqual(cargo.state,'DEPARTED')
        self.assertGreaterEqual(cargo.outbound_started,100);self.assertEqual(initialized.inventory_timeline.intervals[0].cell,cell)
        self.assertGreaterEqual(initialized.inventory_timeline.intervals[0].end,100)
    def test_optimized_initial_pallet_waits_while_low_soc_robot_charges(self):
        from gridfleet.initial_order_dispatch import SingleInitialDispatcher
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.workload import Outbound
        work=Workload((),(Outbound('initial',10,'out'),),('initial',))
        initialized=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=1,initial_soc=.2)))
        dispatcher=SingleInitialDispatcher(initialized);self.assertEqual(dispatcher.run(),'COMPLETED')
        self.assertEqual(initialized.flow.records['initial'].state,'DEPARTED')
        self.assertEqual(len(dispatcher.charge_sessions),1)
        self.assertGreaterEqual(initialized.inventory_timeline.intervals[0].end,10)

class SerialInitialDispatcherTests(unittest.TestCase):
    def exercise(self,strategy):
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.serial_initial_dispatch import SerialInitialDispatcher
        from gridfleet.workload import Outbound
        from test_storage import MAP as LINE_MAP
        work=Workload((),(Outbound('early',0,'out'),Outbound('middle',30,'out'),Outbound('late',60,'out')),('early','middle','late'))
        initialized=initialize(Scenario.create(LINE_MAP,work,ScenarioConfig(robot_count=1,assignment=strategy)))
        self.assertEqual(len(initialized.layout.evidence),3);self.assertGreater(initialized.layout.explored_candidates,0)
        dispatcher=SerialInitialDispatcher(initialized)
        self.assertEqual(dispatcher.run(),'COMPLETED')
        for cargo in initialized.flow.records.values():
            self.assertEqual(cargo.state,'DEPARTED');self.assertGreaterEqual(cargo.outbound_started,cargo.release_time)
        self.assertEqual(len(initialized.flow.inventory),0);self.assertEqual(len(dispatcher.assignments),3)
        self.assertEqual([cid for _,cid in dispatcher.assignments],['early','middle','late'])
    def test_hungarian_one_robot_with_blocking_and_releases(self):self.exercise('hungarian')
    def test_nearest_one_robot_with_blocking_and_releases(self):self.exercise('nearest')
    def test_initial_multi_order_charges_before_serving(self):
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.serial_initial_dispatch import SerialInitialDispatcher
        from gridfleet.workload import Outbound
        from test_storage import MAP as LINE_MAP
        work=Workload((),(Outbound('a',0,'out'),Outbound('b',30,'out')),('a','b'))
        initialized=initialize(Scenario.create(LINE_MAP,work,ScenarioConfig(robot_count=1,initial_soc=.2)))
        dispatcher=SerialInitialDispatcher(initialized);self.assertEqual(dispatcher.run(),'COMPLETED')
        self.assertEqual(len(dispatcher.charge_sessions),1)
        self.assertTrue(all(item.state=='DEPARTED' and item.outbound_started>=item.release_time for item in initialized.flow.records.values()))
    def test_multiple_seeded_robot_starts_and_equal_releases(self):
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.serial_initial_dispatch import SerialInitialDispatcher
        from gridfleet.workload import Outbound
        from test_storage import MAP as LINE_MAP
        work=Workload((),(Outbound('a',0,'out'),Outbound('b',0,'out'),Outbound('c',5,'out')),('a','b','c'))
        for seed in range(5):
            with self.subTest(seed=seed):
                initialized=initialize(Scenario.create(LINE_MAP,work,ScenarioConfig(robot_count=1,seed=seed)))
                original={stock.cargo_id:stock.cell for stock in initialized.layout.stocks}
                self.assertEqual(SerialInitialDispatcher(initialized).run(),'COMPLETED')
                self.assertEqual({x.cargo_id:x.cell for x in initialized.inventory_timeline.intervals},original)
                self.assertTrue(all(item.state=='DEPARTED' and item.outbound_started>=item.release_time for item in initialized.flow.records.values()))

class TerminalEventCleanupTests(unittest.TestCase):
    def test_rejected_order_does_not_hold_clock_until_future_release(self):
        from gridfleet.shared_execution import SharedExecution
        from gridfleet.workload import Inbound,Outbound
        from gridfleet.workload_events import WorkloadEvents
        work=Workload((Inbound('a',0,'in'),Inbound('b',0,'in')),(Outbound('a',5,'out'),Outbound('b',1000,'out')),())
        flow=CargoFlow(MAP,work,(),validate_temporal(MAP,()),inbound_queue_capacity=0)
        table=ReservationTable(4,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        table.commit('r',build_trajectory([(1,1)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2))
        clock=WorldClock(flow,table,{'r':EnergyMeter(Battery(500,500),ScenarioConfig(),robot_id='r')},InventoryTimeline(MAP))
        runner=SharedExecution(clock,[],minimums={'r':25});events=WorkloadEvents(runner,work)
        self.assertEqual(runner.run(),5);self.assertEqual(flow.records['b'].state,'REJECTED')
        self.assertNotIn((1000.0,'RELEASE','b'),events.events)
        self.assertEqual(len(flow.records),2)
    def test_insufficient_task_budget_above_low_threshold_charges_first(self):
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.serial_initial_dispatch import SerialInitialDispatcher
        from gridfleet.workload import Outbound
        from test_storage import MAP as LINE_MAP
        work=Workload((),(Outbound('a',0,'out'),),('a',))
        conf=ScenarioConfig(robot_count=1,initial_soc=.3,loaded_power=200000)
        initialized=initialize(Scenario.create(LINE_MAP,work,conf));dispatcher=SerialInitialDispatcher(initialized)
        self.assertEqual(dispatcher.run(),'COMPLETED');self.assertEqual(initialized.flow.records['a'].state,'DEPARTED')
        self.assertEqual(len(dispatcher.charge_sessions),1)
    def test_approach_energy_is_counted_once_in_serial_dispatch(self):
        from gridfleet.energy import trajectory_energy
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.serial_initial_dispatch import SerialInitialDispatcher
        from gridfleet.workload import Outbound
        from test_storage import MAP as LINE_MAP
        work=Workload((),(Outbound('a',0,'out'),),('a',))
        found=None
        for seed in range(20):
            conf=ScenarioConfig(robot_count=1,seed=seed,empty_power=100000,loaded_power=250000,battery_capacity_wh=2000)
            initial=initialize(Scenario.create(LINE_MAP,work,conf));dispatcher=SerialInitialDispatcher(initial)
            cargo=initial.flow.records['a'];candidate=dispatcher._candidate(initial.clock,cargo,0)
            if candidate is None:continue
            approach,move,charger,task=candidate
            approach_wh=trajectory_energy(approach,move_power_w=conf.empty_power,idle_power_w=conf.idle_power)
            if approach_wh<=0:continue
            required=task+charger+conf.energy_reserve*conf.battery_capacity_wh
            energy=required+approach_wh/2
            if energy<2000 and energy-approach_wh>conf.charge_low*2000:
                found=(initial,dispatcher,energy);break
        self.assertIsNotNone(found)
        initial,dispatcher,energy=found;initial.meters[dispatcher.robot].battery=Battery(2000,energy)
        self.assertEqual(dispatcher.run(),'COMPLETED');self.assertEqual(initial.flow.records['a'].state,'DEPARTED')
        self.assertTrue(all(session[1]>=initial.flow.records['a'].outbound_started for session in dispatcher.charge_sessions))

class SerialMixedDispatcherTests(unittest.TestCase):
    def exercise(self,strategy):
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.serial_mixed_dispatch import SerialMixedDispatcher
        from gridfleet.workload import Inbound,Outbound
        from test_storage import MAP as LINE_MAP
        work=Workload((Inbound('a',0,'in'),Inbound('b',0,'in')),
                      (Outbound('initial',10,'out'),Outbound('a',40,'out'),Outbound('b',1,'out')),('initial',))
        initialized=initialize(Scenario.create(LINE_MAP,work,ScenarioConfig(robot_count=1,assignment=strategy)))
        initial_cell=initialized.layout.stocks[0].cell;dispatcher=SerialMixedDispatcher(initialized)
        self.assertEqual(dispatcher.run(),'COMPLETED')
        for cargo in initialized.flow.records.values():
            self.assertEqual(cargo.state,'DEPARTED');self.assertGreaterEqual(cargo.outbound_started,cargo.release_time)
        port_uses=sorted(initialized.flow.records.values(),key=lambda item:item.outbound_started)
        for previous,current in zip(port_uses,port_uses[1:]):
            self.assertGreaterEqual(current.outbound_started,previous.departed_time)
            self.assertGreaterEqual(previous.departed_time,previous.outbound_started+initialized.flow.processing_time)
        self.assertEqual(next(x.cell for x in initialized.inventory_timeline.intervals if x.cargo_id=='initial'),initial_cell)
        admitted=[event[2] for event in dispatcher.workload_events.events if event[1]=='ADMIT']
        self.assertEqual(admitted,['a','b']);self.assertEqual(initialized.flow.inventory,{})
    def test_mixed_hungarian(self):self.exercise('hungarian')
    def test_mixed_nearest(self):self.exercise('nearest')
    def test_full_inventory_rejection_preserves_outbound_denominator(self):
        from gridfleet.initialize import initialize
        from gridfleet.metrics import cargo_report
        from gridfleet.scenario import Scenario
        from gridfleet.serial_mixed_dispatch import SerialMixedDispatcher
        from gridfleet.workload import Inbound,Outbound
        from test_storage import MAP as LINE_MAP
        work=Workload((Inbound('new',0,'in'),),
             (Outbound('i1',1000,'out'),Outbound('i2',1001,'out'),Outbound('i3',1002,'out'),Outbound('new',100,'out')),
             ('i1','i2','i3'))
        initialized=initialize(Scenario.create(LINE_MAP,work,ScenarioConfig(robot_count=1)))
        dispatcher=SerialMixedDispatcher(initialized);self.assertEqual(dispatcher.run(),'COMPLETED')
        report=cargo_report(initialized.flow)
        self.assertEqual(initialized.flow.records['new'].state,'REJECTED')
        self.assertEqual((report.planned_outbound,report.completed_outbound,report.failed_outbound),(4,3,1))
        self.assertNotIn((100.0,'RELEASE','new'),dispatcher.workload_events.events)
    def test_mixed_selection_uses_configured_priority_weights(self):
        from gridfleet.initialize import initialize
        from gridfleet.priority import PriorityWeights
        from gridfleet.scenario import Scenario,AlgorithmSettings
        from gridfleet.serial_mixed_dispatch import SerialMixedDispatcher
        from gridfleet.workload import Inbound,Outbound
        from test_storage import MAP as LINE_MAP
        work=Workload((Inbound('new',0,'in'),),(Outbound('initial',0,'out'),Outbound('new',100,'out')),('initial',))
        cases=[(PriorityWeights(type=1,wait=0,queue=0,storage=0,unblock=0),'initial'),
               (PriorityWeights(type=0,wait=0,queue=0,storage=1,unblock=0),'new')]
        for weights,expected in cases:
            with self.subTest(expected=expected):
                init=initialize(Scenario.create(LINE_MAP,work,ScenarioConfig(robot_count=1),AlgorithmSettings(priority_weights=weights)))
                dispatcher=SerialMixedDispatcher(init);self.assertEqual(dispatcher.run(),'COMPLETED')
                self.assertEqual(dispatcher.assignments[0][1],expected)
    def test_full_storage_is_not_rejected_when_ready_outbound_can_free_capacity(self):
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.serial_mixed_dispatch import SerialMixedDispatcher
        from gridfleet.workload import Inbound,Outbound
        work=Workload((Inbound('new',0,'in'),),
             (Outbound('i1',0,'out'),Outbound('new',100,'out')),('i1',))
        initialized=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=1)))
        dispatcher=SerialMixedDispatcher(initialized);self.assertEqual(dispatcher.run(),'COMPLETED')
        self.assertEqual(initialized.flow.records['new'].state,'DEPARTED')
        self.assertTrue(all(item.state=='DEPARTED' for item in initialized.flow.records.values()))
    def test_budget_blocked_outbound_charges_before_rejecting_inbound(self):
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.serial_mixed_dispatch import SerialMixedDispatcher
        from gridfleet.workload import Inbound,Outbound
        work=Workload((Inbound('new',0,'in'),),(Outbound('i1',0,'out'),Outbound('new',5000,'out')),('i1',))
        conf=ScenarioConfig(robot_count=1,initial_soc=.3,loaded_power=200000)
        initialized=initialize(Scenario.create(MAP,work,conf));dispatcher=SerialMixedDispatcher(initialized)
        self.assertEqual(dispatcher.run(),'COMPLETED')
        self.assertTrue(all(item.state=='DEPARTED' for item in initialized.flow.records.values()))
        self.assertGreaterEqual(len(dispatcher.charge_sessions),1)
    def test_unserviceable_energy_budget_fails_after_one_charge_without_loop(self):
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.serial_initial_dispatch import SerialInitialDispatcher
        from gridfleet.workload import Outbound
        from test_storage import MAP as LINE_MAP
        work=Workload((),(Outbound('a',0,'out'),),('a',))
        conf=ScenarioConfig(robot_count=1,initial_soc=.3,loaded_power=1000000)
        initialized=initialize(Scenario.create(LINE_MAP,work,conf));dispatcher=SerialInitialDispatcher(initialized)
        with self.assertRaisesRegex(ValueError,'after charging'):dispatcher.run()
        self.assertEqual(len(dispatcher.charge_sessions),1)
        self.assertEqual(initialized.flow.records['a'].state,'STORED')
        self.assertEqual(dispatcher.runner.engine.status,'FAILED')
    def test_many_fifo_orders_complete_or_reject_without_losing_plans(self):
        from gridfleet.initialize import initialize
        from gridfleet.metrics import cargo_report
        from gridfleet.scenario import Scenario
        from gridfleet.serial_mixed_dispatch import SerialMixedDispatcher
        from gridfleet.workload import Inbound,Outbound
        from test_storage import MAP as LINE_MAP
        ids=('a','b','c','d','e');releases=(0,2,60,4,100)
        work=Workload(tuple(Inbound(cid,0,'in') for cid in ids),tuple(Outbound(cid,t,'out') for cid,t in zip(ids,releases)),())
        for seed in range(3):
            with self.subTest(seed=seed):
                init=initialize(Scenario.create(LINE_MAP,work,ScenarioConfig(robot_count=1,seed=seed)))
                dispatcher=SerialMixedDispatcher(init);self.assertEqual(dispatcher.run(),'COMPLETED')
                self.assertTrue(all(item.state in ('DEPARTED','REJECTED') for item in init.flow.records.values()))
                self.assertTrue(all(item.outbound_started>=item.release_time for item in init.flow.records.values() if item.state=='DEPARTED'))
                report=cargo_report(init.flow)
                self.assertEqual(report.planned_outbound,5)
                self.assertEqual(report.completed_outbound+report.failed_outbound,5)
                admissions=[cid for _,kind,cid in dispatcher.workload_events.events if kind=='ADMIT']
                self.assertEqual(admissions,list(ids))
                positions={}
                for item in init.inventory_timeline.intervals:
                    self.assertNotIn(item.cargo_id,positions);positions[item.cargo_id]=item.cell

class ProcessingWaitEnergyTests(unittest.TestCase):
    def test_long_port_processing_schedules_real_charge(self):
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.serial_mixed_dispatch import SerialMixedDispatcher
        from gridfleet.workload import Inbound,Outbound
        from test_storage import MAP as LINE_MAP
        work=Workload((Inbound('a',0,'in'),),(Outbound('a',0,'out'),),())
        conf=ScenarioConfig(robot_count=1,idle_power=1000,outbound_processing_time=2000)
        initialized=initialize(Scenario.create(LINE_MAP,work,conf));dispatcher=SerialMixedDispatcher(initialized)
        self.assertEqual(dispatcher.run(),'COMPLETED');cargo=initialized.flow.records['a']
        self.assertEqual(cargo.state,'DEPARTED');self.assertEqual(cargo.departed_time,cargo.outbound_started+2000)
        self.assertGreaterEqual(len(dispatcher.charge_sessions),1)
        self.assertEqual(initialized.flow.charging_robots,{})

class FleetInitialSerialTests(unittest.TestCase):
    def exercise(self,strategy):
        from gridfleet.fleet_initial_serial import FleetInitialSerialDispatcher
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.workload import Outbound
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,
            'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','IAAAAAC'],
            'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},
                          {'id':'in2','row':4,'col':0,'type':'INBOUND'},
                          {'id':'out','row':0,'col':6,'type':'OUTBOUND'},
                          {'id':'ch','row':4,'col':6,'type':'CHARGING'}]})
        work=Workload((),(Outbound('a',0,'out'),Outbound('b',10,'out')),('a','b'))
        initial=initialize(Scenario.create(warehouse,work,ScenarioConfig(robot_count=2,assignment=strategy)))
        dispatcher=FleetInitialSerialDispatcher(initial);self.assertEqual(dispatcher.run(),'COMPLETED')
        self.assertEqual(len(dispatcher.assignments),2)
        from test_continuous_oracle import analytic_collision
        from gridfleet.motion import Trajectory
        robots=dispatcher.robots
        histories=[Trajectory(tuple(segment for path in dispatcher.paths[r] for segment in path.segments),dispatcher.initial_positions[r],0) for r in robots]
        self.assertFalse(analytic_collision(histories[0],histories[1],.475,.475))
        self.assertTrue(all(item.state=='DEPARTED' and item.outbound_started>=item.release_time for item in initial.flow.records.values()))
        self.assertTrue(all(m.battery.soc>=m.config.charge_low for m in initial.meters.values()))
    def test_hungarian_uses_actual_robots_and_reserved_paths(self):self.exercise('hungarian')
    def test_nearest_uses_actual_robots_and_reserved_paths(self):self.exercise('nearest')
    def test_low_soc_requires_real_charging_instead_of_unsafe_dispatch(self):
        from gridfleet.fleet_initial_serial import FleetInitialSerialDispatcher
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.workload import Outbound
        work=Workload((),(Outbound('a',0,'out'),),('a',))
        initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=2,initial_soc=.2)))
        with self.assertRaisesRegex(ValueError,'adequately charged'):
            FleetInitialSerialDispatcher(initial)
        self.assertEqual(initial.flow.time,0);self.assertEqual(initial.flow.records['a'].state,'STORED')
    def test_two_different_robots_execute_real_tasks(self):
        from gridfleet.fleet_initial_serial import FleetInitialSerialDispatcher
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.workload import Outbound
        from gridfleet.motion import Trajectory
        from test_continuous_oracle import analytic_collision
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,
            'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','IAACAAO'],
            'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},
                          {'id':'in2','row':4,'col':0,'type':'INBOUND'},
                          {'id':'out1','row':0,'col':6,'type':'OUTBOUND'},
                          {'id':'out2','row':4,'col':6,'type':'OUTBOUND'},
                          {'id':'ch','row':4,'col':3,'type':'CHARGING'}]})
        work=Workload((),(Outbound('a',0,'out1'),Outbound('b',10,'out2')),('a','b'))
        initial=initialize(Scenario.create(warehouse,work,ScenarioConfig(robot_count=2,seed=0)))
        dispatcher=FleetInitialSerialDispatcher(initial);self.assertEqual(dispatcher.run(),'COMPLETED')
        self.assertEqual(len({robot for _,robot,_ in dispatcher.assignments}),2)
        histories=[Trajectory(tuple(segment for path in dispatcher.paths[r] for segment in path.segments),dispatcher.initial_positions[r],0) for r in dispatcher.robots]
        self.assertFalse(analytic_collision(histories[0],histories[1],.475,.475))
    def test_idle_robot_energy_is_preflighted_before_other_task(self):
        from gridfleet.fleet_initial_serial import FleetInitialSerialDispatcher
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.workload import Outbound
        work=Workload((),(Outbound('a',0,'out'),),('a',))
        conf=ScenarioConfig(robot_count=2,idle_power=10000000)
        initial=initialize(Scenario.create(MAP,work,conf));dispatcher=FleetInitialSerialDispatcher(initial)
        self.assertEqual(dispatcher.run(),'STALLED')
        self.assertEqual(initial.flow.time,0);self.assertEqual(initial.flow.records['a'].state,'STORED')
        self.assertTrue(all(m.battery.remaining_wh==500 for m in initial.meters.values()))
    def test_idle_fleet_refuses_unsafe_wait_before_future_release(self):
        from gridfleet.fleet_initial_serial import FleetInitialSerialDispatcher
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.workload import Outbound
        work=Workload((),(Outbound('a',2000,'out'),),('a',))
        initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=2,idle_power=1000)))
        dispatcher=FleetInitialSerialDispatcher(initial)
        with self.assertRaisesRegex(ValueError,'requires charging before next release'):
            dispatcher.run()
        self.assertEqual(initial.flow.time,0);self.assertEqual(initial.flow.records['a'].state,'STORED')
        self.assertTrue(all(m.battery.remaining_wh==500 for m in initial.meters.values()))
    def test_two_robot_initial_positions_across_six_seeds(self):
        from gridfleet.fleet_initial_serial import FleetInitialSerialDispatcher
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.workload import Outbound
        from gridfleet.motion import Trajectory
        from test_continuous_oracle import analytic_collision
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,
            'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','IAACAAO'],
            'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},
                          {'id':'in2','row':4,'col':0,'type':'INBOUND'},
                          {'id':'out1','row':0,'col':6,'type':'OUTBOUND'},
                          {'id':'out2','row':4,'col':6,'type':'OUTBOUND'},
                          {'id':'ch','row':4,'col':3,'type':'CHARGING'}]})
        work=Workload((),(Outbound('a',0,'out1'),Outbound('b',10,'out2')),('a','b'))
        for seed in range(6):
            with self.subTest(seed=seed):
                initial=initialize(Scenario.create(warehouse,work,ScenarioConfig(robot_count=2,seed=seed)))
                dispatcher=FleetInitialSerialDispatcher(initial);self.assertEqual(dispatcher.run(),'COMPLETED')
                histories=[Trajectory(tuple(segment for path in dispatcher.paths[r] for segment in path.segments),dispatcher.initial_positions[r],0) for r in dispatcher.robots]
                self.assertFalse(analytic_collision(histories[0],histories[1],.475,.475))
                self.assertTrue(all(item.state=='DEPARTED' and item.outbound_started>=item.release_time for item in initial.flow.records.values()))

class ConcurrentInitialDispatcherTests(unittest.TestCase):
    def exercise(self,strategy):
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.workload import Outbound
        from gridfleet.motion import Trajectory
        from test_continuous_oracle import analytic_collision
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,
            'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','IAACAAO'],
            'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},
                          {'id':'in2','row':4,'col':0,'type':'INBOUND'},
                          {'id':'out1','row':0,'col':6,'type':'OUTBOUND'},
                          {'id':'out2','row':4,'col':6,'type':'OUTBOUND'},
                          {'id':'ch','row':4,'col':3,'type':'CHARGING'}]})
        work=Workload((),(Outbound('a',0,'out1'),Outbound('b',0,'out2')),('a','b'))
        initial=initialize(Scenario.create(warehouse,work,ScenarioConfig(robot_count=2,seed=1 if strategy=='hungarian' else 4,assignment=strategy)))
        dispatcher=FleetInitialConcurrentDispatcher(initial);self.assertEqual(dispatcher.run(),'COMPLETED')
        self.assertEqual(len(dispatcher.assignments),2);self.assertEqual(dispatcher.assignments[0][0],dispatcher.assignments[1][0])
        self.assertEqual(len({r for _,r,_ in dispatcher.assignments}),2)
        histories=[Trajectory(tuple(segment for path in dispatcher.paths[r] for segment in path.segments),dispatcher.initial_positions[r],0) for r in dispatcher.robots]
        self.assertTrue(any(a.start_time<b.end_time and b.start_time<a.end_time for a in histories[0].segments for b in histories[1].segments))
        self.assertFalse(analytic_collision(histories[0],histories[1],.475,.475))
        by_robot=dict(zip(dispatcher.robots,histories))
        for cid,robot,_,_,pickup,end in dispatcher.task_intervals:
            for pallet in initial.inventory_timeline.intervals:
                if pallet.cargo_id!=cid:
                    self.assertFalse(independent_loaded_pallet_collision(by_robot[robot],pallet.cell,max(pickup,pallet.start),min(end,pallet.end)))
        self.assertTrue(all(item.state=='DEPARTED' and item.outbound_started>=item.release_time for item in initial.flow.records.values()))
        self.assertEqual(initial.flow.outbound_claims,{})
        from gridfleet.occupancy import coverage
        for robot in dispatcher.robots:
            other=next(r for r in dispatcher.robots if r!=robot)
            for path in dispatcher.paths[robot]:
                cells={x.cell for x in coverage(path,warehouse.rows,warehouse.cols,cell_size=1,half_row=.475,half_col=.475,time_buffer=.01)}
                self.assertFalse(cells & dispatcher.protected[other][0])
    def test_concurrent_hungarian(self):self.exercise('hungarian')
    def test_concurrent_nearest(self):self.exercise('nearest')

def independent_loaded_pallet_collision(trajectory,pallet_cell,begin,end):
    """Analytical overlap on a clipped interval, independent of reservations."""
    from test_continuous_oracle import boundaries,local_polynomial,roots
    if end<=begin:return False
    center=(pallet_cell[0]+.5,pallet_cell[1]+.5);limit=.95
    cuts=sorted(set([begin,end]+[x for x in boundaries(trajectory) if begin<x<end]))
    for left,right in zip(cuts,cuts[1:]):
        mid=(left+right)/2;pos,vel,acc=local_polynomial(trajectory,mid)
        polynomials=[(.5*acc[i],vel[i],pos[i]-center[i]) for i in range(2)]
        candidates=[left-mid,right-mid]
        for a,b,c in polynomials:
            for side in (-limit,limit):candidates.extend(t for t in roots(a,b,c-side) if left-mid<=t<=right-mid)
        candidates.sort();checks=candidates+[(x+y)/2 for x,y in zip(candidates,candidates[1:])]
        if any(all(abs(a*t*t+b*t+c)<=limit+1e-9 for a,b,c in polynomials) for t in checks):return True
    return False

class ConcurrentFleetSeedTests(unittest.TestCase):
    def test_ten_seeded_fleet_runs_keep_continuous_safety(self):
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.workload import Outbound
        from gridfleet.motion import Trajectory
        from test_continuous_oracle import analytic_collision
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,
            'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','IAACAAO'],
            'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},
                          {'id':'in2','row':4,'col':0,'type':'INBOUND'},
                          {'id':'out1','row':0,'col':6,'type':'OUTBOUND'},
                          {'id':'out2','row':4,'col':6,'type':'OUTBOUND'},
                          {'id':'ch','row':4,'col':3,'type':'CHARGING'}]})
        work=Workload((),(Outbound('a',0,'out1'),Outbound('b',0,'out2')),('a','b'))
        for seed in range(10):
            with self.subTest(seed=seed):
                initial=initialize(Scenario.create(warehouse,work,ScenarioConfig(robot_count=2,seed=seed)))
                dispatcher=FleetInitialConcurrentDispatcher(initial);self.assertEqual(dispatcher.run(),'COMPLETED')
                histories={r:Trajectory(tuple(s for path in dispatcher.paths[r] for s in path.segments),dispatcher.initial_positions[r],0) for r in dispatcher.robots}
                self.assertFalse(analytic_collision(histories[dispatcher.robots[0]],histories[dispatcher.robots[1]],.475,.475))
                for cid,robot,_,_,pickup,end in dispatcher.task_intervals:
                    for pallet in initial.inventory_timeline.intervals:
                        if pallet.cargo_id!=cid:
                            self.assertFalse(independent_loaded_pallet_collision(histories[robot],pallet.cell,max(pickup,pallet.start),min(end,pallet.end)))
                self.assertTrue(all(item.state=='DEPARTED' and item.outbound_started>=item.release_time for item in initial.flow.records.values()))
                self.assertEqual(initial.flow.outbound_claims,{})

class ThreeRobotConcurrentTests(unittest.TestCase):
    def test_three_robots_simultaneously_run_and_preserve_inventory(self):
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.workload import Outbound
        from gridfleet.motion import Trajectory
        from test_continuous_oracle import analytic_collision
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':7,'cols':9,'cellSizeMeters':1,
            'grid':['IAAAAAAAO','ASSSSSSSA','AAAAAAAAA','IAAAAAAAO','ASSSSSSSA','AAAAAAAAA','IAAACAAAO'],
            'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},
                          {'id':'in2','row':3,'col':0,'type':'INBOUND'},
                          {'id':'in3','row':6,'col':0,'type':'INBOUND'},
                          {'id':'out1','row':0,'col':8,'type':'OUTBOUND'},
                          {'id':'out2','row':3,'col':8,'type':'OUTBOUND'},
                          {'id':'out3','row':6,'col':8,'type':'OUTBOUND'},
                          {'id':'ch','row':6,'col':4,'type':'CHARGING'}]})
        work=Workload((),(Outbound('a',0,'out1'),Outbound('b',0,'out2'),Outbound('c',0,'out3')),('a','b','c'))
        initial=initialize(Scenario.create(warehouse,work,ScenarioConfig(robot_count=3,seed=1)))
        dispatcher=FleetInitialConcurrentDispatcher(initial);self.assertEqual(dispatcher.run(),'COMPLETED')
        self.assertEqual(len(dispatcher.assignments),3);self.assertEqual({x[0] for x in dispatcher.assignments},{0.0})
        self.assertEqual(len({x[1] for x in dispatcher.assignments}),3)
        histories={r:Trajectory(tuple(s for path in dispatcher.paths[r] for s in path.segments),dispatcher.initial_positions[r],0) for r in dispatcher.robots}
        self.assertTrue(any(max(a.start_time,b.start_time,d.start_time)<min(a.end_time,b.end_time,d.end_time) for a in histories[dispatcher.robots[0]].segments for b in histories[dispatcher.robots[1]].segments for d in histories[dispatcher.robots[2]].segments))
        for index,robot in enumerate(dispatcher.robots):
            for other in dispatcher.robots[index+1:]:self.assertFalse(analytic_collision(histories[robot],histories[other],.475,.475))
        for cid,robot,_,_,pickup,end in dispatcher.task_intervals:
            for pallet in initial.inventory_timeline.intervals:
                if pallet.cargo_id!=cid:
                    self.assertFalse(independent_loaded_pallet_collision(histories[robot],pallet.cell,max(pickup,pallet.start),min(end,pallet.end)))
        self.assertTrue(all(item.state=='DEPARTED' and item.outbound_started>=item.release_time for item in initial.flow.records.values()))
        self.assertEqual(initial.flow.outbound_claims,{})
    def test_concurrent_batch_then_future_release_reuses_robot_safely(self):
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.workload import Outbound
        from gridfleet.motion import Trajectory
        from test_continuous_oracle import analytic_collision
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':7,'cols':9,'cellSizeMeters':1,
            'grid':['IAAAAAAAO','ASSSSSSSA','AAAAAAAAA','IAAAAAAAO','ASSSSSSSA','AAAAAAAAA','IAAACAAAO'],
            'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},
                          {'id':'in2','row':3,'col':0,'type':'INBOUND'},
                          {'id':'in3','row':6,'col':0,'type':'INBOUND'},
                          {'id':'out1','row':0,'col':8,'type':'OUTBOUND'},
                          {'id':'out2','row':3,'col':8,'type':'OUTBOUND'},
                          {'id':'out3','row':6,'col':8,'type':'OUTBOUND'},
                          {'id':'ch','row':6,'col':4,'type':'CHARGING'}]})
        work=Workload((),(Outbound('a',0,'out1'),Outbound('b',0,'out2'),Outbound('c',0,'out3'),Outbound('d',30,'out1')),('a','b','c','d'))
        initial=initialize(Scenario.create(warehouse,work,ScenarioConfig(robot_count=3,seed=1)))
        dispatcher=FleetInitialConcurrentDispatcher(initial);self.assertEqual(dispatcher.run(),'COMPLETED')
        self.assertGreaterEqual(initial.flow.records['d'].outbound_started,30)
        histories={r:Trajectory(tuple(s for path in dispatcher.paths[r] for s in path.segments),dispatcher.initial_positions[r],0) for r in dispatcher.robots}
        for index,robot in enumerate(dispatcher.robots):
            for other in dispatcher.robots[index+1:]:self.assertFalse(analytic_collision(histories[robot],histories[other],.475,.475))
        for cid,robot,_,_,pickup,end in dispatcher.task_intervals:
            for pallet in initial.inventory_timeline.intervals:
                if pallet.cargo_id!=cid:self.assertFalse(independent_loaded_pallet_collision(histories[robot],pallet.cell,max(pickup,pallet.start),min(end,pallet.end)))
        self.assertTrue(all(item.state=='DEPARTED' and item.outbound_started>=item.release_time for item in initial.flow.records.values()))

class EnergyFloorCompositionTests(unittest.TestCase):
    def test_multiple_providers_compose_without_overwriting_and_can_relax(self):
        from gridfleet.shared_execution import SharedExecution
        flow=CargoFlow(MAP,Workload((),(),()),(),validate_temporal(MAP,()))
        table=ReservationTable(4,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        table.commit('r',build_trajectory([(1,1)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2))
        world=WorldClock(flow,table,{'r':EnergyMeter(Battery(500,500),ScenarioConfig(),robot_id='r')},InventoryTimeline(MAP))
        runner=SharedExecution(world,[],minimums={'r':25});values={'a':30,'b':40};seen=[]
        runner.add_floor_provider(lambda current,at,shared:{'r':values['a']})
        runner.add_floor_provider(lambda current,at,shared:{'r':values['b']})
        with self.assertRaises(ValueError):runner.add_floor_provider(lambda current,at,shared:{'r':-1})
        self.assertEqual(runner.minimums['r'],40)
        def first(current,at,shared):seen.append(shared.minimums['r']);values['a']=50
        def second(current,at,shared):seen.append(shared.minimums['r']);values.update(a=25,b=35)
        def third(current,at,shared):seen.append(shared.minimums['r'])
        runner.schedule_action(1,0,first);runner.schedule_action(2,0,second);runner.schedule_action(3,0,third)
        runner.run();self.assertEqual(seen,[40,50,35])

class ConcurrentFleetInitialChargingTests(unittest.TestCase):
    def test_low_initial_fleet_charges_then_executes_real_orders(self):
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.workload import Outbound
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,
            'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','IAACAAO'],
            'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},
                          {'id':'in2','row':4,'col':0,'type':'INBOUND'},
                          {'id':'out1','row':0,'col':6,'type':'OUTBOUND'},
                          {'id':'out2','row':4,'col':6,'type':'OUTBOUND'},
                          {'id':'ch','row':4,'col':3,'type':'CHARGING'}]})
        work=Workload((),(Outbound('a',0,'out1'),Outbound('b',0,'out2')),('a','b'))
        initial=initialize(Scenario.create(warehouse,work,ScenarioConfig(robot_count=2,seed=1,initial_soc=.2)))
        dispatcher=FleetInitialConcurrentDispatcher(initial);self.assertEqual(dispatcher.run(),'COMPLETED')
        self.assertEqual(len(dispatcher.charge_runner.sessions),2)
        from gridfleet.motion import Trajectory
        from test_continuous_oracle import analytic_collision
        histories=[]
        for robot in dispatcher.robots:
            paths=dispatcher.charge_runner.paths[robot]+dispatcher.paths[robot]
            histories.append(Trajectory(tuple(segment for path in paths for segment in path.segments),dispatcher.initial_positions[robot],0))
        self.assertFalse(analytic_collision(histories[0],histories[1],.475,.475))
        self.assertTrue(all(item.state=='DEPARTED' and item.outbound_started>=item.release_time for item in initial.flow.records.values()))
        self.assertEqual(initial.flow.charging_robots,{});self.assertEqual(initial.flow.charging_requests,{})
        self.assertEqual(initial.flow.outbound_claims,{})
    def test_mixed_initial_battery_levels_charge_only_low_robot(self):
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.workload import Outbound
        from gridfleet.motion import Trajectory
        from test_continuous_oracle import analytic_collision
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,
            'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','IAACAAO'],
            'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},
                          {'id':'in2','row':4,'col':0,'type':'INBOUND'},
                          {'id':'out1','row':0,'col':6,'type':'OUTBOUND'},
                          {'id':'out2','row':4,'col':6,'type':'OUTBOUND'},
                          {'id':'ch','row':4,'col':3,'type':'CHARGING'}]})
        work=Workload((),(Outbound('a',0,'out1'),Outbound('b',0,'out2')),('a','b'))
        initial=initialize(Scenario.create(warehouse,work,ScenarioConfig(robot_count=2,seed=1)))
        low=sorted(initial.meters)[0];initial.meters[low].battery=Battery(500,100)
        dispatcher=FleetInitialConcurrentDispatcher(initial);self.assertEqual(dispatcher.run(),'COMPLETED')
        self.assertEqual([x[0] for x in dispatcher.charge_runner.sessions],[low])
        histories=[]
        for robot in dispatcher.robots:
            paths=dispatcher.charge_runner.paths.get(robot,[])+dispatcher.paths[robot]
            histories.append(Trajectory(tuple(s for path in paths for s in path.segments),dispatcher.initial_positions[robot],0))
        self.assertFalse(analytic_collision(histories[0],histories[1],.475,.475))
        self.assertTrue(all(item.state=='DEPARTED' for item in initial.flow.records.values()))
    def test_robot_that_cannot_safely_wait_joins_initial_charge_queue(self):
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.workload import Outbound
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,
            'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','IAACAAO'],
            'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},
                          {'id':'in2','row':4,'col':0,'type':'INBOUND'},
                          {'id':'out1','row':0,'col':6,'type':'OUTBOUND'},
                          {'id':'out2','row':4,'col':6,'type':'OUTBOUND'},
                          {'id':'ch','row':4,'col':3,'type':'CHARGING'}]})
        work=Workload((),(Outbound('a',0,'out1'),Outbound('b',0,'out2')),('a','b'))
        initial=initialize(Scenario.create(warehouse,work,ScenarioConfig(robot_count=2,seed=1)))
        r1,r2=sorted(initial.meters);initial.meters[r1].battery=Battery(500,100);initial.meters[r2].battery=Battery(500,105)
        dispatcher=FleetInitialConcurrentDispatcher(initial);self.assertEqual(dispatcher.run(),'COMPLETED')
        self.assertEqual({x[0] for x in dispatcher.charge_runner.sessions},{r1,r2})
        self.assertTrue(all(item.state=='DEPARTED' for item in initial.flow.records.values()))

    def test_idle_fleet_charges_during_wait_then_serves_released_orders(self):
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.workload import Outbound
        from gridfleet.motion import Trajectory
        from test_continuous_oracle import analytic_collision
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,
            'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','IAACAAO'],
            'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},
                          {'id':'in2','row':4,'col':0,'type':'INBOUND'},
                          {'id':'out1','row':0,'col':6,'type':'OUTBOUND'},
                          {'id':'out2','row':4,'col':6,'type':'OUTBOUND'},
                          {'id':'ch','row':4,'col':3,'type':'CHARGING'}]})
        release=145000
        work=Workload((),(Outbound('a',release,'out1'),Outbound('b',release,'out2')),('a','b'))
        initial=initialize(Scenario.create(warehouse,work,ScenarioConfig(robot_count=2,seed=1)))
        dispatcher=FleetInitialConcurrentDispatcher(initial);self.assertEqual(dispatcher.run(),'COMPLETED')
        self.assertTrue(dispatcher.charge_runner.sessions)
        self.assertTrue(all(start>0 and after>before for _,_,start,_,before,after in dispatcher.charge_runner.sessions))
        self.assertTrue(all(item.state=='DEPARTED' and item.outbound_started>=release for item in initial.flow.records.values()))
        histories=[]
        for robot in dispatcher.robots:
            paths=dispatcher.charge_runner.paths.get(robot,[])+dispatcher.paths[robot]
            segments=sorted((s for path in paths for s in path.segments),key=lambda s:s.start_time)
            histories.append(Trajectory(tuple(segments),dispatcher.initial_positions[robot],0))
        self.assertFalse(analytic_collision(histories[0],histories[1],.475,.475))

    def test_charging_request_waits_for_active_cargo_to_finish(self):
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.workload import Outbound
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,
            'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','IAACAAO'],
            'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},
                          {'id':'in2','row':4,'col':0,'type':'INBOUND'},
                          {'id':'out1','row':0,'col':6,'type':'OUTBOUND'},
                          {'id':'out2','row':4,'col':6,'type':'OUTBOUND'},
                          {'id':'ch','row':4,'col':3,'type':'CHARGING'}]})
        work=Workload((),(Outbound('a',0,'out1'),),('a',))
        initial=initialize(Scenario.create(warehouse,work,ScenarioConfig(robot_count=2,seed=1,initial_soc=.3)))
        dispatcher=FleetInitialConcurrentDispatcher(initial);requested=[]
        def request(world,at,runner):
            free=next(r for r in dispatcher.robots if r not in runner.members and r not in dispatcher.claims)
            dispatcher.charge_pending.add(free);requested.append(free)
        dispatcher.runner.schedule_action(1,20,request)
        self.assertEqual(dispatcher.run(),'COMPLETED')
        self.assertEqual(initial.flow.records['a'].state,'DEPARTED')
        session=dispatcher.charge_runner.sessions[0]
        self.assertEqual(session[0],requested[0])
        self.assertGreaterEqual(session[2],initial.flow.records['a'].outbound_started+initial.flow.processing_time)

    def test_long_wait_recharges_vehicles_more_than_once(self):
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.workload import Outbound
        from gridfleet.motion import Trajectory
        from test_continuous_oracle import analytic_collision
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,
            'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','IAACAAO'],
            'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},
                          {'id':'in2','row':4,'col':0,'type':'INBOUND'},
                          {'id':'out1','row':0,'col':6,'type':'OUTBOUND'},
                          {'id':'out2','row':4,'col':6,'type':'OUTBOUND'},
                          {'id':'ch','row':4,'col':3,'type':'CHARGING'}]})
        release=300000
        work=Workload((),(Outbound('a',release,'out1'),Outbound('b',release,'out2')),('a','b'))
        initial=initialize(Scenario.create(warehouse,work,ScenarioConfig(robot_count=2,seed=1)))
        dispatcher=FleetInitialConcurrentDispatcher(initial);self.assertEqual(dispatcher.run(),'COMPLETED')
        self.assertGreaterEqual(len(dispatcher.charge_runner.sessions),3)
        self.assertTrue(all(start>0 and after>before for _,_,start,_,before,after in dispatcher.charge_runner.sessions))
        self.assertTrue(all(item.state=='DEPARTED' and item.outbound_started>=release for item in initial.flow.records.values()))
        histories=[]
        for robot in dispatcher.robots:
            paths=dispatcher.charge_runner.paths.get(robot,[])+dispatcher.paths[robot]
            segments=sorted((s for path in paths for s in path.segments),key=lambda s:s.start_time)
            histories.append(Trajectory(tuple(segments),dispatcher.initial_positions[robot],0))
        self.assertFalse(analytic_collision(histories[0],histories[1],.475,.475))

    def test_no_energy_feasible_order_charges_then_retries(self):
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.workload import Outbound
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,
            'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','IAACAAO'],
            'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},
                          {'id':'in2','row':4,'col':0,'type':'INBOUND'},
                          {'id':'out1','row':0,'col':6,'type':'OUTBOUND'},
                          {'id':'out2','row':4,'col':6,'type':'OUTBOUND'},
                          {'id':'ch','row':4,'col':3,'type':'CHARGING'}]})
        work=Workload((),(Outbound('a',0,'out1'),),('a',))
        config=ScenarioConfig(robot_count=1,seed=1,initial_soc=.25,loaded_power=10000)
        initial=initialize(Scenario.create(warehouse,work,config))
        dispatcher=FleetInitialConcurrentDispatcher(initial)
        self.assertEqual(dispatcher.run(),'COMPLETED')
        self.assertEqual(initial.flow.records['a'].state,'DEPARTED')
        self.assertEqual(len(dispatcher.charge_runner.sessions),1)
        self.assertGreater(dispatcher.assignments[0][0],dispatcher.charge_runner.sessions[0][3])

    def test_unrecoverable_order_stalls_after_bounded_charging(self):
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.workload import Outbound
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,
            'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','IAACAAO'],
            'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},
                          {'id':'in2','row':4,'col':0,'type':'INBOUND'},
                          {'id':'out1','row':0,'col':6,'type':'OUTBOUND'},
                          {'id':'out2','row':4,'col':6,'type':'OUTBOUND'},
                          {'id':'ch','row':4,'col':3,'type':'CHARGING'}]})
        work=Workload((),(Outbound('a',0,'out1'),),('a',))
        config=ScenarioConfig(robot_count=1,seed=1,initial_soc=.25,loaded_power=10000000)
        initial=initialize(Scenario.create(warehouse,work,config))
        dispatcher=FleetInitialConcurrentDispatcher(initial)
        self.assertEqual(dispatcher.run(),'STALLED')
        self.assertEqual(initial.flow.records['a'].state,'STORED')
        self.assertEqual(len(dispatcher.charge_runner.sessions),1)
        self.assertEqual(dispatcher.assignments,[])

    def test_empty_claim_preempts_at_reserved_stop_then_replans(self):
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.workload import Outbound
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,
            'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','IAACAAO'],
            'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},
                          {'id':'in2','row':4,'col':0,'type':'INBOUND'},
                          {'id':'out1','row':0,'col':6,'type':'OUTBOUND'},
                          {'id':'out2','row':4,'col':6,'type':'OUTBOUND'},
                          {'id':'ch','row':4,'col':3,'type':'CHARGING'}]})
        work=Workload((),(Outbound('a',0,'out1'),),('a',))
        initial=initialize(Scenario.create(warehouse,work,ScenarioConfig(robot_count=1,seed=1)))
        dispatcher=FleetInitialConcurrentDispatcher(initial);requested=[]
        def request(world,at,runner):
            robot=next(iter(dispatcher.claims));plan=world.table.get(robot)
            self.assertGreater(abs(plan.trajectory.velocity_at(at)),0)
            self.assertEqual(world.flow.records['a'].state,'STORED')
            stop=next(segment.end_time for segment in plan.trajectory.segments if segment.start_time<=at<segment.end_time)
            requested.append((at,robot,dispatcher.claims[robot][1],stop,plan.version))
            dispatcher.request_claim_preemption(robot,at)
            self.assertEqual(world.flow.outbound_claims[robot],'a')
        dispatcher.runner.schedule_action(.1,20,request)
        self.assertEqual(dispatcher.run(),'COMPLETED')
        at,robot,cid=dispatcher.cancelled_claims[0]
        self.assertEqual((at,robot,cid),(requested[0][3],requested[0][1],'a'))
        self.assertLess(at,requested[0][2]);self.assertGreater(at,requested[0][0])
        self.assertFalse(any(event.entity==robot and event.version==requested[0][4] and event.time>at for event in dispatcher.runner.engine.processed))
        self.assertEqual(initial.flow.records['a'].state,'DEPARTED')
        self.assertGreaterEqual(next(x for x in initial.inventory_timeline.intervals if x.cargo_id=='a').end,at+initial.scenario.config.lift_time)
        self.assertEqual(initial.flow.outbound_claims,{})
        paths=dispatcher.paths[robot]
        for a,b in zip(paths,paths[1:]):self.assertEqual(a.position_at(a.end_time),b.initial)

    def test_claim_preemption_keeps_other_vehicle_safe_and_running(self):
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.workload import Outbound
        from gridfleet.motion import Trajectory
        from test_continuous_oracle import analytic_collision
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,
            'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','IAACAAO'],
            'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},
                          {'id':'in2','row':4,'col':0,'type':'INBOUND'},
                          {'id':'out1','row':0,'col':6,'type':'OUTBOUND'},
                          {'id':'out2','row':4,'col':6,'type':'OUTBOUND'},
                          {'id':'ch','row':4,'col':3,'type':'CHARGING'}]})
        work=Workload((),(Outbound('a',0,'out1'),Outbound('b',0,'out2')),('a','b'))
        initial=initialize(Scenario.create(warehouse,work,ScenarioConfig(robot_count=2,seed=1)))
        dispatcher=FleetInitialConcurrentDispatcher(initial);observed=[]
        def request(world,at,runner):
            self.assertEqual(len(dispatcher.claims),2)
            robot=next(r for r in sorted(dispatcher.claims) if abs(world.table.get(r).trajectory.velocity_at(at))>0)
            other=next(r for r in dispatcher.robots if r!=robot)
            observed.append((robot,other,world.table.get(other).version))
            dispatcher.request_claim_preemption(robot,at)
        dispatcher.runner.schedule_action(.1,20,request)
        self.assertEqual(dispatcher.run(),'COMPLETED')
        self.assertEqual(len(dispatcher.cancelled_claims),1)
        self.assertTrue(all(c.state=='DEPARTED' for c in initial.flow.records.values()))
        histories=[]
        for robot in dispatcher.robots:
            segments=tuple(s for path in dispatcher.paths[robot] for s in path.segments)
            histories.append(Trajectory(segments,dispatcher.initial_positions[robot],0))
        self.assertFalse(analytic_collision(histories[0],histories[1],.475,.475))
        by_robot=dict(zip(dispatcher.robots,histories))
        for cid,robot,_,_,pickup,end in dispatcher.task_intervals:
            for pallet in initial.inventory_timeline.intervals:
                if pallet.cargo_id!=cid:
                    self.assertFalse(independent_loaded_pallet_collision(by_robot[robot],pallet.cell,max(pickup,pallet.start),min(end,pallet.end)))
        self.assertTrue(any(robot==observed[0][1] for _,robot,_ in dispatcher.assignments))

    def test_claim_preemption_is_rejected_during_atomic_lift(self):
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.workload import Outbound
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,
            'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','IAACAAO'],
            'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},
                          {'id':'in2','row':4,'col':0,'type':'INBOUND'},
                          {'id':'out1','row':0,'col':6,'type':'OUTBOUND'},
                          {'id':'out2','row':4,'col':6,'type':'OUTBOUND'},
                          {'id':'ch','row':4,'col':3,'type':'CHARGING'}]})
        work=Workload((),(Outbound('a',0,'out1'),),('a',))
        initial=initialize(Scenario.create(warehouse,work,ScenarioConfig(robot_count=1,seed=1)))
        dispatcher=FleetInitialConcurrentDispatcher(initial);scheduled=[];checked=[]
        def attempt(world,at,runner,robot):
            self.assertIn(robot,world.flow.busy_robots)
            self.assertIn('a',world.flow.inventory.values())
            with self.assertRaises(ValueError):dispatcher.request_claim_preemption(robot,at)
            self.assertIn(robot,world.flow.busy_robots);checked.append(at)
        def observe(world,at,runner):
            if world.flow.busy_robots and not scheduled:
                robot=next(iter(world.flow.busy_robots));scheduled.append(robot)
                runner.schedule_action(at+.1,20,lambda current,when,shared:attempt(current,when,shared,robot))
        dispatcher.runner.add_after_batch(observe)
        self.assertEqual(dispatcher.run(),'COMPLETED');self.assertEqual(len(checked),1)
        self.assertEqual(dispatcher.cancelled_claims,[]);self.assertEqual(initial.flow.records['a'].state,'DEPARTED')

    def test_loaded_trip_rejects_empty_claim_preemption(self):
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.workload import Outbound
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,
            'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','IAACAAO'],
            'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},
                          {'id':'in2','row':4,'col':0,'type':'INBOUND'},
                          {'id':'out1','row':0,'col':6,'type':'OUTBOUND'},
                          {'id':'out2','row':4,'col':6,'type':'OUTBOUND'},
                          {'id':'ch','row':4,'col':3,'type':'CHARGING'}]})
        work=Workload((),(Outbound('a',0,'out1'),),('a',))
        initial=initialize(Scenario.create(warehouse,work,ScenarioConfig(robot_count=1,seed=1)))
        dispatcher=FleetInitialConcurrentDispatcher(initial);checked=[]
        def observe(world,at,runner):
            if not checked and world.flow.carriers:
                robot=next(iter(world.flow.carriers));self.assertEqual(world.flow.carriers[robot],'a')
                with self.assertRaises(ValueError):dispatcher.request_claim_preemption(robot,at)
                self.assertEqual(world.flow.carriers[robot],'a');checked.append(at)
        dispatcher.runner.add_after_batch(observe)
        self.assertEqual(dispatcher.run(),'COMPLETED');self.assertEqual(len(checked),1)
        self.assertEqual(dispatcher.cancelled_claims,[]);self.assertEqual(initial.flow.records['a'].state,'DEPARTED')

class InitialIdleBlockerRecoveryTests(unittest.TestCase):
    def make(self,seed):
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.workload import Outbound
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':4,'cols':7,'cellSizeMeters':1,
            'grid':['XXXXXXX','XCXAXXX','IAASSAO','XXXXXXX'],
            'facilities':[{'id':'in','row':2,'col':0,'type':'INBOUND'},
                          {'id':'out','row':2,'col':6,'type':'OUTBOUND'},
                          {'id':'ch','row':1,'col':1,'type':'CHARGING'}]})
        work=Workload((),(Outbound('a',0,'out'),),('a',))
        return initialize(Scenario.create(warehouse,work,ScenarioConfig(robot_count=2,seed=seed)))
    def test_safe_initial_reposition_clears_charger_blocker(self):
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        from gridfleet.motion import Trajectory
        from test_continuous_oracle import analytic_collision
        initial=self.make(0);dispatcher=FleetInitialConcurrentDispatcher(initial)
        self.assertEqual(len(dispatcher.repositions),1)
        self.assertEqual(dispatcher.repositions[0][3],(1,3))
        self.assertEqual(dispatcher.run(),'COMPLETED');self.assertEqual(initial.flow.records['a'].state,'DEPARTED')
        histories={r:Trajectory(tuple(s for path in dispatcher.paths[r] for s in path.segments),dispatcher.initial_positions[r],0) for r in dispatcher.robots}
        self.assertFalse(analytic_collision(histories[dispatcher.robots[0]],histories[dispatcher.robots[1]],.475,.475))
        self.assertGreaterEqual(initial.flow.records['a'].outbound_started,initial.flow.records['a'].release_time)
        for cid,robot,_,_,pickup,end in dispatcher.task_intervals:
            for pallet in initial.inventory_timeline.intervals:
                if pallet.cargo_id!=cid:
                    self.assertFalse(independent_loaded_pallet_collision(histories[robot],pallet.cell,max(pickup,pallet.start),min(end,pallet.end)))
    def test_failed_initial_clearance_keeps_original_world(self):
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        initial=self.make(1);plans={r:initial.clock.table.get(r) for r in initial.meters}
        inventory=dict(initial.flow.inventory);batteries={r:m.battery for r,m in initial.meters.items()}
        with self.assertRaisesRegex(ValueError,'no protected charger route'):
            FleetInitialConcurrentDispatcher(initial)
        self.assertEqual({r:initial.clock.table.get(r) for r in initial.meters},plans)
        self.assertEqual(initial.flow.inventory,inventory)
        self.assertEqual({r:m.battery for r,m in initial.meters.items()},batteries)
        self.assertEqual(initial.clock.flow.time,0);initial.flow.validate()
    def test_insufficient_reposition_energy_leaves_world_unchanged(self):
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        initial=self.make(0);robot='R-0002';initial.meters[robot].battery=Battery(500,100.01)
        plans={r:initial.clock.table.get(r) for r in initial.meters};energy=initial.meters[robot].battery
        with self.assertRaisesRegex(ValueError,'no protected charger route'):
            FleetInitialConcurrentDispatcher(initial)
        self.assertEqual({r:initial.clock.table.get(r) for r in initial.meters},plans)
        self.assertEqual(initial.meters[robot].battery,energy);self.assertEqual(initial.flow.time,0)
        initial.flow.validate()

class RuntimeIdleBlockerRecoveryTests(unittest.TestCase):
    def make(self,seed):
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.workload import Outbound
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,
            'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','IAACAAO'],
            'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},
                          {'id':'in2','row':4,'col':0,'type':'INBOUND'},
                          {'id':'out1','row':0,'col':6,'type':'OUTBOUND'},
                          {'id':'out2','row':4,'col':6,'type':'OUTBOUND'},
                          {'id':'ch','row':4,'col':3,'type':'CHARGING'}]})
        work=Workload((),(Outbound('a',0,'out1'),Outbound('b',0,'out2'),Outbound('c',0,'out1'),Outbound('d',0,'out2')),('a','b','c','d'))
        return initialize(Scenario.create(warehouse,work,ScenarioConfig(robot_count=4,seed=seed)))
    def test_runtime_clearance_resolves_stalled_four_vehicle_run(self):
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        from gridfleet.motion import Trajectory
        from test_continuous_oracle import analytic_collision
        initial=self.make(0);dispatcher=FleetInitialConcurrentDispatcher(initial)
        self.assertEqual(dispatcher.run(),'COMPLETED')
        self.assertTrue(any(at>0 for at,_,_,_ in dispatcher.repositions))
        self.assertTrue(all(c.state=='DEPARTED' and c.outbound_started>=c.release_time for c in initial.flow.records.values()))
        histories={r:Trajectory(tuple(s for path in dispatcher.paths[r] for s in path.segments),dispatcher.initial_positions[r],0) for r in dispatcher.robots}
        for index,robot in enumerate(dispatcher.robots):
            for other in dispatcher.robots[index+1:]:self.assertFalse(analytic_collision(histories[robot],histories[other],.475,.475))
        for cid,robot,_,_,pickup,end in dispatcher.task_intervals:
            for pallet in initial.inventory_timeline.intervals:
                if pallet.cargo_id!=cid:
                    self.assertFalse(independent_loaded_pallet_collision(histories[robot],pallet.cell,max(pickup,pallet.start),min(end,pallet.end)))
        initial.flow.validate();self.assertEqual(initial.flow.outbound_claims,{})
    def test_aged_ready_work_recovers_even_with_future_events(self):
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        initial=self.make(0);dispatcher=FleetInitialConcurrentDispatcher(initial);seen=[]
        dispatcher.runner.schedule_action(400,20,lambda world,at,runner:seen.append((at,len(dispatcher.repositions))))
        dispatcher.runner.schedule_action(1000,20,lambda world,at,runner:seen.append((at,len(dispatcher.repositions))))
        self.assertEqual(dispatcher.run(),'COMPLETED')
        self.assertTrue(any(400<=at<1000 for at,_,_,_ in dispatcher.repositions))
        self.assertEqual([when for when,_ in seen],[400,1000])
        from gridfleet.motion import Trajectory
        from test_continuous_oracle import analytic_collision
        histories={r:Trajectory(tuple(s for path in dispatcher.paths[r] for s in path.segments),dispatcher.initial_positions[r],0) for r in dispatcher.robots}
        for index,robot in enumerate(dispatcher.robots):
            for other in dispatcher.robots[index+1:]:self.assertFalse(analytic_collision(histories[robot],histories[other],.475,.475))
        for cid,robot,_,_,pickup,end in dispatcher.task_intervals:
            for pallet in initial.inventory_timeline.intervals:
                if pallet.cargo_id!=cid:
                    self.assertFalse(independent_loaded_pallet_collision(histories[robot],pallet.cell,max(pickup,pallet.start),min(end,pallet.end)))
        self.assertTrue(all(c.state=='DEPARTED' and c.outbound_started>=c.release_time for c in initial.flow.records.values()))
        initial.flow.validate()
    def test_unresolved_run_has_bounded_recovery_and_preserves_inventory(self):
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        initial=self.make(1);original={x.cargo_id:x.cell for x in initial.layout.stocks}
        dispatcher=FleetInitialConcurrentDispatcher(initial);self.assertEqual(dispatcher.run(),'STALLED')
        self.assertLessEqual(dispatcher._reposition_attempts,initial.scenario.config.max_local_recovery_attempts)
        self.assertIn('bounded',dispatcher.runner.engine.failure)
        history={item.cargo_id:item.cell for item in initial.inventory_timeline.intervals}
        self.assertEqual(history,original);initial.flow.validate()

class FutureEventStagnationTests(unittest.TestCase):
    def test_future_world_event_is_processed_before_blocker_recovery(self):
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.workload import Outbound
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,
            'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','IAACAAO'],
            'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},
                          {'id':'in2','row':4,'col':0,'type':'INBOUND'},
                          {'id':'out1','row':0,'col':6,'type':'OUTBOUND'},
                          {'id':'out2','row':4,'col':6,'type':'OUTBOUND'},
                          {'id':'ch','row':4,'col':3,'type':'CHARGING'}]})
        work=Workload((),(Outbound('a',0,'out1'),),('a',))
        initial=initialize(Scenario.create(warehouse,work,ScenarioConfig(robot_count=1,seed=1,loaded_power=10000000)))
        dispatcher=FleetInitialConcurrentDispatcher(initial);seen=[]
        dispatcher.runner.schedule_action(100,20,lambda world,at,runner:seen.append((at,len(dispatcher.repositions))))
        self.assertEqual(dispatcher.run(),'STALLED');self.assertEqual(seen,[(100,0)])
        self.assertEqual(initial.flow.records['a'].state,'STORED');initial.flow.validate()
    def test_stale_future_event_does_not_prevent_bounded_stall(self):
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.workload import Outbound
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,
            'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','IAACAAO'],
            'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},
                          {'id':'in2','row':4,'col':0,'type':'INBOUND'},
                          {'id':'out1','row':0,'col':6,'type':'OUTBOUND'},
                          {'id':'out2','row':4,'col':6,'type':'OUTBOUND'},
                          {'id':'ch','row':4,'col':3,'type':'CHARGING'}]})
        work=Workload((),(Outbound('a',0,'out1'),),('a',))
        initial=initialize(Scenario.create(warehouse,work,ScenarioConfig(robot_count=1,seed=1,loaded_power=10000000)))
        dispatcher=FleetInitialConcurrentDispatcher(initial);called=[];engine=dispatcher.runner.engine
        engine.set_version('stale-test',1)
        dispatcher.runner.schedule_action(100,20,lambda world,at,runner:called.append(at),entity='stale-test',version=1)
        engine.set_version('stale-test',2)
        self.assertEqual(dispatcher.run(),'STALLED');self.assertEqual(called,[])
        self.assertLess(initial.flow.time,100);self.assertEqual(initial.flow.records['a'].state,'STORED')
    def test_ten_four_vehicle_seeds_keep_continuous_safety(self):
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        from gridfleet.motion import Trajectory
        from test_continuous_oracle import analytic_collision
        statuses=set()
        for seed in range(10):
            with self.subTest(seed=seed):
                initial=RuntimeIdleBlockerRecoveryTests().make(seed);dispatcher=FleetInitialConcurrentDispatcher(initial)
                status=dispatcher.run();self.assertIn(status,('COMPLETED','STALLED'));statuses.add(status)
                self.assertTrue(all(item.state!='DEPARTED' or item.outbound_started>=item.release_time for item in initial.flow.records.values()))
                self.assertEqual({x.cargo_id:x.cell for x in initial.inventory_timeline.intervals},{x.cargo_id:x.cell for x in initial.layout.stocks})
                histories={}
                for robot in dispatcher.robots:
                    paths=dispatcher.paths[robot]+([] if dispatcher.charge_runner is None else dispatcher.charge_runner.paths.get(robot,[]))
                    paths=sorted(paths,key=lambda path:path.start_time)
                    for previous,current in zip(paths,paths[1:]):self.assertEqual(previous.position_at(previous.end_time),current.initial)
                    histories[robot]=Trajectory(tuple(s for path in paths for s in path.segments),dispatcher.initial_positions[robot],0)
                for index,robot in enumerate(dispatcher.robots):
                    for other in dispatcher.robots[index+1:]:
                        self.assertFalse(analytic_collision(histories[robot],histories[other],.475,.475))
                for cid,robot,_,_,pickup,end in dispatcher.task_intervals:
                    for pallet in initial.inventory_timeline.intervals:
                        if pallet.cargo_id!=cid:
                            self.assertFalse(independent_loaded_pallet_collision(histories[robot],pallet.cell,max(pickup,pallet.start),min(end,pallet.end)))
                self.assertTrue(all(m.battery.remaining_wh>=m.config.energy_reserve*m.battery.capacity_wh for m in initial.meters.values()))
                initial.flow.validate()
        self.assertEqual(statuses,{'COMPLETED','STALLED'})

class FleetSteppingDeterminismTests(unittest.TestCase):
    def test_paused_single_steps_match_real_headless_run(self):
        from dataclasses import asdict
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        def signature(initial,dispatcher):
            return {'assignments':dispatcher.assignments,'repositions':dispatcher.repositions,
                    'events':dispatcher.workload_events.events,
                    'processed':[(e.time,e.priority,e.kind,e.entity,e.version) for e in dispatcher.runner.engine.processed],
                    'cargo':[asdict(initial.flow.records[cid]) for cid in sorted(initial.flow.records)],
                    'inventory':[asdict(x) for x in initial.inventory_timeline.intervals],
                    'energy':{r:m.battery.remaining_wh for r,m in initial.meters.items()},
                    'paths':{r:[asdict(p) for p in paths] for r,paths in dispatcher.paths.items()},'time':initial.flow.time}
        headless=RuntimeIdleBlockerRecoveryTests().make(0);run=FleetInitialConcurrentDispatcher(headless)
        self.assertEqual(run.run(),'COMPLETED');expected=signature(headless,run)
        stepped=RuntimeIdleBlockerRecoveryTests().make(0);other=FleetInitialConcurrentDispatcher(stepped)
        engine=other.runner.engine;engine.start();engine.pause();self.assertEqual(engine.time,0)
        while engine.next_time is not None:
            before=engine.time;engine.step()
            self.assertEqual(engine.status,'PAUSED');self.assertGreaterEqual(engine.time,before)
            self.assertEqual(engine.time,stepped.flow.time)
        engine.finish(all_terminal=all(x.state in ('DEPARTED','REJECTED') for x in stepped.flow.records.values()))
        self.assertEqual(engine.status,'COMPLETED');self.assertEqual(signature(stepped,other),expected)

class PauseResumeRunnerTests(unittest.TestCase):
    def test_shared_runner_stops_at_pause_and_resumes_future_event(self):
        from gridfleet.shared_execution import SharedExecution
        flow=CargoFlow(MAP,Workload((),(),()),(),validate_temporal(MAP,()))
        table=ReservationTable(4,6,cell_size=1,half_row=.475,half_col=.475,time_buffer=.01,warehouse_map=MAP)
        table.commit('r',build_trajectory([(2,2)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2))
        world=WorldClock(flow,table,{'r':EnergyMeter(Battery(500,500),ScenarioConfig(),robot_id='r')},InventoryTimeline(MAP))
        runner=SharedExecution(world,[],minimums={'r':25});seen=[]
        runner.schedule_action(5,0,lambda world,at,shared:shared.engine.pause())
        runner.schedule_action(10,0,lambda world,at,shared:seen.append(at))
        self.assertEqual(runner.run(),5);self.assertEqual(runner.engine.status,'PAUSED');self.assertEqual(seen,[])
        with self.assertRaises(ValueError):runner.run()
        self.assertEqual(world.flow.time,5);runner.engine.resume();self.assertEqual(runner.run(),10)
        self.assertEqual(seen,[10]);self.assertEqual(runner.engine.status,'COMPLETED')
        self.assertAlmostEqual(world.meters['r'].battery.remaining_wh,500-10*10/3600)
    def test_real_fleet_can_pause_and_resume_without_early_termination(self):
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        initial=RuntimeIdleBlockerRecoveryTests().make(0);dispatcher=FleetInitialConcurrentDispatcher(initial)
        dispatcher.runner.schedule_action(1,20,lambda world,at,runner:runner.engine.pause())
        self.assertEqual(dispatcher.run(),'PAUSED');self.assertEqual(initial.flow.time,1)
        self.assertTrue(any(item.state not in ('DEPARTED','REJECTED') for item in initial.flow.records.values()))
        with self.assertRaises(ValueError):dispatcher.run()
        dispatcher.runner.engine.resume();self.assertEqual(dispatcher.run(),'COMPLETED')
        self.assertTrue(all(item.state=='DEPARTED' and item.outbound_started>=item.release_time for item in initial.flow.records.values()))
    def test_single_order_runners_pause_then_resume_real_work(self):
        from gridfleet.direct_dispatch import DirectCrossdockDispatcher
        from gridfleet.single_order_dispatch import SingleOrderDispatcher
        from gridfleet.workload import Inbound,Outbound
        for kind in ('direct','single'):
            with self.subTest(kind=kind):
                release=0 if kind=='direct' else 100
                work=Workload((Inbound('a',0,'in'),),(Outbound('a',release,'out'),),())
                flow=CargoFlow(MAP,work,(),validate_temporal(MAP,()))
                table=ReservationTable(4,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
                table.commit('r',build_trajectory([(2,2)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2))
                world=WorldClock(flow,table,{'r':EnergyMeter(Battery(500,500),ScenarioConfig(),robot_id='r')},InventoryTimeline(MAP))
                dispatcher=(DirectCrossdockDispatcher if kind=='direct' else SingleOrderDispatcher)(world,work)
                dispatcher.runner.schedule_action(1,20,lambda world,at,runner:runner.engine.pause())
                self.assertEqual(dispatcher.run(),'PAUSED');self.assertEqual(flow.time,1)
                dispatcher.runner.engine.resume();self.assertEqual(dispatcher.run(),'COMPLETED')
                self.assertEqual(flow.records['a'].state,'DEPARTED');self.assertGreaterEqual(flow.records['a'].outbound_started,release)
    def test_serial_mixed_runner_pause_then_resumes(self):
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.serial_mixed_dispatch import SerialMixedDispatcher
        from gridfleet.workload import Inbound,Outbound
        from test_storage import MAP as LINE_MAP
        work=Workload((Inbound('a',0,'in'),Inbound('b',0,'in')),(Outbound('a',40,'out'),Outbound('b',1,'out')),())
        initial=initialize(Scenario.create(LINE_MAP,work,ScenarioConfig(robot_count=1)))
        dispatcher=SerialMixedDispatcher(initial);dispatcher.runner.schedule_action(1,20,lambda world,at,runner:runner.engine.pause())
        self.assertEqual(dispatcher.run(),'PAUSED');self.assertEqual(initial.flow.time,1)
        dispatcher.runner.engine.resume();self.assertEqual(dispatcher.run(),'COMPLETED')
        self.assertTrue(all(item.state=='DEPARTED' and item.outbound_started>=item.release_time for item in initial.flow.records.values()))

class RealRunStatusReportTests(unittest.TestCase):
    def test_stalled_fleet_reports_actual_unfinished_states_and_engine_reason(self):
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        from gridfleet.metrics import run_status_report
        initial=RuntimeIdleBlockerRecoveryTests().make(1);dispatcher=FleetInitialConcurrentDispatcher(initial)
        self.assertEqual(dispatcher.run(),'STALLED');report=run_status_report(dispatcher.runner)
        self.assertEqual(report.status,'STALLED');self.assertEqual(report.engine_reason,dispatcher.runner.engine.failure)
        self.assertEqual(report.logical_seconds,initial.flow.time);self.assertIsNone(report.next_event_at)
        self.assertEqual(report.cargo.planned_outbound,4);self.assertEqual(report.cargo.unfinished_outbound,len(report.unfinished))
        expected={x.cargo_id:(x.state,x.cell,x.reserved_cell,x.robot,x.reason) for x in initial.flow.records.values() if x.state not in ('DEPARTED','REJECTED')}
        actual={x.cargo_id:(x.state,x.cell,x.reserved_cell,x.robot,x.reason) for x in report.unfinished}
        self.assertEqual(actual,expected);self.assertTrue(actual)
    def test_paused_report_shows_actual_future_event_without_fabricated_reason(self):
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        from gridfleet.metrics import run_status_report
        initial=RuntimeIdleBlockerRecoveryTests().make(0);dispatcher=FleetInitialConcurrentDispatcher(initial)
        dispatcher.runner.schedule_action(1,20,lambda world,at,runner:runner.engine.pause())
        self.assertEqual(dispatcher.run(),'PAUSED');report=run_status_report(dispatcher.runner)
        self.assertEqual(report.status,'PAUSED');self.assertEqual(report.logical_seconds,1)
        self.assertIsNone(report.engine_reason);self.assertGreater(report.next_event_at,1)
        self.assertEqual(len(report.unfinished),4)
        for item in report.unfinished:
            cargo=initial.flow.records[item.cargo_id]
            self.assertEqual((item.claimed_outbound_robot,item.pending_outbound_robot,item.pending_drop_until),
                             (cargo.claimed_outbound_robot,cargo.pending_outbound_robot,cargo.pending_drop_until))
        dispatcher.runner.engine.resume();self.assertEqual(dispatcher.run(),'COMPLETED')
        finished=run_status_report(dispatcher.runner);self.assertEqual(finished.unfinished,())
        self.assertEqual(finished.cargo.completed_outbound,4);self.assertIsNone(finished.engine_reason)

class RealFleetResourceReportTests(unittest.TestCase):
    def test_report_matches_executed_trajectory_and_energy(self):
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        from gridfleet.metrics import fleet_resource_report
        initial=RuntimeIdleBlockerRecoveryTests().make(0);dispatcher=FleetInitialConcurrentDispatcher(initial)
        self.assertEqual(dispatcher.run(),'COMPLETED');reports=fleet_resource_report(initial.clock)
        self.assertEqual(len(reports),4)
        for item in reports:
            meter=initial.meters[item.robot_id];paths=dispatcher.paths[item.robot_id]
            if dispatcher.charge_runner is not None:paths=paths+dispatcher.charge_runner.paths.get(item.robot_id,[])
            actual_distance=sum(segment.profile.distance for trajectory in paths for segment in trajectory.segments)
            self.assertTrue(item.distance_complete);self.assertAlmostEqual(item.total_distance_m,actual_distance)
            self.assertAlmostEqual(item.total_distance_m,item.empty_distance_m+item.loaded_distance_m)
            self.assertAlmostEqual(sum(seconds for _,seconds in item.state_seconds),initial.flow.time)
            states=dict(item.state_seconds);productive=sum(states.get(k,0) for k in ('LOADED_MOVE','LIFT','DROP'))
            self.assertAlmostEqual(item.observed_seconds,initial.flow.time)
            self.assertAlmostEqual(item.productive_seconds,productive)
            self.assertAlmostEqual(item.productive_utilization,productive/initial.flow.time)
            self.assertAlmostEqual(item.empty_motion_fraction,states.get('EMPTY_MOVE',0)/initial.flow.time)
            self.assertAlmostEqual(item.waiting_fraction,states.get('WAIT',0)/initial.flow.time)
            self.assertAlmostEqual(item.charging_fraction,states.get('CHARGING',0)/initial.flow.time)
            self.assertAlmostEqual(500+item.charged_wh-item.consumed_wh,item.remaining_wh,places=7)
            self.assertEqual(item.remaining_wh,meter.battery.remaining_wh)
        self.assertGreater(sum(item.loaded_distance_m for item in reports),0)

class RealInventoryPerformanceTests(unittest.TestCase):
    def test_inventory_integral_and_throughput_use_real_fleet_history(self):
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        from gridfleet.metrics import run_performance_report
        initial=RuntimeIdleBlockerRecoveryTests().make(0);dispatcher=FleetInitialConcurrentDispatcher(initial)
        before=run_performance_report(dispatcher.runner)
        self.assertEqual(before.inventory.current_count,4);self.assertEqual(before.inventory.peak_count,4)
        self.assertIsNone(before.inventory.mean_count);self.assertIsNone(before.completed_per_hour)
        self.assertIsNone(before.makespan_seconds)
        self.assertEqual(dispatcher.run(),'COMPLETED');report=run_performance_report(dispatcher.runner)
        horizon=initial.flow.time
        expected=sum(min(item.end,horizon)-item.start for item in initial.inventory_timeline.intervals)
        self.assertEqual(report.completed_outbound,4);self.assertAlmostEqual(report.completed_per_hour,4*3600/horizon)
        self.assertEqual(report.makespan_seconds,horizon);self.assertEqual(report.inventory.current_count,0)
        self.assertEqual(report.inventory.peak_count,4);self.assertAlmostEqual(report.inventory.pallet_seconds,expected)
        self.assertAlmostEqual(report.inventory.mean_count,expected/horizon)
    def test_paused_snapshot_does_not_claim_final_makespan(self):
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        from gridfleet.metrics import run_performance_report
        initial=RuntimeIdleBlockerRecoveryTests().make(0);dispatcher=FleetInitialConcurrentDispatcher(initial)
        dispatcher.runner.schedule_action(1,20,lambda world,at,runner:runner.engine.pause())
        self.assertEqual(dispatcher.run(),'PAUSED');report=run_performance_report(dispatcher.runner)
        self.assertEqual(report.logical_seconds,1);self.assertIsNone(report.makespan_seconds)
        self.assertEqual(report.completed_outbound,0);self.assertEqual(report.completed_per_hour,0)
        self.assertEqual(report.inventory.current_count,4);self.assertEqual(report.inventory.mean_count,4)
    def test_finished_shared_runner_with_pending_cargo_has_no_final_makespan(self):
        from gridfleet.metrics import run_performance_report
        from gridfleet.shared_execution import SharedExecution
        from gridfleet.workload import Inbound,Outbound
        work=Workload((Inbound('a',10,'in'),),(Outbound('a',20,'out'),),())
        flow=CargoFlow(MAP,work,(),validate_temporal(MAP,()))
        table=ReservationTable(4,6,cell_size=1,half_row=.475,half_col=.475,time_buffer=.01,warehouse_map=MAP)
        table.commit('r',build_trajectory([(2,2)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2))
        world=WorldClock(flow,table,{'r':EnergyMeter(Battery(500,500),ScenarioConfig(),robot_id='r')},InventoryTimeline(MAP))
        runner=SharedExecution(world,[],minimums={'r':25});runner.run()
        self.assertEqual(runner.engine.status,'COMPLETED');self.assertEqual(flow.records['a'].state,'NOT_ARRIVED')
        report=run_performance_report(runner)
        self.assertIsNone(report.makespan_seconds);self.assertEqual(report.completed_outbound,0)

class ZeroDurationResourceReportTests(unittest.TestCase):
    def test_no_time_sample_produces_unknown_utilization(self):
        from gridfleet.metrics import fleet_resource_report
        initial=RuntimeIdleBlockerRecoveryTests().make(0)
        for item in fleet_resource_report(initial.clock):
            self.assertEqual(item.observed_seconds,0)
            self.assertIsNone(item.productive_utilization);self.assertIsNone(item.empty_motion_fraction)
            self.assertIsNone(item.waiting_fraction);self.assertIsNone(item.charging_fraction)

class MixedInboundFutureReleaseTests(unittest.TestCase):
    def test_inbound_waits_for_release_when_storage_task_energy_is_infeasible(self):
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.serial_mixed_dispatch import SerialMixedDispatcher
        from gridfleet.workload import Inbound,Outbound
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':3,'cols':7,'cellSizeMeters':1,
            'grid':['IOXXXXX','AAAAAAC','XXXXXSS'],
            'facilities':[{'id':'in','row':0,'col':0,'type':'INBOUND'},
                          {'id':'out','row':0,'col':1,'type':'OUTBOUND'},
                          {'id':'ch','row':1,'col':6,'type':'CHARGING'}]})
        work=Workload((Inbound('a',0,'in'),),(Outbound('a',20,'out'),),())
        config=ScenarioConfig(robot_count=1,seed=1,battery_capacity_wh=100,initial_soc=.95,loaded_power=40000)
        initial=initialize(Scenario.create(warehouse,work,config));dispatcher=SerialMixedDispatcher(initial)
        self.assertEqual(dispatcher.run(),'COMPLETED')
        cargo=initial.flow.records['a'];self.assertEqual(cargo.state,'DEPARTED')
        self.assertGreaterEqual(cargo.outbound_started,20);self.assertIsNone(cargo.stored_at)

    def test_crossdock_candidate_respects_transaction_energy_bound(self):
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.serial_mixed_dispatch import SerialMixedDispatcher
        from gridfleet.workload import Inbound,Outbound
        warehouse=WarehouseMap.from_dict({"schemaVersion":1,"rows":3,"cols":7,"cellSizeMeters":1,
            "grid":["IOXXXXX","AAAAAAC","SSSSSSS"],
            "facilities":[{"id":"in","row":0,"col":0,"type":"INBOUND"},
                          {"id":"out","row":0,"col":1,"type":"OUTBOUND"},
                          {"id":"ch","row":1,"col":6,"type":"CHARGING"}]})
        work=Workload((Inbound("a",0,"in"),),(Outbound("a",0,"out"),),())
        config=ScenarioConfig(robot_count=1,seed=1,battery_capacity_wh=100,initial_soc=.95,loaded_power=85000)
        initial=initialize(Scenario.create(warehouse,work,config));dispatcher=SerialMixedDispatcher(initial)
        with self.assertRaisesRegex(ValueError,"no pending mixed task has a safe route and energy budget"):
            dispatcher.run()
        cargo=initial.flow.records["a"];self.assertEqual(cargo.state,"AT_INBOUND")
        self.assertIsNone(cargo.pending_robot);self.assertEqual(dispatcher.assignments,[])

class CandidateEnergyBoundTests(unittest.TestCase):
    def test_outbound_candidate_covers_lift_window_conservative_idle_energy(self):
        from gridfleet.energy import energy_for,trajectory_energy
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.serial_initial_dispatch import SerialInitialDispatcher
        from gridfleet.workload import Outbound
        from test_storage import MAP as LINE_MAP
        config=ScenarioConfig(robot_count=1,idle_power=3600)
        initial=initialize(Scenario.create(LINE_MAP,Workload((),(Outbound('a',0,'out'),),('a',)),config))
        dispatcher=SerialInitialDispatcher(initial);world=initial.clock
        cargo=world.flow.records['a'];approach,move,charger,_=dispatcher._candidate(world,cargo,0)
        old_task=(trajectory_energy(approach,move_power_w=config.empty_power,idle_power_w=config.idle_power)
                  +trajectory_energy(move,move_power_w=config.loaded_power,idle_power_w=config.idle_power)
                  +energy_for(config.lift_drop_power,config.lift_time+config.drop_time))
        between=old_task+charger+config.energy_reserve*config.battery_capacity_wh+energy_for(config.idle_power,config.lift_time)/2
        world.meters[dispatcher.robot].battery=Battery(config.battery_capacity_wh,between)
        self.assertIsNone(dispatcher._candidate(world,cargo,0))
    def test_inbound_candidate_covers_lift_window_conservative_idle_energy(self):
        from gridfleet.energy import energy_for,trajectory_energy
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.serial_mixed_dispatch import SerialMixedDispatcher
        from gridfleet.workload import Inbound,Outbound
        from test_storage import MAP as LINE_MAP
        config=ScenarioConfig(robot_count=1,idle_power=3600)
        work=Workload((Inbound('a',0,'in'),),(Outbound('a',100,'out'),),())
        initial=initialize(Scenario.create(LINE_MAP,work,config));dispatcher=SerialMixedDispatcher(initial)
        world=initial.clock;world.flow.arrive('a',0);world.flow.admit('in',0);cargo=world.flow.records['a']
        _,_,direct,approach,move,charger,_=dispatcher._inbound_candidate(world,cargo,0)
        self.assertFalse(direct)
        old_task=(trajectory_energy(approach,move_power_w=config.empty_power,idle_power_w=config.idle_power)
                  +trajectory_energy(move,move_power_w=config.loaded_power,idle_power_w=config.idle_power)
                  +energy_for(config.lift_drop_power,config.lift_time+config.drop_time))
        between=old_task+charger+config.energy_reserve*config.battery_capacity_wh+energy_for(config.idle_power,config.lift_time)/2
        world.meters[dispatcher.robot].battery=Battery(config.battery_capacity_wh,between)
        self.assertIsNone(dispatcher._inbound_candidate(world,cargo,0))

class NearestAgingIntegrationTests(unittest.TestCase):
    def test_real_initial_tasks_apply_aging_before_nearest_assignment(self):
        from gridfleet.priority import PriorityWeights
        from gridfleet.initialize import initialize
        from gridfleet.scenario import AlgorithmSettings,Scenario
        from gridfleet.serial_initial_dispatch import SerialInitialDispatcher
        from gridfleet.workload import Outbound
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,
            'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','IAACAAO'],
            'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},
                          {'id':'in2','row':4,'col':0,'type':'INBOUND'},
                          {'id':'out1','row':0,'col':6,'type':'OUTBOUND'},
                          {'id':'out2','row':4,'col':6,'type':'OUTBOUND'},
                          {'id':'ch','row':4,'col':3,'type':'CHARGING'}]})
        work=Workload((),(Outbound('z-old',0,'out1'),Outbound('a-new',300,'out2')),('z-old','a-new'))
        weights=PriorityWeights(type=1,wait=0,queue=0,storage=0,unblock=0)
        initial=initialize(Scenario.create(warehouse,work,ScenarioConfig(robot_count=1,assignment='nearest'),AlgorithmSettings(priority_weights=weights)))
        dispatcher=SerialInitialDispatcher(initial);world=initial.clock
        world.advance(0,301,minimums=dispatcher.floors)
        ready=world.flow.ready_outbound(301)
        self.assertEqual({cid for cid,_ in ready},{'z-old','a-new'})
        self.assertEqual(dispatcher._select(world,301,ready)[0],'z-old')

class IntermediateStopPreemptionTests(unittest.TestCase):
    def test_energy_guard_failure_restores_original_approach(self):
        from unittest.mock import patch
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.workload import Outbound
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,
            'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','IAACAAO'],
            'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},
                          {'id':'in2','row':4,'col':0,'type':'INBOUND'},
                          {'id':'out1','row':0,'col':6,'type':'OUTBOUND'},
                          {'id':'out2','row':4,'col':6,'type':'OUTBOUND'},
                          {'id':'ch','row':4,'col':3,'type':'CHARGING'}]})
        work=Workload((),(Outbound('a',0,'out1'),),('a',))
        initial=initialize(Scenario.create(warehouse,work,ScenarioConfig(robot_count=1,seed=1)))
        dispatcher=FleetInitialConcurrentDispatcher(initial);state={};original=dispatcher._refresh_idle_energy
        def guarded(world,at,runner):
            if state and at==state['stop'] and state['robot'] not in dispatcher.claims:
                state['guard_called']=True
                raise ValueError('injected unavailable charger route')
            return original(world,at,runner)
        def request(world,at,runner):
            robot=next(iter(dispatcher.claims));plan=world.table.get(robot)
            state.update(robot=robot,version=plan.version,arrival=dispatcher.claims[robot][1],
                         stop=next(s.end_time for s in plan.trajectory.segments if s.start_time<=at<s.end_time))
            self.assertLess(state['stop'],state['arrival'])
            dispatcher.request_claim_preemption(robot,at)
            def inspect(current,when,shared):
                self.assertTrue(state.get('guard_called'))
                self.assertEqual(current.table.get(robot).version,state['version'])
                self.assertEqual(current.flow.outbound_claims[robot],'a')
                self.assertIn(robot,shared.members);self.assertIn(robot,dispatcher.preempt_pending)
                self.assertEqual(dispatcher.cancelled_claims,[]);state['inspected']=True
            runner.schedule_action(state['stop'],2,inspect)
        dispatcher.runner.schedule_action(.1,20,request)
        with patch.object(dispatcher,'_refresh_idle_energy',side_effect=guarded):
            self.assertEqual(dispatcher.run(),'COMPLETED')
        self.assertTrue(state.get('inspected'))
        self.assertEqual(dispatcher.cancelled_claims[0][0],state['arrival'])
        self.assertEqual(initial.flow.records['a'].state,'DEPARTED')

class ConcurrentLoadedWaitTests(unittest.TestCase):
    def run_scenario(self,fail_guard=False,wait_at_lift=False,at_last=False,wait_at_drop=False,drop_wait=3,at_turn=False):
        from contextlib import nullcontext
        from unittest.mock import patch
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.workload import Outbound
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,
            'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','IAACAAO'],
            'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},
                          {'id':'in2','row':4,'col':0,'type':'INBOUND'},
                          {'id':'out1','row':0,'col':6,'type':'OUTBOUND'},
                          {'id':'out2','row':4,'col':6,'type':'OUTBOUND'},
                          {'id':'ch','row':4,'col':3,'type':'CHARGING'}]})
        work=Workload((),(Outbound('a',0,'out1'),Outbound('b',0,'out2')),('a','b'))
        initial=initialize(Scenario.create(warehouse,work,ScenarioConfig(robot_count=2,seed=1)))
        dispatcher=FleetInitialConcurrentDispatcher(initial);state={};original=dispatcher._refresh_idle_energy
        def observe(world,at,runner):
            if state:return
            if wait_at_drop:
                for cargo in world.flow.records.values():
                    if cargo.pending_delivery_until is None:continue
                    robot=cargo.robot;cid=cargo.cargo_id;plan=world.table.get(robot)
                    state.update(robot=robot,cargo=cid,stop=cargo.pending_delivery_until,
                                 version=plan.version,drop_start=at)
                    def request(current,when,shared):
                        self.assertEqual(current.flow.carriers[robot],cid)
                        self.assertEqual(current.flow.records[cid].state,"CARRIED_OUTBOUND")
                        self.assertEqual(current.meters[robot].state,"DROP")
                        dispatcher.request_carried_wait(robot,when,drop_wait)
                    def inspect(current,when,shared):
                        self.assertNotIn(robot,current.flow.carriers)
                        self.assertEqual(current.flow.records[cid].state,"AT_OUTBOUND")
                        self.assertEqual(current.meters[robot].state,"WAIT")
                        self.assertIn(robot,dispatcher.empty_holds);state["observed_wait"]=True
                    runner.schedule_action(at+.1,20,request)
                    if not fail_guard:runner.schedule_action(state["stop"]+1,20,inspect)
                    return
                return
            if wait_at_lift:
                for robot,cid in sorted(world.flow.busy_robots.items()):
                    cargo=world.flow.records[cid];plan=world.table.get(robot)
                    if cargo.pending_outbound_robot!=robot:continue
                    state.update(robot=robot,cargo=cid,stop=cargo.pending_outbound_until,
                                 version=plan.version,old_end=plan.trajectory.end_time,lift_start=at)
                    def request(current,when,shared):
                        self.assertIn(robot,current.flow.busy_robots)
                        self.assertNotIn(robot,current.flow.carriers)
                        self.assertIn(cid,current.flow.inventory.values())
                        dispatcher.request_carried_wait(robot,when,3)
                    def inspect(current,when,shared):
                        self.assertEqual(current.flow.carriers[robot],cid)
                        self.assertEqual(current.table.get(robot).trajectory.position_at(when),plan.trajectory.position_at(state["stop"]))
                        self.assertEqual(current.meters[robot].state,"WAIT")
                        state["observed_wait"]=True
                    runner.schedule_action(at+.1,20,request)
                    if not fail_guard:runner.schedule_action(state["stop"]+1,20,inspect)
                    return
                return
            for robot in sorted(world.flow.carriers):
                member=runner.members.get(robot);plan=world.table.get(robot)
                segments=[s for s in plan.trajectory.segments if s.end_time>at]
                if member is not None and getattr(member,'loaded',False) and len(segments)>1:
                    chosen=segments[-1] if at_last else segments[0]
                    request_time=chosen.end_time+.25 if at_turn else chosen.start_time+.1
                    stop=request_time if at_turn else chosen.end_time
                    state.update(robot=robot,cargo=world.flow.carriers[robot],stop=stop,
                                 version=plan.version,old_end=plan.trajectory.end_time)
                    runner.schedule_action(request_time,20,lambda current,when,shared:dispatcher.request_carried_wait(robot,when,3))
                    if not fail_guard:
                        def inspect(current,when,shared):
                            self.assertEqual(current.flow.carriers[robot],state["cargo"])
                            self.assertEqual(current.table.get(robot).trajectory.position_at(when),chosen.end)
                            self.assertEqual(current.meters[robot].state,"WAIT")
                            state["observed_wait"]=True
                        runner.schedule_action(stop+1,20,inspect)
                    break
        def guard(world,at,runner):
            if state and not state.get('guard_called') and at==state['stop'] and (world.table.get(state['robot']).version>state['version'] or state['robot'] in dispatcher.empty_holds):
                state['guard_called']=True
                raise ValueError('injected idle energy guard failure')
            return original(world,at,runner)
        dispatcher.runner.add_after_batch(observe)
        with patch.object(dispatcher,'_refresh_idle_energy',side_effect=guard) if fail_guard else nullcontext():
            self.assertEqual(dispatcher.run(),'COMPLETED')
        self.assertTrue(state);self.assertTrue(all(c.state=='DEPARTED' for c in initial.flow.records.values()))
        return initial,dispatcher,state
    def test_carrier_waits_and_completes_with_other_robot_without_collision(self):
        from gridfleet.motion import Trajectory
        from test_continuous_oracle import analytic_collision
        initial,dispatcher,state=self.run_scenario()
        self.assertEqual(dispatcher.loaded_waits,[(state['stop'],state['robot'],3)])
        self.assertEqual(dispatcher.loaded_wait_rejections,[]);self.assertTrue(state.get("observed_wait"))
        paths=dispatcher.paths[state['robot']];delayed=next(p for p in paths if p.start_time==state['stop'])
        self.assertEqual(delayed.position_at(state['stop']),delayed.position_at(state['stop']+3))
        histories=[Trajectory(tuple(s for path in dispatcher.paths[r] for s in path.segments),dispatcher.initial_positions[r],0) for r in dispatcher.robots]
        self.assertFalse(analytic_collision(histories[0],histories[1],.475,.475))
        self.assertTrue(all(initial.clock.meters[r].battery.remaining_wh>=25 for r in dispatcher.robots))
    def test_carrier_already_stopped_for_turn_waits_immediately(self):
        initial,dispatcher,state=self.run_scenario(at_turn=True)
        self.assertEqual(dispatcher.loaded_waits,[(state["stop"],state["robot"],3)])
        self.assertTrue(state.get("observed_wait"))

    def test_request_during_lift_waits_for_atomic_completion(self):
        initial,dispatcher,state=self.run_scenario(wait_at_lift=True)
        self.assertEqual(dispatcher.loaded_waits,[(state["stop"],state["robot"],3)])
        self.assertTrue(state.get("observed_wait"))
        self.assertAlmostEqual(state["stop"]-state["lift_start"],initial.scenario.config.lift_time)

    def test_final_segment_request_holds_carried_cargo_at_outbound(self):
        from gridfleet.motion import Trajectory
        from test_continuous_oracle import analytic_collision
        initial,dispatcher,state=self.run_scenario(at_last=True)
        self.assertAlmostEqual(state["stop"],state["old_end"])
        self.assertEqual(dispatcher.loaded_waits,[(state["stop"],state["robot"],3)])
        self.assertTrue(state.get("observed_wait"));self.assertEqual(dispatcher.loaded_holds,{})
        self.assertGreaterEqual(initial.clock.meters[state["robot"]].state_seconds["WAIT"],3)
        histories=[Trajectory(tuple(s for path in dispatcher.paths[r] for s in path.segments),dispatcher.initial_positions[r],0) for r in dispatcher.robots]
        self.assertFalse(analytic_collision(histories[0],histories[1],.475,.475))

    def test_destination_wait_guard_failure_restores_original_delivery(self):
        initial,dispatcher,state=self.run_scenario(fail_guard=True,at_last=True)
        self.assertEqual(dispatcher.loaded_waits,[]);self.assertEqual(len(dispatcher.loaded_wait_rejections),1)
        self.assertEqual(dispatcher.loaded_holds,{})

    def test_request_during_drop_waits_until_atomic_delivery_finishes(self):
        initial,dispatcher,state=self.run_scenario(wait_at_drop=True)
        self.assertEqual(dispatcher.post_drop_waits,[(state["stop"],state["robot"],3)])
        self.assertTrue(state.get("observed_wait"));self.assertEqual(dispatcher.empty_holds,{})
        self.assertAlmostEqual(state["stop"]-state["drop_start"],initial.scenario.config.drop_time)

    def test_post_drop_wait_can_outlast_cargo_departure(self):
        initial,dispatcher,state=self.run_scenario(wait_at_drop=True,drop_wait=60)
        cargo=initial.flow.records[state["cargo"]]
        self.assertLess(cargo.departed_time,state["stop"]+60)
        self.assertGreaterEqual(initial.clock.flow.time,state["stop"]+60)
        self.assertEqual(dispatcher.post_drop_waits,[(state["stop"],state["robot"],60)])
        self.assertEqual(dispatcher.empty_holds,{})

    def test_post_drop_guard_failure_keeps_delivery_and_releases_vehicle(self):
        initial,dispatcher,state=self.run_scenario(wait_at_drop=True,fail_guard=True)
        self.assertEqual(dispatcher.post_drop_waits,[]);self.assertEqual(dispatcher.empty_holds,{})
        self.assertEqual(len(dispatcher.loaded_wait_rejections),1)

    def test_lift_wait_guard_failure_preserves_post_lift_execution(self):
        initial,dispatcher,state=self.run_scenario(fail_guard=True,wait_at_lift=True)
        self.assertEqual(dispatcher.loaded_waits,[]);self.assertEqual(len(dispatcher.loaded_wait_rejections),1)
        self.assertTrue(any(e.entity==state["robot"] and e.version==state["version"] and e.time>state["stop"] for e in dispatcher.runner.engine.processed))

    def test_failed_safety_recheck_preserves_original_loaded_route(self):
        initial,dispatcher,state=self.run_scenario(fail_guard=True)
        self.assertEqual(dispatcher.loaded_waits,[]);self.assertEqual(len(dispatcher.loaded_wait_rejections),1)
        self.assertIn('injected idle energy guard failure',dispatcher.loaded_wait_rejections[0][2])
        self.assertTrue(any(e.entity==state['robot'] and e.version==state['version'] and e.time>state['stop'] for e in dispatcher.runner.engine.processed))

class TurningEmptyPreemptionTests(unittest.TestCase):
    def test_empty_claim_requested_while_turning_cancels_at_current_stop(self):
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        from gridfleet.initialize import initialize
        from gridfleet.scenario import Scenario
        from gridfleet.workload import Outbound
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,
            'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','IAACAAO'],
            'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},
                          {'id':'in2','row':4,'col':0,'type':'INBOUND'},
                          {'id':'out1','row':0,'col':6,'type':'OUTBOUND'},
                          {'id':'out2','row':4,'col':6,'type':'OUTBOUND'},
                          {'id':'ch','row':4,'col':3,'type':'CHARGING'}]})
        work=Workload((),(Outbound('a',0,'out1'),),('a',))
        initial=initialize(Scenario.create(warehouse,work,ScenarioConfig(robot_count=1,seed=1)))
        dispatcher=FleetInitialConcurrentDispatcher(initial);state={}
        def observe(world,at,runner):
            if state or not dispatcher.claims:return
            robot=next(iter(dispatcher.claims));plan=world.table.get(robot);arrival=dispatcher.claims[robot][1]
            first=next(s for s in plan.trajectory.segments if s.end_time<arrival)
            when=first.end_time+.25;state.update(robot=robot,when=when,arrival=arrival)
            def request(current,time,shared):
                self.assertEqual(current.meters[robot].state,'WAIT')
                self.assertEqual(current.table.get(robot).trajectory.velocity_at(time),0)
                dispatcher.request_claim_preemption(robot,time)
            runner.schedule_action(when,20,request)
        dispatcher.runner.add_after_batch(observe)
        self.assertEqual(dispatcher.run(),'COMPLETED')
        self.assertEqual(dispatcher.cancelled_claims[0],(state['when'],state['robot'],'a'))
        self.assertLess(state['when'],state['arrival'])
        self.assertEqual(initial.flow.records['a'].state,'DEPARTED')

class MultipleStopPreemptionTests(unittest.TestCase):
    def test_failed_first_stop_retries_at_next_safe_stop(self):
        from unittest.mock import patch
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        from gridfleet.initialize import initialize
        from gridfleet.reservations import ReservationConflict
        from gridfleet.scenario import Scenario
        from gridfleet.workload import Outbound
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':7,'cols':9,'cellSizeMeters':1,
            'grid':['IAAAAAAAO','AAASAAAAS','AAXAASAAS','ASAAAAAAS','AAXAAAAAA','AAAASAAAX','CAXXSAAXA'],
            'facilities':[{'id':'in','row':0,'col':0,'type':'INBOUND'},
                          {'id':'out','row':0,'col':8,'type':'OUTBOUND'},
                          {'id':'ch','row':6,'col':0,'type':'CHARGING'}]})
        work=Workload((),(Outbound('a',0,'out'),),('a',))
        initial=initialize(Scenario.create(warehouse,work,ScenarioConfig(robot_count=1,seed=1)))
        dispatcher=FleetInitialConcurrentDispatcher(initial);state={};original=dispatcher.tx.cancel_outbound_claim
        def guarded(cid,robot,at,**kwargs):
            if at==state['stops'][0]:
                state['failed']=True;raise ReservationConflict('injected first stop conflict')
            return original(cid,robot,at,**kwargs)
        def request(world,at,runner):
            robot=next(iter(dispatcher.claims));plan=world.table.get(robot);arrival=dispatcher.claims[robot][1]
            state.update(robot=robot,version=plan.version,arrival=arrival,
                         stops=[s.end_time for s in plan.trajectory.segments if at<s.end_time<arrival])
            self.assertGreaterEqual(len(state['stops']),2);dispatcher.request_claim_preemption(robot,at)
            def inspect(current,when,shared):
                self.assertTrue(state.get('failed'));self.assertEqual(current.table.get(robot).version,state['version'])
                self.assertEqual(current.flow.outbound_claims[robot],'a');state['inspected']=True
            runner.schedule_action(state['stops'][0],2,inspect)
        dispatcher.runner.schedule_action(.1,20,request)
        with patch.object(dispatcher.tx,'cancel_outbound_claim',side_effect=guarded):
            self.assertEqual(dispatcher.run(),'COMPLETED')
        self.assertTrue(state.get('inspected'))
        self.assertEqual(dispatcher.cancelled_claims[0],(state['stops'][1],state['robot'],'a'))
        self.assertLess(dispatcher.cancelled_claims[0][0],state['arrival'])
        self.assertEqual(initial.flow.records['a'].state,'DEPARTED')
