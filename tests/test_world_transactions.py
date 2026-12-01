import unittest
from gridfleet.config import ScenarioConfig
from gridfleet.dstar import for_task
from gridfleet.energy import Battery,EnergyMeter,trajectory_energy
from gridfleet.flow import CargoFlow
from gridfleet.inventory_time import InventoryTimeline,PalletInterval
from gridfleet.motion import Trajectory,build_trajectory
from gridfleet.reservations import ReservationTable
from gridfleet.storage import Stock,validate_temporal
from gridfleet.workload import Outbound,Workload
from gridfleet.world_clock import WorldClock
from gridfleet.world_transactions import WorldTransactions
from test_storage import MAP

class OutboundLiftTransactionTests(unittest.TestCase):
    def prepare(self,energy=500,fail_begin=False):
        conf=ScenarioConfig();stock=(Stock('a',(1,4),0,'out'),)
        flow=CargoFlow(MAP,Workload((),(Outbound('a',0,'out'),),('a',)),stock,validate_temporal(MAP,stock))
        timeline=InventoryTimeline(MAP);timeline.add(PalletInterval('a',(1,4),0))
        table=ReservationTable(3,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        def build(path,start):return build_trajectory(path,cell_size=1,acceleration=.5,deceleration=.5,max_speed=2,start_time=start)
        table.commit('r',build([(1,4)],0))
        move=build([(1,4),(1,5)],2);future=Trajectory(move.segments,move.initial,0)
        meter=EnergyMeter(Battery(500,energy),conf,robot_id='r')
        clock=WorldClock(flow,table,{'r':meter},timeline)
        route=for_task(MAP,(1,5),(1,0),loaded=False,inventory=set(),allowed_facilities=frozenset({'out','charge'})).path()
        charge=build(route,0);charge_wh=trajectory_energy(charge,move_power_w=conf.empty_power,idle_power_w=conf.idle_power)
        tx=WorldTransactions(clock)
        if fail_begin:
            from unittest.mock import patch
            old_plan=table.get('r')
            with patch.object(meter,'transition',side_effect=RuntimeError('injected failure')):
                with self.assertRaises(RuntimeError):
                    tx.begin_outbound_lift('a','r',0,trajectory=future,to_charger_wh=charge_wh,waiting_wh=0,charger_reachable=True)
            self.assertEqual(table.get('r'),old_plan);self.assertEqual(flow.busy_robots,{})
            self.assertIsNone(flow.records['a'].pending_outbound_robot);flow.validate()
            return
        plan=tx.begin_outbound_lift('a','r',0,trajectory=future,to_charger_wh=charge_wh,waiting_wh=0,charger_reachable=True)
        self.assertEqual(flow.inventory,{(1,4):'a'});self.assertEqual(flow.busy_robots,{'r':'a'})
        self.assertEqual(timeline.intervals[0].end,float('inf'));flow.validate()
        with self.assertRaises(ValueError):clock.advance(0,3,minimums={'r':0})
        meter.transition('WAIT',0)
        with self.assertRaises(ValueError):clock.advance(0,1,minimums={'r':0})
        meter.transition('LIFT',0)
        with self.assertRaises(ValueError):
            flow.lift_outbound('a','r',0)
        with self.assertRaises(ValueError):
            tx.complete_outbound_lift('a','r',0,expected_version=plan.version,to_charger_wh=charge_wh,waiting_wh=0,charger_reachable=True)
        clock.advance(0,2,minimums={'r':0})
        return clock,plan,move,charge_wh
    def test_begin_failure_rolls_back_reservation_and_busy_state(self):
        self.prepare(fail_begin=True)
    def test_pickup_atomically_closes_stationary_stock_and_preserves_carrier(self):
        clock,plan,move,charge=self.prepare();tx=WorldTransactions(clock)
        tx.complete_outbound_lift('a','r',2,expected_version=plan.version,to_charger_wh=charge,waiting_wh=0,charger_reachable=True)
        self.assertEqual(clock.flow.inventory,{})
        self.assertEqual(clock.flow.carriers['r'],'a')
        self.assertEqual(clock.inventory.intervals[0].end,2)
        clock.meters['r'].transition('LOADED_MOVE',2)
        clock.advance(2,move.end_time,minimums={'r':25+charge})
        self.assertEqual(clock.flow.records['a'].state,'CARRIED_OUTBOUND')
    def test_unsafe_budget_or_stale_version_keeps_stock(self):
        clock,plan,move,charge=self.prepare();tx=WorldTransactions(clock)
        with self.assertRaises(ValueError):
            tx.complete_outbound_lift('a','r',2,expected_version=plan.version,to_charger_wh=charge,waiting_wh=0,charger_reachable=False)
        self.assertEqual(clock.flow.inventory,{(1,4):'a'});self.assertEqual(clock.inventory.intervals[0].end,float('inf'))
        with self.assertRaises(ValueError):
            tx.complete_outbound_lift('a','r',2,expected_version=plan.version+1,to_charger_wh=charge,waiting_wh=0,charger_reachable=True)
        self.assertEqual(clock.flow.inventory,{(1,4):'a'})

class OutboundTransactionRollbackTests(unittest.TestCase):
    def test_unexpected_commit_error_restores_cargo_and_inventory(self):
        from unittest.mock import patch
        from gridfleet.inventory_time import InventoryTimeline
        clock,plan,move,charge=OutboundLiftTransactionTests().prepare();tx=WorldTransactions(clock)
        original=InventoryTimeline.close_on_pickup;calls=[]
        def fail_second(instance,cargo,at):
            calls.append(1)
            if len(calls)==2:raise RuntimeError('injected failure')
            return original(instance,cargo,at)
        with patch.object(InventoryTimeline,'close_on_pickup',new=fail_second):
            with self.assertRaises(RuntimeError):
                tx.complete_outbound_lift('a','r',2,expected_version=plan.version,to_charger_wh=charge,waiting_wh=0,charger_reachable=True)
        self.assertEqual(clock.flow.inventory,{(1,4):'a'})
        self.assertEqual(clock.flow.carriers,{})
        self.assertEqual(clock.inventory.intervals[0].end,float('inf'))
        clock.flow.validate();clock._check_inventory(2)

class StorageDropTransactionTests(unittest.TestCase):
    def prepare(self):
        from gridfleet.workload import Inbound
        conf=ScenarioConfig()
        work=Workload((Inbound('a',0,'in'),),(Outbound('a',20,'out'),),())
        flow=CargoFlow(MAP,work,(),validate_temporal(MAP,()))
        flow.arrive('a',0);flow.admit('in',0);result=flow.reserve('a',0);flow.lift_inbound('a','r',0)
        table=ReservationTable(3,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        table.commit('r',build_trajectory([result.cell],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2),half_row=.475,half_col=.475)
        timeline=InventoryTimeline(MAP);meter=EnergyMeter(Battery(500,500),conf,robot_id='r')
        return WorldClock(flow,table,{'r':meter},timeline),result.cell
    def test_storage_is_published_only_after_protected_drop(self):
        clock,cell=self.prepare();tx=WorldTransactions(clock)
        plan=tx.begin_storage_drop('a','r',0,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        self.assertEqual(clock.flow.inventory,{})
        with self.assertRaises(ValueError):clock.advance(0,clock.meters['r'].config.drop_time+1,minimums={'r':0})
        with self.assertRaises(ValueError):clock.flow.store('a',0)
        with self.assertRaisesRegex(ValueError,'not eligible'):
            clock.flow.convert_carried_to_crossdock('a',20,trajectory=None,table=None,battery=None,config=None,to_charger_wh=0,waiting_wh=0,charger_reachable=True)
        with self.assertRaises(ValueError):
            tx.complete_storage_drop('a','r',0,expected_version=plan.version,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        end=clock.meters['r'].config.drop_time;clock.advance(0,end,minimums={'r':30})
        tx.complete_storage_drop('a','r',end,expected_version=plan.version,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        self.assertEqual(clock.flow.inventory,{cell:'a'});self.assertEqual(clock.flow.carriers,{})
        self.assertEqual(clock.inventory.intervals[0].start,end);clock._check_inventory(end)
    def test_drop_start_exception_restores_plan_and_pending_state(self):
        from unittest.mock import patch
        clock,cell=self.prepare();tx=WorldTransactions(clock);old=clock.table.get('r')
        with patch.object(clock.meters['r'],'transition',side_effect=RuntimeError('injected failure')):
            with self.assertRaises(RuntimeError):
                tx.begin_storage_drop('a','r',0,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        self.assertEqual(clock.table.get('r'),old);self.assertIsNone(clock.flow.records['a'].pending_drop_until)
        self.assertEqual(clock.flow.carriers,{'r':'a'});clock.flow.validate()
    def test_storage_commit_exception_rolls_back_both_components(self):
        from unittest.mock import patch
        clock,cell=self.prepare();tx=WorldTransactions(clock)
        plan=tx.begin_storage_drop('a','r',0,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        end=clock.meters['r'].config.drop_time;clock.advance(0,end,minimums={'r':30})
        original=InventoryTimeline.add;calls=[]
        def fail_second(instance,item):
            calls.append(1)
            if len(calls)==2:raise RuntimeError('injected failure')
            return original(instance,item)
        with patch.object(InventoryTimeline,'add',new=fail_second):
            with self.assertRaises(RuntimeError):
                tx.complete_storage_drop('a','r',end,expected_version=plan.version,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        self.assertEqual(clock.flow.carriers,{'r':'a'});self.assertEqual(clock.flow.inventory,{})
        self.assertEqual(clock.inventory.intervals,());clock.flow.validate();clock._check_inventory(end)

class OutboundDeliveryTransactionTests(unittest.TestCase):
    def prepare(self):
        clock,plan,move,charge=OutboundLiftTransactionTests().prepare();tx=WorldTransactions(clock)
        tx.complete_outbound_lift('a','r',2,expected_version=plan.version,to_charger_wh=charge,waiting_wh=0,charger_reachable=True)
        clock.meters['r'].transition('LOADED_MOVE',2)
        clock.advance(2,move.end_time,minimums={'r':25+charge})
        clock.meters['r'].transition('IDLE',move.end_time)
        return clock,tx,move.end_time,charge
    def test_real_outbound_pickup_move_drop_and_processing(self):
        clock,tx,at,charge=self.prepare()
        plan=tx.begin_delivery_drop('a','r',at,to_charger_wh=charge,waiting_wh=0,charger_reachable=True)
        self.assertIsNone(clock.flow.outbound_active['out']);self.assertEqual(clock.flow.carriers,{'r':'a'})
        with self.assertRaises(ValueError):clock.flow.deliver('a',at)
        end=at+clock.meters['r'].config.drop_time
        with self.assertRaises(ValueError):clock.advance(at,end+1,minimums={'r':0})
        clock.advance(at,end,minimums={'r':25+charge})
        tx.complete_delivery_drop('a','r',end,expected_version=plan.version,to_charger_wh=charge,waiting_wh=0,charger_reachable=True)
        self.assertEqual(clock.flow.outbound_active['out'],'a');self.assertEqual(clock.flow.carriers,{})
        with self.assertRaises(ValueError):clock.flow.depart('a',end)
        clock.meters['r'].transition('IDLE',end)
        done=end+clock.flow.processing_time;clock.advance(end,done,minimums={'r':25+charge});clock.flow.depart('a',done)
        self.assertEqual(clock.flow.records['a'].state,'DEPARTED');self.assertIsNone(clock.flow.outbound_active['out'])
    def test_failed_begin_restores_port_and_plan(self):
        from unittest.mock import patch
        clock,tx,at,charge=self.prepare();old=clock.table.get('r')
        with patch.object(clock.meters['r'],'transition',side_effect=RuntimeError('injected failure')):
            with self.assertRaises(RuntimeError):
                tx.begin_delivery_drop('a','r',at,to_charger_wh=charge,waiting_wh=0,charger_reachable=True)
        self.assertEqual(clock.table.get('r'),old);self.assertIsNone(clock.flow.records['a'].pending_delivery_until)
        self.assertEqual(clock.flow.carriers,{'r':'a'});clock.flow.validate()

class InboundLiftTransactionTests(unittest.TestCase):
    def test_inbound_lift_move_and_storage_use_real_trajectory(self):
        from gridfleet.workload import Inbound
        conf=ScenarioConfig();work=Workload((Inbound('a',0,'in'),),(Outbound('a',100,'out'),),())
        flow=CargoFlow(MAP,work,(),validate_temporal(MAP,()))
        flow.arrive('a',0);flow.admit('in',0);cell=flow.reserve('a',0).cell
        route=for_task(MAP,(0,0),cell,loaded=True,inventory=set(),allowed_facilities=frozenset({'in'})).path()
        table=ReservationTable(3,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        def build(path,start):return build_trajectory(path,cell_size=1,acceleration=conf.acceleration,deceleration=conf.deceleration,max_speed=conf.max_speed,direction_change_time=conf.direction_change_time,start_time=start)
        table.commit('r',build([(0,0)],0));meter=EnergyMeter(Battery(500,500),conf,robot_id='r')
        clock=WorldClock(flow,table,{'r':meter},InventoryTimeline(MAP));tx=WorldTransactions(clock)
        move=build(route,conf.lift_time);trajectory=Trajectory(move.segments,move.initial,0)
        charge_route=for_task(MAP,cell,(1,0),loaded=False,inventory=set(),allowed_facilities=frozenset({'charge'})).path()
        charge=trajectory_energy(build(charge_route,0),move_power_w=conf.empty_power,idle_power_w=conf.idle_power)
        from unittest.mock import patch
        old_plan=table.get('r')
        with patch.object(meter,'transition',side_effect=RuntimeError('injected failure')):
            with self.assertRaises(RuntimeError):
                tx.begin_inbound_lift('a','r',0,trajectory=trajectory,to_charger_wh=charge,waiting_wh=0,charger_reachable=True)
        self.assertEqual(table.get('r'),old_plan);self.assertEqual(flow.busy_robots,{})
        plan=tx.begin_inbound_lift('a','r',0,trajectory=trajectory,to_charger_wh=charge,waiting_wh=0,charger_reachable=True)
        self.assertEqual(flow.inbound_active['in'],'a');self.assertEqual(flow.busy_robots,{'r':'a'})
        with self.assertRaises(ValueError):flow.lift_inbound('a','r',0)
        with self.assertRaises(ValueError):clock.advance(0,conf.lift_time+1,minimums={'r':0})
        from gridfleet.operation_execution import OperationExecution
        operation=OperationExecution(tx,'a','r',minimums={'r':25+charge},to_charger_wh=charge,waiting_wh=0,charger_reachable=True)
        self.assertEqual(operation.run(),conf.lift_time)
        self.assertIsNone(flow.inbound_active['in']);self.assertEqual(flow.carriers,{'r':'a'})
        from gridfleet.motion_execution import MotionExecution
        meter.transition('IDLE',conf.lift_time)
        execution=MotionExecution(clock,'r',minimums={'r':25+charge});now=execution.run()
        self.assertEqual(execution.engine.status,'COMPLETED')
        drop=tx.begin_storage_drop('a','r',now,to_charger_wh=charge,waiting_wh=0,charger_reachable=True)
        end=OperationExecution(tx,'a','r',minimums={'r':25+charge},to_charger_wh=charge,waiting_wh=0,charger_reachable=True).run()
        self.assertEqual(flow.inventory,{cell:'a'});self.assertEqual(clock.inventory.intervals[0].start,end)
        # Preserve the stored pallet until its actual release, then run its
        # real loaded route, delivery drop and outbound processing.
        meter.transition('WAIT',end);clock.advance(end,100,minimums={'r':25+charge})
        out_route=for_task(MAP,cell,(1,5),loaded=True,inventory=set(),allowed_facilities=frozenset({'out'})).path()
        out_move=build(out_route,100+conf.lift_time);out_future=Trajectory(out_move.segments,out_move.initial,100)
        charge_route=for_task(MAP,(1,5),(1,0),loaded=False,inventory=set(),allowed_facilities=frozenset({'out','charge'})).path()
        out_charge=trajectory_energy(build(charge_route,0),move_power_w=conf.empty_power,idle_power_w=conf.idle_power)
        lift=tx.begin_outbound_lift('a','r',100,trajectory=out_future,to_charger_wh=out_charge,waiting_wh=0,charger_reachable=True)
        lift_end=OperationExecution(tx,'a','r',minimums={'r':25+out_charge},to_charger_wh=out_charge,waiting_wh=0,charger_reachable=True).run()
        meter.transition('IDLE',lift_end)
        execution=MotionExecution(clock,'r',minimums={'r':25+out_charge});now=execution.run()
        self.assertEqual(execution.engine.status,'COMPLETED')
        handoff=tx.begin_delivery_drop('a','r',now,to_charger_wh=out_charge,waiting_wh=0,charger_reachable=True)
        handoff_end=OperationExecution(tx,'a','r',minimums={'r':25+out_charge},to_charger_wh=out_charge,waiting_wh=0,charger_reachable=True).run()
        meter.transition('WAIT',handoff_end);done=handoff_end+flow.processing_time
        clock.advance(handoff_end,done,minimums={'r':25+out_charge});flow.depart('a',done)
        self.assertEqual(flow.records['a'].state,'DEPARTED');self.assertEqual(flow.inventory,{})
        self.assertEqual(clock.inventory.intervals[0].end,lift_end);flow.validate()

class MotionExecutionTests(unittest.TestCase):
    def prepare(self):
        from gridfleet.motion_execution import MotionExecution
        clock,plan,move,charge=OutboundLiftTransactionTests().prepare();tx=WorldTransactions(clock)
        tx.complete_outbound_lift('a','r',2,expected_version=plan.version,to_charger_wh=charge,waiting_wh=0,charger_reachable=True)
        clock.meters['r'].transition('IDLE',2)
        return clock,MotionExecution,charge
    def test_budget_failure_does_not_advance_world_time(self):
        clock,execution_type,charge=self.prepare();execution=execution_type(clock,'r',minimums={'r':500})
        with self.assertRaises(ValueError):execution.run()
        self.assertEqual(clock.flow.time,2);self.assertEqual(clock.table.now,2)
        self.assertEqual(execution.engine.status,'FAILED')
    def test_replaced_plan_is_rejected_before_motion(self):
        clock,execution_type,charge=self.prepare();execution=execution_type(clock,'r',minimums={'r':25+charge})
        stationary=build_trajectory([(1,4)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2,start_time=2)
        clock.table.replace_at_stop('r',stationary,2,half_row=.475,half_col=.475)
        with self.assertRaises(ValueError):execution.run()
        self.assertEqual(clock.flow.time,2);self.assertEqual(execution.engine.status,'FAILED')

class OperationExecutionTests(unittest.TestCase):
    def test_energy_failure_preserves_pending_cargo_and_clock(self):
        from gridfleet.operation_execution import OperationExecution
        clock,cell=StorageDropTransactionTests().prepare();tx=WorldTransactions(clock)
        tx.begin_storage_drop('a','r',0,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        execution=OperationExecution(tx,'a','r',minimums={'r':500},to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        with self.assertRaises(ValueError):execution.run()
        self.assertEqual(clock.flow.time,0);self.assertEqual(clock.flow.carriers,{'r':'a'})
        self.assertEqual(clock.flow.inventory,{});self.assertIsNotNone(clock.flow.records['a'].pending_drop_until)
        self.assertEqual(execution.engine.status,'FAILED')

class EmptyTripTests(unittest.TestCase):
    def prepare(self,with_blocker=False):
        conf=ScenarioConfig();flow=CargoFlow(MAP,Workload((),(),()),(),validate_temporal(MAP,()))
        table=ReservationTable(3,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        stationary=build_trajectory([(1,2)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2)
        table.commit('r',stationary);meter=EnergyMeter(Battery(500,500),conf,robot_id='r')
        meters={'r':meter}
        if with_blocker:
            table.commit('blocker',build_trajectory([(0,1)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2))
            meters['blocker']=EnergyMeter(Battery(500,500),conf,robot_id='blocker')
        return WorldClock(flow,table,meters,InventoryTimeline(MAP))
    def test_real_empty_path_to_inbound_executes_with_events(self):
        from gridfleet.motion_execution import MotionExecution
        clock=self.prepare();tx=WorldTransactions(clock)
        plan=tx.plan_empty_trip('r',(0,0),0,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        self.assertEqual(plan.trajectory.position_at(plan.trajectory.end_time),(0.5,0.5))
        end=MotionExecution(clock,'r',minimums={'r':30}).run()
        self.assertEqual(end,plan.trajectory.end_time);self.assertLess(clock.meters['r'].battery.remaining_wh,500)
    def test_unreachable_charger_keeps_previous_reservation(self):
        clock=self.prepare();old=clock.table.get('r')
        with self.assertRaises(ValueError):
            WorldTransactions(clock).plan_empty_trip('r',(0,0),0,to_charger_wh=5,waiting_wh=0,charger_reachable=False)
        self.assertEqual(clock.table.get('r'),old);self.assertEqual(clock.flow.time,0)
    def test_additional_robot_blocker_is_respected_by_path_search(self):
        clock=self.prepare();old=clock.table.get('r')
        with self.assertRaises(ValueError):
            WorldTransactions(clock).plan_empty_trip('r',(0,0),0,to_charger_wh=5,waiting_wh=0,charger_reachable=True,extra_blocked={(0,1)})
        self.assertEqual(clock.table.get('r'),old)
    def test_traffic_conflict_keeps_previous_reservation(self):
        clock=self.prepare(with_blocker=True);old=clock.table.get('r')
        with self.assertRaises(ValueError):
            WorldTransactions(clock).plan_empty_trip('r',(0,0),0,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        self.assertEqual(clock.table.get('r'),old)

class CrossDockWorldTests(unittest.TestCase):
    def exercise_crossdock(self,reserved):
        from gridfleet.workload import Inbound
        from gridfleet.operation_execution import OperationExecution
        from gridfleet.motion_execution import MotionExecution
        conf=ScenarioConfig();work=Workload((Inbound('a',0,'in'),),(Outbound('a',0,'out'),),())
        flow=CargoFlow(MAP,work,(),validate_temporal(MAP,()));flow.arrive('a',0);flow.admit('in',0)
        cell=flow.reserve('a',0).cell if reserved else None
        table=ReservationTable(3,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        def build(path,start):return build_trajectory(path,cell_size=1,acceleration=conf.acceleration,deceleration=conf.deceleration,max_speed=conf.max_speed,direction_change_time=conf.direction_change_time,start_time=start)
        table.commit('r',build([(0,0)],0));meter=EnergyMeter(Battery(500,500),conf,robot_id='r')
        clock=WorldClock(flow,table,{'r':meter},InventoryTimeline(MAP));tx=WorldTransactions(clock)
        route=for_task(MAP,(0,0),(1,5),loaded=True,inventory=set(),allowed_facilities=frozenset({'in','out'})).path()
        move=build(route,conf.lift_time);trajectory=Trajectory(move.segments,move.initial,0)
        charge_route=for_task(MAP,(1,5),(1,0),loaded=False,inventory=set(),allowed_facilities=frozenset({'out','charge'})).path()
        charge=trajectory_energy(build(charge_route,0),move_power_w=conf.empty_power,idle_power_w=conf.idle_power)
        from unittest.mock import patch
        old=table.get('r')
        with patch.object(meter,'transition',side_effect=RuntimeError('injected failure')):
            with self.assertRaises(RuntimeError):
                tx.begin_crossdock_lift('a','r',0,trajectory=trajectory,to_charger_wh=charge,waiting_wh=0,charger_reachable=True,allow_unreserved=not reserved)
        self.assertEqual(table.get('r'),old)
        if reserved:self.assertEqual(flow.reservations[cell],'a')
        else:self.assertEqual(flow.reservations,{})
        plan=tx.begin_crossdock_lift('a','r',0,trajectory=trajectory,to_charger_wh=charge,waiting_wh=0,charger_reachable=True,allow_unreserved=not reserved)
        self.assertNotIn(cell,flow.reservations);self.assertEqual(flow.busy_robots,{'r':'a'})
        with self.assertRaises(ValueError):clock.advance(0,conf.lift_time+1,minimums={'r':0})
        OperationExecution(tx,'a','r',minimums={'r':25+charge},to_charger_wh=charge,waiting_wh=0,charger_reachable=True).run()
        self.assertEqual(flow.records['a'].state,'CARRIED_OUTBOUND');self.assertEqual(flow.carriers,{'r':'a'})
        end=MotionExecution(clock,'r',minimums={'r':25+charge}).run()
        tx.begin_delivery_drop('a','r',end,to_charger_wh=charge,waiting_wh=0,charger_reachable=True)
        done=OperationExecution(tx,'a','r',minimums={'r':25+charge},to_charger_wh=charge,waiting_wh=0,charger_reachable=True).run()
        clock.advance(done,done+flow.processing_time,minimums={'r':25+charge});flow.depart('a',clock.flow.time)
        self.assertEqual(flow.records['a'].state,'DEPARTED');self.assertEqual(flow.inventory,{})
    def test_reserved_crossdock(self):self.exercise_crossdock(True)
    def test_direct_crossdock(self):self.exercise_crossdock(False)
    def test_direct_crossdock_rejects_before_release(self):
        from gridfleet.workload import Inbound
        conf=ScenarioConfig();work=Workload((Inbound('a',0,'in'),),(Outbound('a',10,'out'),),())
        flow=CargoFlow(MAP,work,(),validate_temporal(MAP,()));flow.arrive('a',0);flow.admit('in',0)
        table=ReservationTable(3,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        def build(path,start):return build_trajectory(path,cell_size=1,acceleration=.5,deceleration=.5,max_speed=2,direction_change_time=1,start_time=start)
        table.commit('r',build([(0,0)],0));clock=WorldClock(flow,table,{'r':EnergyMeter(Battery(500,500),conf,robot_id='r')},InventoryTimeline(MAP))
        route=for_task(MAP,(0,0),(1,5),loaded=True,inventory=set(),allowed_facilities=frozenset({'in','out'})).path()
        move=build(route,2);trajectory=Trajectory(move.segments,move.initial,0);old=table.get('r')
        with self.assertRaises(ValueError):
            WorldTransactions(clock).begin_crossdock_lift('a','r',0,trajectory=trajectory,to_charger_wh=5,waiting_wh=0,charger_reachable=True,allow_unreserved=True)
        self.assertEqual(table.get('r'),old);self.assertEqual(flow.inbound_active['in'],'a');self.assertEqual(flow.busy_robots,{})

class CarriedCrossDockWorldTests(unittest.TestCase):
    def test_stopped_carrier_replaces_route_only_after_release(self):
        from gridfleet.workload import Inbound
        from gridfleet.motion_execution import MotionExecution
        conf=ScenarioConfig();work=Workload((Inbound('a',0,'in'),),(Outbound('a',10,'out'),),())
        flow=CargoFlow(MAP,work,(),validate_temporal(MAP,()));flow.arrive('a',0);flow.admit('in',0)
        cell=flow.reserve('a',0).cell;flow.lift_inbound('a','r',0)
        table=ReservationTable(3,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        def build(path,start):return build_trajectory(path,cell_size=1,acceleration=.5,deceleration=.5,max_speed=2,direction_change_time=1,start_time=start)
        table.commit('r',build([(1,2)],0),half_row=.475,half_col=.475)
        clock=WorldClock(flow,table,{'r':EnergyMeter(Battery(500,500),conf,robot_id='r')},InventoryTimeline(MAP))
        route=for_task(MAP,(1,2),(1,5),loaded=True,inventory=set(),allowed_facilities=frozenset({'out'})).path()
        tx=WorldTransactions(clock);old=table.get('r')
        with self.assertRaises(ValueError):tx.convert_carried_to_crossdock('a','r',0,trajectory=build(route,0),to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        self.assertEqual(table.get('r'),old);self.assertEqual(flow.reservations[cell],'a')
        clock.advance(0,10,minimums={'r':30})
        clock.inventory.add(PalletInterval('future',(1,4),11))
        with self.assertRaises(ValueError):
            tx.convert_carried_to_crossdock('a','r',10,trajectory=build(route,10),to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        self.assertEqual(table.get('r'),old);self.assertEqual(flow.reservations[cell],'a')
        clock.inventory.cancel_future('future')
        plan=tx.convert_carried_to_crossdock('a','r',10,trajectory=build(route,10),to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        self.assertEqual(flow.records['a'].state,'CARRIED_OUTBOUND');self.assertNotIn(cell,flow.reservations)
        self.assertEqual(MotionExecution(clock,'r',minimums={'r':30}).run(),plan.trajectory.end_time)

class DeferredPreemptionTests(unittest.TestCase):
    def test_loaded_robot_stops_at_next_reserved_stop_and_keeps_cargo(self):
        from gridfleet.workload import Inbound
        from gridfleet.motion_execution import MotionExecution
        from gridfleet.operation_execution import OperationExecution
        conf=ScenarioConfig();work=Workload((Inbound('a',0,'in'),),(Outbound('a',100,'out'),),())
        flow=CargoFlow(MAP,work,(),validate_temporal(MAP,()));flow.arrive('a',0);flow.admit('in',0);cell=flow.reserve('a',0).cell
        table=ReservationTable(3,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        def build(path,start=0):return build_trajectory(path,cell_size=1,acceleration=.5,deceleration=.5,max_speed=2,direction_change_time=1,start_time=start)
        table.commit('r',build([(0,0)]));meter=EnergyMeter(Battery(500,500),conf,robot_id='r')
        clock=WorldClock(flow,table,{'r':meter},InventoryTimeline(MAP));tx=WorldTransactions(clock)
        route=for_task(MAP,(0,0),cell,loaded=True,inventory=set(),allowed_facilities=frozenset({'in'})).path()
        move=build(route,conf.lift_time);future=Trajectory(move.segments,move.initial,0)
        plan=tx.begin_inbound_lift('a','r',0,trajectory=future,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        OperationExecution(tx,'a','r',minimums={'r':30},to_charger_wh=5,waiting_wh=0,charger_reachable=True).run()
        stale=MotionExecution(clock,'r',minimums={'r':30});meter.transition('LOADED_MOVE',conf.lift_time)
        now=conf.lift_time+.5;clock.advance(conf.lift_time,now,minimums={'r':30})
        stopped=tx.stop_after_current_segment('r',now,minimums={'r':30})
        self.assertEqual(clock.flow.time,move.segments[0].end_time);self.assertEqual(stopped.version,plan.version+1)
        self.assertEqual(stopped.trajectory.position_at(clock.flow.time),move.segments[0].end)
        self.assertEqual(flow.carriers,{'r':'a'});self.assertEqual(flow.reservations[cell],'a');self.assertEqual(meter.state,'IDLE')
        with self.assertRaises(ValueError):stale.run()

class OutboundTripProposalTests(unittest.TestCase):
    def prepare(self,with_blocker=False):
        conf=ScenarioConfig();stock=(Stock('a',(1,4),0,'out'),)
        flow=CargoFlow(MAP,Workload((),(Outbound('a',0,'out'),),('a',)),stock,validate_temporal(MAP,stock))
        timeline=InventoryTimeline(MAP);timeline.add(PalletInterval('a',(1,4),0))
        table=ReservationTable(3,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        def stop(cell):return build_trajectory([cell],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2)
        table.commit('r',stop((1,1)));meters={'r':EnergyMeter(Battery(500,500),conf,robot_id='r')}
        if with_blocker:
            table.commit('other',stop((1,2)));meters['other']=EnergyMeter(Battery(500,500),conf,robot_id='other')
        return WorldClock(flow,table,meters,timeline)
    def test_full_trip_proposal_does_not_release_or_claim_stock(self):
        clock=self.prepare();old=clock.table.get('r');tx=WorldTransactions(clock)
        proposal,arrive,pickup,bound=tx.propose_outbound_trip('a','r',0,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        self.assertGreater(arrive,0);self.assertEqual(pickup,arrive+clock.meters['r'].config.lift_time)
        self.assertGreater(bound,0);self.assertEqual(proposal.trajectory.position_at(proposal.trajectory.end_time),(1.5,5.5))
        self.assertEqual(clock.flow.inventory,{(1,4):'a'});self.assertEqual(clock.flow.busy_robots,{})
        self.assertEqual(clock.table.get('r'),old);self.assertEqual(clock.inventory.intervals[0].end,float('inf'))
    def test_stationary_robot_and_unreachable_charger_reject_without_changes(self):
        clock=self.prepare(with_blocker=True);old=clock.table.get('r');tx=WorldTransactions(clock)
        with self.assertRaises(ValueError):tx.propose_outbound_trip('a','r',0,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        self.assertEqual(clock.table.get('r'),old);self.assertEqual(clock.flow.inventory,{(1,4):'a'})
        clock=self.prepare();old=clock.table.get('r')
        with self.assertRaises(ValueError):WorldTransactions(clock).propose_outbound_trip('a','r',0,to_charger_wh=5,waiting_wh=0,charger_reachable=False)
        self.assertEqual(clock.table.get('r'),old);self.assertEqual(clock.flow.inventory,{(1,4):'a'})

class OutboundClaimTests(unittest.TestCase):
    def prepare(self):
        from test_fleet_motion import MAP as OPEN_MAP
        conf=ScenarioConfig();stock=(Stock('a',(1,2),0,'out'),)
        flow=CargoFlow(OPEN_MAP,Workload((),(Outbound('a',0,'out'),),('a',)),stock,validate_temporal(OPEN_MAP,stock))
        timeline=InventoryTimeline(OPEN_MAP);timeline.add(PalletInterval('a',(1,2),0))
        table=ReservationTable(4,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=OPEN_MAP)
        def stop(cell):return build_trajectory([cell],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2)
        table.commit('r1',stop((0,1)));table.commit('r2',stop((2,1)))
        meters={r:EnergyMeter(Battery(500,500),conf,robot_id=r) for r in ('r1','r2')}
        return WorldClock(flow,table,meters,timeline)
    def test_competing_claims_are_atomic_and_cancel_preserves_stock(self):
        clock=self.prepare();tx=WorldTransactions(clock)
        p1,arrival,pickup,_=tx.propose_outbound_trip('a','r1',0,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        p2,_,_,_=tx.propose_outbound_trip('a','r2',0,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        old2=clock.table.get('r2');plan=tx.commit_outbound_trip(p1,0)
        self.assertEqual(clock.flow.outbound_claims,{'r1':'a'});self.assertEqual(clock.flow.inventory,{(1,2):'a'})
        with self.assertRaises(ValueError):tx.commit_outbound_trip(p2,0)
        with self.assertRaises(ValueError):clock.flow.lift_outbound('a','r2',0)
        self.assertEqual(clock.table.get('r2'),old2)
        stopped=tx.cancel_outbound_claim('a','r1',0,expected_version=plan.version)
        self.assertEqual(clock.flow.outbound_claims,{});self.assertEqual(clock.flow.inventory,{(1,2):'a'})
        self.assertGreater(stopped.version,plan.version);clock.flow.validate()
    def test_claimed_approach_keeps_stock_until_full_lift(self):
        from gridfleet.motion_execution import MotionExecution
        clock=self.prepare();tx=WorldTransactions(clock)
        proposal,arrival,pickup,_=tx.propose_outbound_trip('a','r1',0,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        full=tx.commit_outbound_trip(proposal,0)
        MotionExecution(clock,'r1',minimums={'r1':30,'r2':30},end_at=arrival).run()
        self.assertEqual(clock.flow.inventory,{(1,2):'a'});self.assertEqual(clock.flow.outbound_claims,{'r1':'a'})
        remaining=tuple(segment for segment in full.trajectory.segments if segment.start_time>=pickup)
        future=Trajectory(remaining,full.trajectory.position_at(arrival),arrival)
        lift=tx.begin_outbound_lift('a','r1',arrival,trajectory=future,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        self.assertEqual(clock.flow.outbound_claims,{});self.assertEqual(clock.flow.inventory,{(1,2):'a'})
        clock.advance(arrival,pickup,minimums={'r1':30,'r2':30})
        tx.complete_outbound_lift('a','r1',pickup,expected_version=lift.version,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        self.assertEqual(clock.flow.inventory,{});self.assertEqual(clock.flow.carriers,{'r1':'a'})
    def test_unexpected_commit_error_restores_plan_and_claim(self):
        from unittest.mock import patch
        clock=self.prepare();tx=WorldTransactions(clock)
        proposal,_,_,_=tx.propose_outbound_trip('a','r1',0,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        old=clock.table.get('r1');original=CargoFlow.validate;calls=[]
        def fail_second(instance):
            calls.append(1)
            if len(calls)==2:raise RuntimeError('injected failure')
            return original(instance)
        with patch.object(CargoFlow,'validate',new=fail_second):
            with self.assertRaises(RuntimeError):tx.commit_outbound_trip(proposal,0)
        self.assertEqual(clock.table.get('r1'),old);self.assertEqual(clock.flow.outbound_claims,{})
        self.assertIsNone(clock.flow.records['a'].claimed_outbound_robot);clock.flow.validate()
    def test_claim_blocks_stale_reservation_and_arbitrary_reassignment(self):
        clock=self.prepare();tx=WorldTransactions(clock)
        proposal,_,_,_=tx.propose_outbound_trip('a','r1',0,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        plan=tx.commit_outbound_trip(proposal,0)
        with self.assertRaises(ValueError):
            tx.plan_empty_trip('r1',(0,2),0,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        stationary=build_trajectory([(0,1)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2)
        clock.table.replace_at_stop('r1',stationary,0,half_row=.475,half_col=.475)
        with self.assertRaisesRegex(ValueError,'claim reservation version'):
            clock.advance(0,1,minimums={'r1':30,'r2':30})
        self.assertEqual(clock.flow.time,0);self.assertEqual(clock.flow.inventory,{(1,2):'a'})
    def test_moving_claim_preempts_only_at_stop_then_cancels(self):
        clock=self.prepare();tx=WorldTransactions(clock)
        proposal,arrival,_,_=tx.propose_outbound_trip('a','r1',0,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        plan=tx.commit_outbound_trip(proposal,0);clock.meters['r1'].transition('EMPTY_MOVE',0)
        clock.advance(0,.5,minimums={'r1':30,'r2':30})
        with self.assertRaises(ValueError):tx.cancel_outbound_claim('a','r1',.5,expected_version=plan.version)
        stopped=tx.stop_after_current_segment('r1',.5,minimums={'r1':30,'r2':30})
        self.assertEqual(clock.flow.records['a'].claimed_outbound_version,stopped.version)
        tx.cancel_outbound_claim('a','r1',clock.flow.time,expected_version=stopped.version)
        self.assertEqual(clock.flow.outbound_claims,{});self.assertEqual(clock.flow.inventory,{(1,2):'a'})

class InboundRetargetTests(unittest.TestCase):
    def prepare(self):
        clock,old_cell=StorageDropTransactionTests().prepare();tx=WorldTransactions(clock);c=clock.meters['r'].config
        target=next((1,col) for col in (2,3,4) if (1,col)!=old_cell)
        route=for_task(MAP,old_cell,target,loaded=True,inventory=set()).path()
        self.assertIsNotNone(route)
        def build(path,start=0):return build_trajectory(path,cell_size=1,acceleration=c.acceleration,deceleration=c.deceleration,max_speed=c.max_speed,direction_change_time=c.direction_change_time,start_time=start)
        trajectory=build(route)
        charge_route=for_task(MAP,target,(1,0),loaded=False,inventory=set(),allowed_facilities=frozenset({'charge'})).path()
        self.assertIsNotNone(charge_route)
        charge=trajectory_energy(build(charge_route),move_power_w=c.empty_power,idle_power_w=c.idle_power)
        return clock,tx,old_cell,target,trajectory,charge
    def test_retarget_commits_route_and_slot_then_stores_once(self):
        from gridfleet.motion_execution import MotionExecution
        from gridfleet.operation_execution import OperationExecution
        clock,tx,old,target,trajectory,charge=self.prepare();previous=clock.table.get('r')
        plan=tx.retarget_carried_inbound('a','r',0,cell=target,trajectory=trajectory,to_charger_wh=charge,waiting_wh=0,charger_reachable=True)
        self.assertGreater(plan.version,previous.version);self.assertEqual(clock.flow.reservations,{target:'a'})
        self.assertEqual(clock.flow.carriers,{'r':'a'});self.assertEqual(clock.flow.inventory,{})
        self.assertEqual(clock.inventory.intervals,())
        minimums={'r':25+charge};now=MotionExecution(clock,'r',minimums=minimums).run()
        tx.begin_storage_drop('a','r',now,to_charger_wh=charge,waiting_wh=0,charger_reachable=True)
        OperationExecution(tx,'a','r',minimums=minimums,to_charger_wh=charge,waiting_wh=0,charger_reachable=True).run()
        self.assertEqual(clock.flow.inventory,{target:'a'});self.assertNotIn(old,clock.flow.inventory)
        self.assertEqual([(x.cargo_id,x.cell) for x in clock.inventory.intervals],[('a',target)])
        clock.flow.validate()
    def test_failed_retarget_keeps_original_reservation_route_and_cargo(self):
        clock,tx,old,target,trajectory,charge=self.prepare();previous=clock.table.get('r')
        with self.assertRaises(ValueError):
            tx.retarget_carried_inbound('a','r',0,cell=target,trajectory=trajectory,to_charger_wh=charge,waiting_wh=0,charger_reachable=False)
        self.assertEqual(clock.table.get('r'),previous);self.assertEqual(clock.flow.reservations,{old:'a'})
        self.assertEqual(clock.flow.carriers,{'r':'a'});self.assertEqual(clock.inventory.intervals,())
        clock.flow.validate()
    def test_unexpected_commit_failure_restores_both_route_and_slot(self):
        from unittest.mock import patch
        clock,tx,old,target,trajectory,charge=self.prepare();previous=clock.table.get('r')
        original=clock._check_inventory;calls=[]
        def fail_after_commit(at):
            calls.append(at)
            if len(calls)==2:raise RuntimeError('injected commit failure')
            return original(at)
        with patch.object(clock,'_check_inventory',side_effect=fail_after_commit):
            with self.assertRaises(RuntimeError):
                tx.retarget_carried_inbound('a','r',0,cell=target,trajectory=trajectory,to_charger_wh=charge,waiting_wh=0,charger_reachable=True)
        self.assertEqual(clock.table.get('r'),previous);self.assertEqual(clock.flow.reservations,{old:'a'})
        self.assertEqual(clock.flow.carriers,{'r':'a'});self.assertEqual(clock.inventory.intervals,())
        clock.flow.validate();clock._check_inventory(0)
    def test_invalid_target_preserves_carrying_and_original_plan(self):
        clock,tx,old,target,trajectory,charge=self.prepare();previous=clock.table.get('r')
        for bad in (old,(1,99),(0,0)):
            with self.assertRaises(ValueError):
                tx.retarget_carried_inbound('a','r',0,cell=bad,trajectory=trajectory,to_charger_wh=charge,waiting_wh=0,charger_reachable=True)
            self.assertEqual(clock.table.get('r'),previous);self.assertEqual(clock.flow.reservations,{old:'a'})
            self.assertEqual(clock.flow.carriers,{'r':'a'})
    def test_other_parked_vehicle_blocks_retarget_without_state_change(self):
        clock,tx,old,target,trajectory,charge=self.prepare();previous=clock.table.get('r')
        c=clock.meters['r'].config
        stop=build_trajectory([target],cell_size=1,acceleration=c.acceleration,deceleration=c.deceleration,max_speed=c.max_speed)
        clock.table.commit('r2',stop,half_row=.475,half_col=.475)
        clock.meters['r2']=EnergyMeter(Battery(500,500),c,robot_id='r2')
        with self.assertRaises(ValueError):
            tx.retarget_carried_inbound('a','r',0,cell=target,trajectory=trajectory,to_charger_wh=charge,waiting_wh=0,charger_reachable=True)
        self.assertEqual(clock.table.get('r'),previous);self.assertEqual(clock.flow.reservations,{old:'a'})
        self.assertEqual(clock.flow.carriers,{'r':'a'});clock.flow.validate()
    def test_ranked_search_retargets_from_actual_carrier_position(self):
        from gridfleet.motion_execution import MotionExecution
        from gridfleet.operation_execution import OperationExecution
        clock,tx,old,_,_,_=self.prepare()
        result,plan,station,charge=tx.search_and_retarget_inbound('a','r',0,waiting_wh=0)
        self.assertNotEqual(result.cell,old);self.assertEqual(result.inbound_path[0],old)
        self.assertEqual(station,'charge');self.assertGreater(charge,0)
        self.assertEqual(clock.flow.reservations,{result.cell:'a'});self.assertEqual(clock.flow.carriers,{'r':'a'})
        minimums={'r':25+charge};now=MotionExecution(clock,'r',minimums=minimums).run()
        tx.begin_storage_drop('a','r',now,to_charger_wh=charge,waiting_wh=0,charger_reachable=True)
        OperationExecution(tx,'a','r',minimums=minimums,to_charger_wh=charge,waiting_wh=0,charger_reachable=True).run()
        self.assertEqual(clock.flow.inventory,{result.cell:'a'});clock.flow.validate()
    def test_ranked_search_exhaustion_retains_cargo_and_original_plan(self):
        clock,tx,old,_,_,_=self.prepare();previous=clock.table.get('r')
        with self.assertRaisesRegex(ValueError,'no safe candidate'):
            tx.search_and_retarget_inbound('a','r',0,waiting_wh=1000)
        self.assertEqual(clock.table.get('r'),previous);self.assertEqual(clock.flow.reservations,{old:'a'})
        self.assertEqual(clock.flow.carriers,{'r':'a'});self.assertEqual(clock.flow.inventory,{})

class LoadedWaitTransactionTests(unittest.TestCase):
    def prepare(self):
        from gridfleet.operation_execution import OperationExecution
        clock,plan,move,charge=OutboundLiftTransactionTests().prepare();tx=WorldTransactions(clock)
        tx.complete_outbound_lift('a','r',2,expected_version=plan.version,to_charger_wh=charge,waiting_wh=0,charger_reachable=True)
        clock.meters['r'].transition('IDLE',2)
        return clock,tx,plan,move,charge
    def test_wait_and_resume_preserves_carrier_and_completes_real_delivery(self):
        from gridfleet.motion_execution import MotionExecution
        from gridfleet.operation_execution import OperationExecution
        clock,tx,old,move,charge=self.prepare();meter=clock.meters['r'];before=meter.battery.remaining_wh
        delayed=tx.delay_carried_route_at_stop('r',2,5,to_charger_wh=charge,waiting_wh=0,charger_reachable=True)
        self.assertEqual(delayed.version,old.version+1);self.assertEqual(clock.flow.carriers,{'r':'a'})
        self.assertEqual(delayed.trajectory.position_at(7),old.trajectory.position_at(2))
        self.assertAlmostEqual(delayed.trajectory.end_time,old.trajectory.end_time+5)
        MotionExecution(clock,'r',minimums={'r':25+charge}).run()
        self.assertEqual(clock.flow.records['a'].state,'CARRIED_OUTBOUND')
        self.assertLess(meter.battery.remaining_wh,before)
        tx.begin_delivery_drop('a','r',clock.flow.time,to_charger_wh=charge,waiting_wh=0,charger_reachable=True)
        OperationExecution(tx,'a','r',minimums={'r':25+charge},to_charger_wh=charge,waiting_wh=0,charger_reachable=True).run()
        self.assertEqual(clock.flow.records['a'].state,'AT_OUTBOUND');self.assertEqual(clock.flow.carriers,{})
    def test_unsafe_wait_keeps_original_reservation_and_carrier(self):
        clock,tx,old,move,charge=self.prepare()
        with self.assertRaisesRegex(ValueError,'energy budget'):
            tx.delay_carried_route_at_stop('r',2,10,to_charger_wh=charge,waiting_wh=0,charger_reachable=False)
        self.assertIs(clock.table.get('r'),old);self.assertEqual(clock.flow.carriers,{'r':'a'})
    def test_shared_clock_executes_delayed_route_and_invalidates_old_events(self):
        from gridfleet.motion_execution import MotionExecution
        from gridfleet.shared_execution import SharedExecution
        clock,tx,old,move,charge=self.prepare()
        shared=SharedExecution(clock,[MotionExecution(clock,'r',minimums={'r':25+charge})],minimums={'r':25+charge})
        updated=[]
        def delay(world,at,runner):
            updated.append(runner.delay_loaded_at_stop(tx,'r',at,5,to_charger_wh=charge,waiting_wh=0,charger_reachable=True))
            self.assertEqual(world.flow.carriers,{'r':'a'})
        shared.schedule_action(2,-1,delay);shared.run()
        self.assertEqual(len(updated),1);self.assertAlmostEqual(clock.flow.time,old.trajectory.end_time+5)
        self.assertFalse(any(event.entity=='r' and event.version==old.version for event in shared.engine.processed))
        self.assertEqual(clock.flow.records['a'].state,'CARRIED_OUTBOUND')
        self.assertEqual(clock.table.get('r').trajectory.position_at(clock.flow.time),move.position_at(move.end_time))
    def test_loaded_wait_conflicting_with_another_real_reservation_is_rejected(self):
        from gridfleet.reservations import ReservationConflict
        conf=ScenarioConfig();stock=(Stock('a',(1,4),0,'out'),)
        flow=CargoFlow(MAP,Workload((),(Outbound('a',0,'out'),),('a',)),stock,validate_temporal(MAP,stock))
        timeline=InventoryTimeline(MAP);timeline.add(PalletInterval('a',(1,4),0))
        table=ReservationTable(3,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        def build(path,start):return build_trajectory(path,cell_size=1,acceleration=.5,deceleration=.5,max_speed=2,start_time=start)
        table.commit('r',build([(1,4)],0));table.commit('other',build([(0,4)],0))
        clock=WorldClock(flow,table,{r:EnergyMeter(Battery(500,500),conf,robot_id=r) for r in ('r','other')},timeline)
        tx=WorldTransactions(clock);move=build([(1,4),(1,5)],2)
        plan=tx.begin_outbound_lift('a','r',0,trajectory=Trajectory(move.segments,move.initial,0),to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        other=build([(0,4),(1,4)],6)
        table.replace_at_stop('other',Trajectory(other.segments,other.initial,0),0)
        clock.advance(0,2,minimums={'r':30,'other':30})
        tx.complete_outbound_lift('a','r',2,expected_version=plan.version,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        clock.meters['r'].transition('IDLE',2)
        with self.assertRaises(ReservationConflict):
            tx.delay_carried_route_at_stop('r',2,10,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        self.assertIs(table.get('r'),plan);self.assertEqual(flow.carriers,{'r':'a'})

class InboundTripProposalTests(unittest.TestCase):
    def prepare(self,release=100):
        from gridfleet.workload import Inbound
        conf=ScenarioConfig();work=Workload((Inbound('a',0,'in'),),(Outbound('a',release,'out'),),())
        flow=CargoFlow(MAP,work,(),validate_temporal(MAP,()));flow.arrive('a',0);flow.admit('in',0)
        table=ReservationTable(3,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        table.commit('r',build_trajectory([(0,0)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2))
        clock=WorldClock(flow,table,{'r':EnergyMeter(Battery(500,500),conf,robot_id='r')},InventoryTimeline(MAP))
        return clock,WorldTransactions(clock)
    def test_proposal_uses_optimizer_and_does_not_claim_or_reserve(self):
        clock,tx=self.prepare();old=clock.table.get('r');expected=clock.flow._allocation(clock.flow.records['a'])
        proposal,allocation,target,arrival,pickup,bound=tx.propose_inbound_trip('a','r',0,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        self.assertEqual(target,expected.cell);self.assertEqual(allocation,expected)
        self.assertEqual(proposal.trajectory.position_at(proposal.trajectory.end_time),((target[0]+.5),(target[1]+.5)))
        self.assertGreaterEqual(pickup,arrival+clock.meters['r'].config.lift_time);self.assertGreater(bound,0)
        self.assertIs(clock.table.get('r'),old);self.assertEqual(clock.flow.reservations,{})
        self.assertEqual(clock.flow.records['a'].state,'AT_INBOUND');self.assertEqual(clock.flow.carriers,{})
    def test_unreachable_charger_or_blocked_route_cannot_create_claim(self):
        clock,tx=self.prepare();old=clock.table.get('r');cell=clock.flow._allocation(clock.flow.records['a']).cell
        with self.assertRaisesRegex(ValueError,'energy budget'):
            tx.propose_inbound_trip('a','r',0,to_charger_wh=5,waiting_wh=0,charger_reachable=False)
        with self.assertRaises(ValueError):
            tx.propose_inbound_trip('a','r',0,to_charger_wh=5,waiting_wh=0,charger_reachable=True,extra_blocked={cell})
        self.assertIs(clock.table.get('r'),old);self.assertEqual(clock.flow.reservations,{})
    def test_released_cargo_requires_crossdock_consideration(self):
        clock,tx=self.prepare(release=0)
        with self.assertRaisesRegex(ValueError,'cross-dock'):
            tx.propose_inbound_trip('a','r',0,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        self.assertEqual(clock.flow.records['a'].state,'AT_INBOUND')
    def test_other_vehicle_blocks_real_continuous_route_without_claim(self):
        from gridfleet.reservations import ReservationConflict
        clock,tx=self.prepare();old=clock.table.get('r')
        clock.table.commit('other',build_trajectory([(1,1)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2))
        clock.meters['other']=EnergyMeter(Battery(500,500),ScenarioConfig(),robot_id='other')
        with self.assertRaises(ReservationConflict):
            tx.propose_inbound_trip('a','r',0,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        self.assertIs(clock.table.get('r'),old);self.assertEqual(clock.flow.reservations,{})
        self.assertEqual(clock.flow.records['a'].state,'AT_INBOUND')

class InboundClaimTransactionTests(unittest.TestCase):
    def prepare(self,release=100):return InboundTripProposalTests().prepare(release)
    def offer(self,tx):
        return tx.propose_inbound_trip('a','r',0,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
    def test_claim_executes_real_lift_motion_and_storage(self):
        from gridfleet.motion_execution import MotionExecution
        from gridfleet.operation_execution import OperationExecution
        clock,tx=self.prepare();proposal,allocation,target,arrival,pickup,bound=self.offer(tx)
        self.assertEqual(arrival,0);plan=tx.commit_inbound_trip(proposal,0)
        cargo=clock.flow.records['a'];self.assertEqual(clock.flow.inbound_claims,{'r':'a'})
        self.assertEqual(clock.flow.reservations,{target:'a'});self.assertEqual(cargo.claimed_inbound_version,plan.version)
        old_motion=Trajectory(plan.trajectory.segments,plan.trajectory.initial,0)
        lift=tx.begin_inbound_lift('a','r',0,trajectory=old_motion,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        self.assertEqual(clock.flow.inbound_claims,{});self.assertEqual(cargo.pending_inbound_version,lift.version)
        operation=OperationExecution(tx,'a','r',minimums={'r':30},to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        operation.run();self.assertEqual(clock.flow.carriers,{'r':'a'})
        MotionExecution(clock,'r',minimums={'r':30}).run()
        tx.begin_storage_drop('a','r',clock.flow.time,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        OperationExecution(tx,'a','r',minimums={'r':30},to_charger_wh=5,waiting_wh=0,charger_reachable=True).run()
        self.assertEqual(clock.flow.inventory,{target:'a'});self.assertEqual(cargo.state,'STORED')
    def test_competing_offer_and_cancellation_preserve_cargo(self):
        clock,tx=self.prepare();first=self.offer(tx)[0];second=self.offer(tx)[0]
        plan=tx.commit_inbound_trip(first,0)
        with self.assertRaises(ValueError):tx.commit_inbound_trip(second,0)
        self.assertEqual(clock.flow.inbound_claims,{'r':'a'})
        stopped=tx.cancel_inbound_claim('a','r',0,expected_version=plan.version)
        self.assertGreater(stopped.version,plan.version);self.assertEqual(clock.flow.inbound_claims,{})
        self.assertEqual(clock.flow.reservations,{});self.assertEqual(clock.flow.records['a'].state,'AT_INBOUND')
    def test_commit_exception_rolls_back_both_route_and_cargo(self):
        from unittest.mock import patch
        clock,tx=self.prepare();proposal=self.offer(tx)[0];old=clock.table.get('r');commit=clock.table.commit_proposal
        def fail_after_commit(*args,**kwargs):
            commit(*args,**kwargs);raise RuntimeError('injected commit failure')
        with patch.object(clock.table,'commit_proposal',side_effect=fail_after_commit):
            with self.assertRaisesRegex(RuntimeError,'injected'):tx.commit_inbound_trip(proposal,0)
        self.assertIs(clock.table.get('r'),old);self.assertEqual(clock.flow.inbound_claims,{})
        self.assertEqual(clock.flow.reservations,{});self.assertIsNone(clock.flow.records['a'].claimed_inbound_robot)
    def test_claim_blocks_other_carrier_and_charging_and_is_reported(self):
        from gridfleet.charging import ChargingCoordinator
        from gridfleet.energy import ChargingStation
        from gridfleet.metrics import run_status_report
        from gridfleet.shared_execution import SharedExecution
        clock,tx=self.prepare();proposal=self.offer(tx)[0];tx.commit_inbound_trip(proposal,0)
        with self.assertRaises(ValueError):clock.flow.lift_inbound('a','other',0)
        stations={'charge':ChargingStation('charge',clock.meters['r'].config.charging_power,warehouse_map=MAP)}
        coordinator=ChargingCoordinator(clock.flow,clock.table,clock.meters,stations)
        with self.assertRaisesRegex(ValueError,'non-operating'):coordinator.enter('r','charge',0)
        report=run_status_report(SharedExecution(clock,[],minimums={'r':30}))
        self.assertEqual(report.unfinished[0].claimed_inbound_robot,'r')
        self.assertEqual(clock.flow.inbound_claims,{'r':'a'})
    def test_claim_cannot_advance_with_stale_reservation_version(self):
        clock,tx=self.prepare();proposal=self.offer(tx)[0];plan=tx.commit_inbound_trip(proposal,0)
        point=plan.trajectory.position_at(0)
        clock.table.replace_at_stop('r',Trajectory((),point,0),0)
        with self.assertRaisesRegex(ValueError,'inbound claim reservation version is stale'):
            clock.advance(0,1,minimums={'r':30})
        self.assertEqual(clock.flow.time,0);self.assertEqual(clock.flow.inbound_claims,{'r':'a'})
    def test_release_after_claim_requires_reconsideration_before_lift(self):
        clock,tx=self.prepare(release=.5);proposal=self.offer(tx)[0];plan=tx.commit_inbound_trip(proposal,0)
        clock.advance(0,1,minimums={'r':30})
        with self.assertRaisesRegex(ValueError,'cross-dock reconsideration'):
            tx.begin_inbound_lift('a','r',1,trajectory=plan.trajectory,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        self.assertEqual(clock.flow.inbound_claims,{'r':'a'})
        tx.cancel_inbound_claim('a','r',1,expected_version=plan.version)
        self.assertEqual(clock.flow.records['a'].state,'AT_INBOUND');self.assertEqual(clock.flow.reservations,{})

class MultiInboundClaimTests(unittest.TestCase):
    def prepare(self,seed=2,two_cargo=True):
        from gridfleet.initialize import initialize
        from gridfleet.map import WarehouseMap
        from gridfleet.scenario import Scenario
        from gridfleet.workload import Inbound
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,
            'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','IAACAAO'],
            'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},
                          {'id':'in2','row':4,'col':0,'type':'INBOUND'},
                          {'id':'out1','row':0,'col':6,'type':'OUTBOUND'},
                          {'id':'out2','row':4,'col':6,'type':'OUTBOUND'},
                          {'id':'ch','row':4,'col':3,'type':'CHARGING'}]})
        ins=(Inbound('a',0,'in1'),Inbound('b',0,'in2')) if two_cargo else (Inbound('a',0,'in1'),)
        outs=(Outbound('a',100,'out1'),Outbound('b',101,'out2')) if two_cargo else (Outbound('a',100,'out1'),)
        initial=initialize(Scenario.create(warehouse,Workload(ins,outs,()),ScenarioConfig(robot_count=2,seed=seed)))
        for item in ins:initial.flow.arrive(item.cargo_id,0);initial.flow.admit(item.inbound_port,0)
        return initial,WorldTransactions(initial.clock)
    def test_two_vehicles_cannot_claim_same_inbound_head(self):
        initial,tx=self.prepare(seed=1,two_cargo=False);robots=sorted(initial.clock.meters)
        offers=[tx.propose_inbound_trip('a',r,0,to_charger_wh=5,waiting_wh=0,charger_reachable=True) for r in robots]
        other_plan=initial.clock.table.get(robots[1]);tx.commit_inbound_trip(offers[0][0],0)
        with self.assertRaises(ValueError):tx.commit_inbound_trip(offers[1][0],0)
        self.assertEqual(initial.flow.inbound_claims,{robots[0]:'a'});self.assertIs(initial.clock.table.get(robots[1]),other_plan)
    def test_conflicting_second_route_is_not_committed(self):
        initial,tx=self.prepare(seed=1);r1,r2=sorted(initial.clock.meters)
        a=tx.propose_inbound_trip('a',r1,0,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        b=tx.propose_inbound_trip('b',r2,0,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        other_plan=initial.clock.table.get(r2);tx.commit_inbound_trip(a[0],0)
        with self.assertRaises(ValueError):tx.commit_inbound_trip(b[0],0)
        self.assertEqual(initial.flow.inbound_claims,{r1:'a'});self.assertIs(initial.clock.table.get(r2),other_plan)
        self.assertIsNone(initial.flow.records['b'].reserved_cell)
    def test_two_real_inbound_tasks_execute_concurrently_and_store_distinct_cargo(self):
        from gridfleet.motion_execution import MotionExecution
        from gridfleet.operation_execution import OperationExecution
        from gridfleet.shared_execution import SharedExecution
        from test_continuous_oracle import analytic_collision
        initial,tx=self.prepare(seed=2);clock=initial.clock;r1,r2=sorted(clock.meters)
        offers={r1:tx.propose_inbound_trip('a',r1,0,to_charger_wh=5,waiting_wh=0,charger_reachable=True),
                r2:tx.propose_inbound_trip('b',r2,0,to_charger_wh=5,waiting_wh=0,charger_reachable=True)}
        plans={robot:tx.commit_inbound_trip(item[0],0) for robot,item in offers.items()}
        self.assertNotEqual(offers[r1][2],offers[r2][2]);self.assertFalse(analytic_collision(plans[r1].trajectory,plans[r2].trajectory,.475,.475))
        for robot,other in ((r1,r2),(r2,r1)):
            target=offers[robot][2];planner=for_task(clock.flow.map,target,(4,3),loaded=False,inventory=set(),allowed_facilities=frozenset({'ch'}))
            planner.update_blocked(add={offers[other][2]});path=planner.path();self.assertIsNotNone(path)
            c=clock.meters[robot].config
            charge=build_trajectory(path,cell_size=1,acceleration=c.acceleration,deceleration=c.deceleration,max_speed=c.max_speed,direction_change_time=c.direction_change_time)
            self.assertLess(trajectory_energy(charge,move_power_w=c.empty_power,idle_power_w=c.idle_power),5)
        floors={r:30 for r in (r1,r2)}
        runner=SharedExecution(clock,[MotionExecution(clock,r,minimums=floors,end_at=offers[r][3]) for r in (r1,r2)],minimums=floors,continue_after_lift=True)
        def dispatch(world,at,shared):
            for robot in (r1,r2):
                if robot in shared.members:continue
                if robot in world.flow.inbound_claims:
                    cid=world.flow.inbound_claims[robot];plan=world.table.get(robot);pickup=offers[robot][4]
                    remaining=tuple(s for s in plan.trajectory.segments if s.start_time>=pickup)
                    route=Trajectory(remaining,plan.trajectory.position_at(at),at)
                    tx.begin_inbound_lift(cid,robot,at,trajectory=route,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
                    shared.add(OperationExecution(tx,cid,robot,minimums=floors,to_charger_wh=5,waiting_wh=0,charger_reachable=True))
                elif robot in world.flow.carriers:
                    cid=world.flow.carriers[robot]
                    tx.begin_storage_drop(cid,robot,at,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
                    shared.add(OperationExecution(tx,cid,robot,minimums=floors,to_charger_wh=5,waiting_wh=0,charger_reachable=True))
        runner.add_after_batch(dispatch);runner.run()
        self.assertEqual({c.state for c in clock.flow.records.values()},{'STORED'})
        self.assertEqual(set(clock.flow.inventory.values()),{'a','b'});self.assertEqual(clock.flow.inbound_claims,{})
        self.assertEqual(len(clock.flow.inventory),2);self.assertTrue(all(m.battery.remaining_wh>=30 for m in clock.meters.values()))

class CrossDockClaimTests(unittest.TestCase):
    def test_released_head_crossdocks_with_full_storage_and_no_slot_claim(self):
        from gridfleet.initialize import initialize
        from gridfleet.map import WarehouseMap
        from gridfleet.motion_execution import MotionExecution
        from gridfleet.operation_execution import OperationExecution
        from gridfleet.scenario import Scenario
        from gridfleet.workload import Inbound
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':2,'cols':4,'cellSizeMeters':1,
            'grid':['IAAO','CSXX'],
            'facilities':[{'id':'in','row':0,'col':0,'type':'INBOUND'},
                          {'id':'out','row':0,'col':3,'type':'OUTBOUND'},
                          {'id':'charge','row':1,'col':0,'type':'CHARGING'}]})
        work=Workload((Inbound('a',0,'in'),),(Outbound('i',100,'out'),Outbound('a',0,'out')),('i',))
        initial=initialize(Scenario.create(warehouse,work,ScenarioConfig(robot_count=1,seed=1)))
        clock=initial.clock;flow=clock.flow;flow.arrive('a',0);flow.admit('in',0);robot=next(iter(clock.meters));tx=WorldTransactions(clock)
        proposal,allocation,target,arrival,pickup,bound=tx.propose_inbound_trip('a',robot,0,to_charger_wh=5,waiting_wh=0,charger_reachable=True,crossdock=True)
        self.assertIsNone(allocation);self.assertEqual(target,(0,3));self.assertEqual(len(flow.inventory),1)
        plan=tx.commit_inbound_trip(proposal,0);self.assertTrue(flow.records['a'].claimed_inbound_direct)
        self.assertEqual(flow.reservations,{})
        MotionExecution(clock,robot,minimums={robot:30},end_at=arrival).run()
        rest=tuple(segment for segment in plan.trajectory.segments if segment.start_time>=pickup)
        future=Trajectory(rest,plan.trajectory.position_at(arrival),arrival)
        tx.begin_crossdock_lift('a',robot,arrival,trajectory=future,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        self.assertEqual(flow.inbound_claims,{});self.assertFalse(flow.records['a'].claimed_inbound_direct)
        OperationExecution(tx,'a',robot,minimums={robot:30},to_charger_wh=5,waiting_wh=0,charger_reachable=True).run()
        self.assertEqual(flow.carriers,{robot:'a'})
        MotionExecution(clock,robot,minimums={robot:30}).run()
        tx.begin_delivery_drop('a',robot,clock.flow.time,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        OperationExecution(tx,'a',robot,minimums={robot:30},to_charger_wh=5,waiting_wh=0,charger_reachable=True).run()
        cargo=flow.records['a'];self.assertEqual(cargo.state,'AT_OUTBOUND');self.assertIsNone(cargo.stored_at)
        self.assertEqual(set(flow.inventory.values()),{'i'});self.assertGreaterEqual(cargo.outbound_started,cargo.release_time)
    def test_crossdock_offer_refuses_early_release_and_unsafe_energy(self):
        clock,tx=InboundTripProposalTests().prepare(release=5)
        with self.assertRaisesRegex(ValueError,'released'):
            tx.propose_inbound_trip('a','r',0,to_charger_wh=5,waiting_wh=0,charger_reachable=True,crossdock=True)
        clock,tx=InboundTripProposalTests().prepare(release=0)
        with self.assertRaisesRegex(ValueError,'energy budget'):
            tx.propose_inbound_trip('a','r',0,to_charger_wh=5,waiting_wh=0,charger_reachable=False,crossdock=True)
        self.assertEqual(clock.flow.inbound_claims,{});self.assertEqual(clock.flow.reservations,{})
    def test_reserved_head_retains_slot_until_safe_crossdock_lift(self):
        clock,tx=InboundTripProposalTests().prepare(release=5);flow=clock.flow
        slot=flow.reserve('a',0).cell;clock.advance(0,5,minimums={'r':30})
        offer=tx.propose_inbound_trip('a','r',5,to_charger_wh=5,waiting_wh=0,charger_reachable=True,crossdock=True)
        plan=tx.commit_inbound_trip(offer[0],5)
        self.assertEqual(flow.reservations,{slot:'a'});self.assertEqual(flow.records['a'].claimed_inbound_robot,'r')
        route=Trajectory(tuple(s for s in plan.trajectory.segments if s.start_time>=offer[4]),plan.trajectory.position_at(offer[3]),offer[3])
        with self.assertRaises(ValueError):
            tx.begin_crossdock_lift('a','r',5,trajectory=route,to_charger_wh=5,waiting_wh=0,charger_reachable=False)
        self.assertEqual(flow.reservations,{slot:'a'});self.assertEqual(flow.inbound_claims,{'r':'a'})
        self.assertIs(clock.table.get('r'),plan)
        tx.begin_crossdock_lift('a','r',5,trajectory=route,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        self.assertEqual(flow.reservations,{});self.assertEqual(flow.inbound_claims,{})
        self.assertEqual(flow.records['a'].pending_robot,'r')

class AtomicStorageOutboundExclusionTests(unittest.TestCase):
    def test_outbound_entry_points_reject_during_real_storage_drop(self):
        from copy import deepcopy
        clock,cell=StorageDropTransactionTests().prepare();tx=WorldTransactions(clock)
        plan=tx.begin_storage_drop("a","r",0,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        flow_before=deepcopy(clock.flow.__dict__);plan_before=clock.table.get("r")
        energy_before=clock.meters["r"].battery.remaining_wh
        position=plan.trajectory.position_at(0);trajectory=Trajectory((),position,0)
        budget={"trajectory":trajectory,"to_charger_wh":5,"waiting_wh":0,"charger_reachable":True}
        for operation in (tx.begin_outbound_lift,tx.begin_crossdock_lift,tx.convert_carried_to_crossdock):
            with self.subTest(operation=operation.__name__):
                with self.assertRaisesRegex(ValueError,"storage drop in progress"):
                    operation("a","r",0,**budget)
                self.assertEqual(clock.flow.__dict__,flow_before)
                self.assertEqual(clock.table.get("r"),plan_before)
                self.assertEqual(clock.meters["r"].battery.remaining_wh,energy_before)
        end=clock.meters["r"].config.drop_time;clock.advance(0,end,minimums={"r":30})
        tx.complete_storage_drop("a","r",end,expected_version=plan.version,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        self.assertEqual(clock.flow.inventory,{cell:"a"});clock.flow.validate();clock._check_inventory(end)

    def test_real_drop_revalidation_reports_typed_block_without_mutation(self):
        from types import SimpleNamespace
        from unittest.mock import patch
        from gridfleet.flow import StorageDropBlocked
        clock,cell=StorageDropTransactionTests().prepare();tx=WorldTransactions(clock);old=clock.table.get("r")
        with patch("gridfleet.storage.validate_temporal",return_value=SimpleNamespace(valid=False,reason="injected unsafe projection")):
            with self.assertRaisesRegex(StorageDropBlocked,"unload revalidation failed"):
                tx.begin_storage_drop("a","r",0,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        self.assertEqual(clock.table.get("r"),old);self.assertEqual(clock.flow.reservations,{cell:"a"})
        self.assertEqual(clock.flow.carriers,{"r":"a"});self.assertIsNone(clock.flow.records["a"].pending_drop_until)
        clock.flow.validate()
