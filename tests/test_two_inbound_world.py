"""Real shared-clock two-robot inbound reservation integration."""
import unittest
from gridfleet.config import ScenarioConfig
from gridfleet.dstar import for_task
from gridfleet.energy import Battery,EnergyMeter,trajectory_energy
from gridfleet.flow import CargoFlow
from gridfleet.inventory_time import InventoryTimeline
from gridfleet.map import WarehouseMap
from gridfleet.motion import Trajectory,build_trajectory
from gridfleet.operation_execution import OperationExecution
from gridfleet.reservations import ReservationTable
from gridfleet.shared_execution import SharedExecution
from gridfleet.storage import validate_temporal
from gridfleet.workload import Inbound,Outbound,Workload
from gridfleet.world_clock import WorldClock
from gridfleet.world_transactions import WorldTransactions
from test_continuous_oracle import analytic_collision
from test_fleet_motion import independent_loaded_pallet_collision

class TwoInboundWorldTests(unittest.TestCase):
    def test_two_inbound_lifts_and_storage_share_real_clock(self):
        m=WarehouseMap.from_dict({'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,
            'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','IAACAAO'],
            'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},
                          {'id':'in2','row':4,'col':0,'type':'INBOUND'},
                          {'id':'out1','row':0,'col':6,'type':'OUTBOUND'},
                          {'id':'out2','row':4,'col':6,'type':'OUTBOUND'},
                          {'id':'ch','row':4,'col':3,'type':'CHARGING'}]})
        work=Workload((Inbound('a',0,'in1'),Inbound('b',0,'in2')),
                      (Outbound('a',100,'out1'),Outbound('b',200,'out2')),())
        flow=CargoFlow(m,work,(),validate_temporal(m,()));c=ScenarioConfig()
        flow.arrive('a',0);flow.arrive('b',0);flow.admit('in1',0);flow.admit('in2',0)
        cells={cid:flow.reserve(cid,0).cell for cid in ('a','b')}
        self.assertNotEqual(cells['a'],cells['b'])
        table=ReservationTable(5,7,cell_size=1,half_row=.475,half_col=.475,time_buffer=.01,warehouse_map=m)
        def build(path,start):return build_trajectory(path,cell_size=1,acceleration=c.acceleration,deceleration=c.deceleration,max_speed=c.max_speed,direction_change_time=c.direction_change_time,start_time=start)
        starts={'r1':(0,0),'r2':(4,0)}
        for robot,cell in starts.items():table.commit(robot,build([cell],0))
        meters={r:EnergyMeter(Battery(500,500),c,robot_id=r) for r in starts}
        world=WorldClock(flow,table,meters,InventoryTimeline(m));tx=WorldTransactions(world);plans={};budgets={}
        for cid,robot in (('a','r1'),('b','r2')):
            other=cells['b' if cid=='a' else 'a']
            planner=for_task(m,cells[cid],(4,3),loaded=False,inventory=set(),allowed_facilities=frozenset({'ch'}))
            planner.update_blocked(add={other});path=planner.path();self.assertIsNotNone(path)
            budgets[robot]=trajectory_energy(build(path,0),move_power_w=c.empty_power,idle_power_w=c.idle_power)

        for cid,robot,port in (('a','r1','in1'),('b','r2','in2')):
            path=for_task(m,starts[robot],cells[cid],loaded=True,inventory=set(),allowed_facilities=frozenset({port})).path()
            self.assertIsNotNone(path);move=build(path,c.lift_time)
            future=Trajectory(move.segments,move.initial,0)
            plans[robot]=tx.begin_inbound_lift(cid,robot,0,trajectory=future,to_charger_wh=budgets[robot],waiting_wh=0,charger_reachable=True)
        self.assertEqual(flow.inventory,{});self.assertEqual(len(flow.reservations),2)
        floors={r:c.energy_reserve*c.battery_capacity_wh+budgets[r] for r in starts}
        members=[OperationExecution(tx,cid,robot,minimums=floors,to_charger_wh=budgets[robot],waiting_wh=0,charger_reachable=True)
                 for cid,robot in (('a','r1'),('b','r2'))]
        shared=SharedExecution(world,members,minimums=floors,continue_after_lift=True)
        def unload(current,at,runner):
            for robot,cid in sorted(tuple(current.flow.carriers.items())):
                if robot not in runner.members:
                    tx.begin_storage_drop(cid,robot,at,to_charger_wh=budgets[robot],waiting_wh=0,charger_reachable=True)
                    runner.add(OperationExecution(tx,cid,robot,minimums=floors,to_charger_wh=budgets[robot],waiting_wh=0,charger_reachable=True))
        shared.add_after_batch(unload);shared.run()
        self.assertEqual(flow.inventory,{cells['a']:'a',cells['b']:'b'})
        self.assertEqual(flow.carriers,{});self.assertEqual(flow.reservations,{})
        self.assertEqual({x.cargo_id for x in world.inventory.intervals},{'a','b'})
        tr1=plans['r1'].trajectory;tr2=plans['r2'].trajectory
        self.assertTrue(any(a.start_time<b.end_time and b.start_time<a.end_time for a in tr1.segments for b in tr2.segments))
        self.assertFalse(analytic_collision(tr1,tr2,.475,.475))
        for robot,cid in (('r1','a'),('r2','b')):
            trajectory=plans[robot].trajectory
            for pallet in world.inventory.intervals:
                if pallet.cargo_id!=cid:
                    self.assertFalse(independent_loaded_pallet_collision(trajectory,pallet.cell,max(c.lift_time,pallet.start),min(trajectory.end_time,pallet.end)))
        flow.validate();world._check_inventory(flow.time)

class InboundRetargetSearchTests(unittest.TestCase):
    def test_blocked_first_candidate_searches_later_safe_slot(self):
        from gridfleet.storage import allocate_storage,InitialCargo
        from gridfleet.motion_execution import MotionExecution
        m=WarehouseMap.from_dict({'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,
            'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','IAACAAO'],
            'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},
                          {'id':'in2','row':4,'col':0,'type':'INBOUND'},
                          {'id':'out1','row':0,'col':6,'type':'OUTBOUND'},
                          {'id':'out2','row':4,'col':6,'type':'OUTBOUND'},
                          {'id':'ch','row':4,'col':3,'type':'CHARGING'}]})
        work=Workload((Inbound('a',0,'in1'),),(Outbound('a',100,'out1'),),())
        flow=CargoFlow(m,work,(),validate_temporal(m,()));c=ScenarioConfig()
        flow.arrive('a',0);flow.admit('in1',0);old=flow.reserve('a',0).cell;flow.lift_inbound('a','r1',0)
        first=allocate_storage(m,InitialCargo('a',100,'out1'),'in1',(),origin=old,excluded_cells={old}).cell
        self.assertIsNotNone(first)
        def stop(cell):return build_trajectory([cell],cell_size=1,acceleration=c.acceleration,deceleration=c.deceleration,max_speed=c.max_speed)
        table=ReservationTable(5,7,cell_size=1,half_row=.475,half_col=.475,time_buffer=.01,warehouse_map=m)
        table.commit('r1',stop(old));table.commit('r2',stop(first))
        meters={r:EnergyMeter(Battery(500,500),c,robot_id=r) for r in ('r1','r2')}
        world=WorldClock(flow,table,meters,InventoryTimeline(m));tx=WorldTransactions(world)
        choice,plan,station,charge=tx.search_and_retarget_inbound('a','r1',0,waiting_wh=0)
        self.assertNotIn(choice.cell,{first,old});self.assertEqual(flow.reservations,{choice.cell:'a'})
        now=MotionExecution(world,'r1',minimums={'r1':25+charge,'r2':25}).run()
        tx.begin_storage_drop('a','r1',now,to_charger_wh=charge,waiting_wh=0,charger_reachable=True)
        OperationExecution(tx,'a','r1',minimums={'r1':25+charge,'r2':25},to_charger_wh=charge,waiting_wh=0,charger_reachable=True).run()
        self.assertEqual(flow.inventory,{choice.cell:'a'});self.assertEqual(flow.carriers,{})
        self.assertFalse(analytic_collision(plan.trajectory,table.get('r2').trajectory,.475,.475))

class RetargetChargerChoiceTests(unittest.TestCase):
    def make(self):
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,
            'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','CAAAAAC'],
            'facilities':[{'id':'in','row':0,'col':0,'type':'INBOUND'},
                          {'id':'out','row':0,'col':6,'type':'OUTBOUND'},
                          {'id':'left','row':4,'col':0,'type':'CHARGING'},
                          {'id':'right','row':4,'col':6,'type':'CHARGING'}]})
        work=Workload((Inbound('a',0,'in'),),(Outbound('a',100,'out'),),())
        flow=CargoFlow(warehouse,work,(),validate_temporal(warehouse,()));c=ScenarioConfig()
        flow.arrive('a',0);flow.admit('in',0);old=flow.reserve('a',0).cell;flow.lift_inbound('a','r',0)
        table=ReservationTable(5,7,cell_size=1,half_row=.475,half_col=.475,time_buffer=.01,warehouse_map=warehouse)
        table.commit('r',build_trajectory([old],cell_size=1,acceleration=c.acceleration,deceleration=c.deceleration,max_speed=c.max_speed))
        meter=EnergyMeter(Battery(500,250),c,robot_id='r');world=WorldClock(flow,table,{'r':meter},InventoryTimeline(warehouse))
        return world,WorldTransactions(world)
    def test_station_selection_accounts_for_estimated_queue_and_charge_time(self):
        world,tx=self.make();_,_,first,_=tx.search_and_retarget_inbound('a','r',0,waiting_wh=10,estimated_waits={'left':0,'right':0})
        world2,tx2=self.make();waits={'left':0,'right':0};waits[first]=2000
        _,_,second,_=tx2.search_and_retarget_inbound('a','r',0,waiting_wh=10,estimated_waits=waits)
        self.assertNotEqual(first,second)
        self.assertEqual(world.flow.records['a'].state,'CARRIED_INBOUND')
        self.assertEqual(world2.flow.records['a'].state,'CARRIED_INBOUND')
    def test_wait_estimates_must_be_covered_by_waiting_budget(self):
        world,tx=self.make();old=world.table.get('r');slot=world.flow.records['a'].reserved_cell
        with self.assertRaisesRegex(ValueError,'no safe candidate'):
            tx.search_and_retarget_inbound('a','r',0,waiting_wh=0,estimated_waits={'left':1000,'right':1000})
        self.assertEqual(world.table.get('r'),old);self.assertEqual(world.flow.reservations,{slot:'a'})
    def test_real_queued_charger_requires_nonzero_estimate(self):
        from gridfleet.charging import ChargingCoordinator
        from gridfleet.charging_queue import ChargingQueue
        from gridfleet.energy import ChargingStation
        world,tx=self.make();c=world.meters['r'].config;old=world.table.get('r');slot=world.flow.records['a'].reserved_cell
        for cell in ((2,3),(2,1),(2,5)):
            trajectory=build_trajectory([cell],cell_size=1,acceleration=c.acceleration,deceleration=c.deceleration,max_speed=c.max_speed)
            try:world.table.commit('r2',trajectory)
            except ValueError:continue
            break
        else:self.fail('no safe waiting position for second robot')
        world.meters['r2']=EnergyMeter(Battery(500,200),c,robot_id='r2')
        stations={f.id:ChargingStation(f.id,c.charging_power,warehouse_map=world.flow.map) for f in world.flow.map.facilities if f.type=='CHARGING'}
        queue=ChargingQueue(tx,ChargingCoordinator(world.flow,world.table,world.meters,stations));queue.request('r2','left',0)
        with self.assertRaisesRegex(ValueError,'waiting estimates required'):
            tx.search_and_retarget_inbound('a','r',0,waiting_wh=10)
        with self.assertRaisesRegex(ValueError,'invalid charger waiting'):
            tx.search_and_retarget_inbound('a','r',0,waiting_wh=10,estimated_waits={'left':0,'right':0})
        with self.assertRaisesRegex(ValueError,'conservative queue service bound'):
            tx.search_and_retarget_inbound('a','r',0,waiting_wh=10,estimated_waits={'left':1,'right':0})
        self.assertEqual(world.table.get('r'),old);self.assertEqual(world.flow.reservations,{slot:'a'})
        self.assertEqual(world.flow.charging_requests,{'r2':'left'});world.flow.validate()
        from gridfleet.motion import MotionProfile
        from gridfleet.energy import energy_for
        from gridfleet.motion_execution import MotionExecution
        from test_continuous_oracle import analytic_collision
        step=MotionProfile.build(1,c.acceleration,c.deceleration,c.max_speed).duration+c.direction_change_time
        wait=2*world.flow.map.rows*world.flow.map.cols*step+c.charge_target*c.battery_capacity_wh/c.charging_power*3600
        budget=energy_for(c.idle_power,wait)+.1
        choice,plan,station,charge=tx.search_and_retarget_inbound('a','r',0,waiting_wh=budget,estimated_waits={'left':wait,'right':0})
        self.assertEqual(station,'right');minimums={'r':25+charge+budget,'r2':25}
        now=MotionExecution(world,'r',minimums=minimums).run()
        tx.begin_storage_drop('a','r',now,to_charger_wh=charge,waiting_wh=budget,charger_reachable=True)
        OperationExecution(tx,'a','r',minimums=minimums,to_charger_wh=charge,waiting_wh=budget,charger_reachable=True).run()
        self.assertEqual(world.flow.inventory,{choice.cell:'a'});self.assertEqual(world.flow.charging_requests,{'r2':'left'})
        self.assertFalse(analytic_collision(plan.trajectory,world.table.get('r2').trajectory,.475,.475))
