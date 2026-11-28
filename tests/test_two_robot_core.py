"""Two-robot integration of real paths, reservations and cargo events."""
import unittest
from gridfleet.config import ScenarioConfig
from gridfleet.dstar import for_task
from gridfleet.energy import Battery,energy_for,trajectory_energy
from gridfleet.events import EventEngine
from gridfleet.flow import CargoFlow
from gridfleet.map import WarehouseMap
from gridfleet.metrics import cargo_report
from gridfleet.motion import build_trajectory
from gridfleet.reservations import ReservationTable
from gridfleet.storage import validate_temporal
from gridfleet.workload import Inbound,Outbound,Workload

class TwoRobotCoreTests(unittest.TestCase):
    def test_two_crossdock_orders_share_outbound_safely(self):
        m=WarehouseMap.from_dict({'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,
            'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','IAAAAAC'],
            'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},
                         {'id':'in2','row':4,'col':0,'type':'INBOUND'},
                         {'id':'out','row':0,'col':6,'type':'OUTBOUND'},
                         {'id':'ch','row':4,'col':6,'type':'CHARGING'}]})
        w=Workload((Inbound('a',0,'in1'),Inbound('b',0,'in2')),
                   (Outbound('a',0,'out'),Outbound('b',0,'out')),())
        flow=CargoFlow(m,w,(),validate_temporal(m,()));conf=ScenarioConfig()
        table=ReservationTable(5,7,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=m)
        batteries={'r1':Battery(500,500),'r2':Battery(500,500)}
        def build(path,at):
            return build_trajectory(path,cell_size=1,acceleration=conf.acceleration,deceleration=conf.deceleration,
                    max_speed=conf.max_speed,direction_change_time=conf.direction_change_time,start_time=at)
        def plan(start,goal,allowed,*,loaded=False,blocked=frozenset(),at=0):
            path=for_task(m,start,goal,loaded=loaded,inventory=set(blocked),allowed_facilities=frozenset(allowed)).path()
            self.assertIsNotNone(path)
            return build(path,at)
        def consume(robot,amount):batteries[robot]=batteries[robot].consume(amount)
        def move_energy(trajectory,loaded=False):
            return trajectory_energy(trajectory,move_power_w=conf.loaded_power if loaded else conf.empty_power,idle_power_w=conf.idle_power)
        for robot,cell in (('r1',(1,1)),('r2',(3,1))):table.commit(robot,build([cell],0))
        flow.arrive('a',0);flow.arrive('b',0);flow.admit('in1',0);flow.admit('in2',0)
        empty1=plan((1,1),(0,0),{'in1'});empty2=plan((3,1),(4,0),{'in2'})
        charge_route2=plan((0,6),(4,6),{'out','ch'},loaded=True,blocked={(1,6)})
        exit_route=plan((0,6),(1,6),{'out'})
        charge_route1=plan((1,6),(4,6),{'ch'})
        reserve1=move_energy(exit_route)+move_energy(charge_route1)
        reserve2=move_energy(charge_route2)
        table.replace_at_stop('r1',empty1,0);table.replace_at_stop('r2',empty2,0)
        event_order=[];waiting_started={}
        segments={'r1':list(empty1.segments),'r2':list(empty2.segments)}
        def handle(event,engine):
            kind=event.kind;event_order.append(kind)
            if kind=='r1_pickup':
                consume('r1',move_energy(empty1)+energy_for(conf.lift_drop_power,conf.lift_time))
                loaded=plan((0,0),(0,6),{'in1','out'},loaded=True,at=engine.time)
                self.assertTrue(batteries['r1'].can_accept(move_energy(loaded,True)+energy_for(conf.lift_drop_power,conf.drop_time),reserve1,0,conf.energy_reserve,charger_reachable=True))
                table.replace_at_stop('r1',loaded,engine.time,half_row=.475,half_col=.475)
                segments['r1'].extend(loaded.segments)
                flow.lift_inbound('a','r1',engine.time,cross_dock=True)
                engine.schedule(loaded.end_time,0,'r1_arrive',payload=loaded)
            elif kind=='r2_wait':
                consume('r2',move_energy(empty2));waiting_started['r2']=engine.time
            elif kind=='r1_arrive':
                consume('r1',move_energy(event.payload,True))
                engine.schedule(engine.time+conf.drop_time,0,'r1_drop')
            elif kind=='r1_drop':
                consume('r1',energy_for(conf.lift_drop_power,conf.drop_time))
                flow.deliver('a',engine.time);engine.schedule(engine.time+flow.processing_time,0,'r1_depart')
            elif kind=='r1_depart':
                flow.depart('a',engine.time)
                leave=plan((0,6),(1,6),{'out'},at=engine.time)
                table.replace_at_stop('r1',leave,engine.time)
                segments['r1'].extend(leave.segments)
                engine.schedule(leave.end_time,0,'r1_clear',payload=leave)
            elif kind=='r1_clear':
                consume('r1',move_energy(event.payload))
                wait=engine.time-waiting_started['r2']
                consume('r2',energy_for(conf.idle_power,wait))
                loaded=plan((4,0),(0,6),{'in2','out'},loaded=True,blocked={(1,6)},at=engine.time+conf.lift_time)
                # The robot stays at its inbound position during the lift.
                engine.schedule(loaded.start_time,0,'r2_pickup',payload=loaded)
            elif kind=='r2_pickup':
                consume('r2',energy_for(conf.lift_drop_power,conf.lift_time))
                self.assertTrue(batteries['r2'].can_accept(move_energy(event.payload,True)+energy_for(conf.lift_drop_power,conf.drop_time),reserve2,0,conf.energy_reserve,charger_reachable=True))
                table.replace_at_stop('r2',event.payload,engine.time,half_row=.475,half_col=.475)
                segments['r2'].extend(event.payload.segments)
                flow.lift_inbound('b','r2',engine.time,cross_dock=True)
                engine.schedule(event.payload.end_time,0,'r2_arrive',payload=event.payload)
            elif kind=='r2_arrive':
                consume('r2',move_energy(event.payload,True))
                engine.schedule(engine.time+conf.drop_time,0,'r2_drop')
            elif kind=='r2_drop':
                consume('r2',energy_for(conf.lift_drop_power,conf.drop_time))
                flow.deliver('b',engine.time);engine.schedule(engine.time+flow.processing_time,0,'r2_depart')
            elif kind=='r2_depart':flow.depart('b',engine.time)
            flow.validate()
        engine=EventEngine(handle,advance=lambda before,after:table.advance_to(after))
        engine.schedule(empty1.end_time+conf.lift_time,0,'r1_pickup')
        engine.schedule(empty2.end_time,0,'r2_wait');engine.start()
        while engine.next_time is not None:engine.step()
        from gridfleet.motion import Trajectory
        from test_continuous_oracle import analytic_collision
        full1=Trajectory(tuple(segments['r1']),empty1.initial,0)
        full2=Trajectory(tuple(segments['r2']),empty2.initial,0)
        self.assertFalse(analytic_collision(full1,full2,.475,.475))
        report=cargo_report(flow)
        self.assertEqual((report.planned_outbound,report.completed_outbound,report.failed_outbound),(2,2,0))
        self.assertEqual(report.completed_crossdock,2)
        self.assertLess(event_order.index('r1_depart'),event_order.index('r2_drop'))
        self.assertTrue(batteries['r1'].can_accept(0,move_energy(charge_route1),0,conf.energy_reserve,charger_reachable=True))
        self.assertTrue(batteries['r2'].can_accept(0,reserve2,0,conf.energy_reserve,charger_reachable=True))
        engine.finish(all_terminal=all(c.state=='DEPARTED' for c in flow.records.values()))
        self.assertEqual(engine.status,'COMPLETED')
