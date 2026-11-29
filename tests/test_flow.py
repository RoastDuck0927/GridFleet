import unittest
from gridfleet.flow import CargoFlow
from gridfleet.storage import Stock, validate_temporal
from gridfleet.workload import Inbound, Outbound, Workload
from test_storage import MAP

class FlowTests(unittest.TestCase):
    def make(self):
        w = Workload((Inbound('a',0,'in'),Inbound('b',0,'in')),
                     (Outbound('a',10,'out'),Outbound('b',20,'out')), ())
        return CargoFlow(MAP,w,(),validate_temporal(MAP,()))
    def test_fifo_ownership_and_release(self):
        f = self.make(); f.arrive('a',0); f.arrive('b',0)
        self.assertEqual(f.admit('in',0),'a')
        with self.assertRaises(ValueError): f.admit('in',0)
        with self.assertRaises(ValueError): f.lift_inbound('a','r',0,cross_dock=True)
        result = f.reserve('a',0); self.assertIsNotNone(result.cell)
        f.lift_inbound('a','r',0); self.assertEqual(f.admit('in',0),'b')
        with self.assertRaises(ValueError): f.lift_inbound('b','r',0,cross_dock=True)
        f.store('a',1)
        with self.assertRaises(ValueError): f.lift_outbound('a','r',9)
        f.lift_outbound('a','r',10); f.deliver('a',11)
        with self.assertRaises(ValueError): f.depart('a',12)
        f.depart('a',13)
        self.assertEqual(f.records['a'].state,'DEPARTED')
        self.assertNotIn('r',f.carriers)

    def test_crossdock_only_after_release_and_port_exclusive(self):
        f=self.make(); f.arrive('a',0); f.arrive('b',0); f.admit('in',0)
        f.lift_inbound('a','r1',10,cross_dock=True); f.admit('in',10)
        f.lift_inbound('b','r2',20,cross_dock=True)
        f.deliver('a',20)
        with self.assertRaises(ValueError): f.deliver('b',20)
        f.depart('a',22); f.deliver('b',22); f.depart('b',24)
        self.assertEqual(f.records['b'].departed_time,24)

    def test_initial_blocking(self):
        initial=(Stock('early',(1,2),1,'out'),Stock('block',(1,4),10,'out'))
        w=Workload((),(Outbound('early',1,'out'),Outbound('block',10,'out')),('early','block'))
        with self.assertRaises(ValueError): CargoFlow(MAP,w,initial,validate_temporal(MAP,initial))

if __name__ == '__main__': unittest.main()

class RejectionTests(unittest.TestCase):
    def test_full_storage_rejects_and_preserves_order(self):
        initial=(Stock('i1',(1,2),10,'out'), Stock('i2',(1,3),9,'out'), Stock('i3',(1,4),8,'out'))
        workload=Workload((Inbound('new',0,'in'),),
                          (Outbound('i1',10,'out'),Outbound('i2',9,'out'),Outbound('i3',8,'out'),Outbound('new',20,'out')),
                          ('i1','i2','i3'))
        f=CargoFlow(MAP,workload,initial,validate_temporal(MAP,initial))
        f.arrive('new',0); f.admit('in',0); f.reject_if_no_storage('new',0)
        self.assertEqual(f.records['new'].state,'REJECTED')
        self.assertIsNotNone(f.records['new'].reason)
        self.assertEqual(len(f.records),4)
        self.assertIsNone(f.inbound_active['in'])
        self.assertFalse(f.reservations)

    def test_no_robot_does_not_imply_no_storage(self):
        f=FlowTests().make(); f.arrive('a',0); f.admit('in',0)
        with self.assertRaises(ValueError): f.reject_if_no_storage('a',0)
        self.assertEqual(f.records['a'].state,'AT_INBOUND')

class ReservationSafetyTests(unittest.TestCase):
    def test_reserved_cargo_does_not_lose_reservation_on_unplanned_conversion(self):
        f=FlowTests().make(); f.arrive('a',0); f.admit('in',0)
        result=f.reserve('a',0)
        with self.assertRaises(ValueError): f.lift_inbound('a','r',10,cross_dock=True)
        self.assertEqual(f.reservations[result.cell],'a')
        self.assertEqual(f.records['a'].state,'AT_INBOUND')

class OutboundOccupancyTests(unittest.TestCase):
    def test_in_transit_outbound_causes_wait_not_rejection(self):
        f=FlowTests().make(); f.arrive('a',0); f.arrive('b',0); f.admit('in',0)
        f.lift_inbound('a','r',10,cross_dock=True); f.admit('in',10)
        with self.assertRaisesRegex(ValueError,'occupancy is unresolved'): f.reserve('b',10)
        with self.assertRaisesRegex(ValueError,'occupancy is unresolved'): f.reject_if_no_storage('b',10)
        self.assertEqual(f.records['b'].state,'AT_INBOUND')
        f.deliver('a',10); f.depart('a',12)
        self.assertIsNotNone(f.reserve('b',12).cell)

class UnloadChecksTests(unittest.TestCase):
    def test_unload_waits_on_unresolved_outbound_and_keeps_cargo(self):
        f=FlowTests().make(); f.arrive('a',0); f.arrive('b',0); f.admit('in',0)
        f.reserve('a',0); f.lift_inbound('a','r1',0); f.admit('in',0)
        f.lift_inbound('b','r2',20,cross_dock=True)
        with self.assertRaisesRegex(ValueError,'occupancy is unresolved'): f.store('a',20)
        self.assertEqual(f.records['a'].state,'CARRIED_INBOUND')
        self.assertEqual(f.carriers['r1'],'a')
        self.assertIn(f.records['a'].reserved_cell, f.reservations)
        f.deliver('b',20); f.depart('b',22); f.store('a',22)
        self.assertEqual(f.records['a'].state,'STORED')

class CarriedCrossDockTests(unittest.TestCase):
    def prepare(self, with_other=False):
        from gridfleet.motion import build_trajectory
        from gridfleet.reservations import ReservationTable
        f=FlowTests().make(); f.arrive('a',0); f.admit('in',0); result=f.reserve('a',0);f.lift_inbound('a','r',0)
        table=ReservationTable(3,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        stationary=build_trajectory([(1,1)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2)
        table.commit('r',stationary)
        if with_other:
            other=build_trajectory([(1,4)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2)
            table.commit('other',other)
        table.advance_to(10)
        future=build_trajectory([(1,1),(1,2),(1,3),(1,4),(1,5)],cell_size=1,
                 acceleration=.5,deceleration=.5,max_speed=2,start_time=10)
        return f,result,table,future
    def test_success_changes_ownership_and_reservation_atomically(self):
        from gridfleet.energy import Battery
        from gridfleet.config import ScenarioConfig
        f,result,table,future=self.prepare()
        plan=f.convert_carried_to_crossdock('a',10,trajectory=future,table=table,battery=Battery(500,500),
                  config=ScenarioConfig(),to_charger_wh=5,waiting_wh=2,charger_reachable=True)
        self.assertEqual(plan.version,2);self.assertEqual(f.records['a'].state,'CARRIED_OUTBOUND')
        self.assertEqual(f.carriers['r'],'a');self.assertNotIn(result.cell,f.reservations)
    def test_unsafe_energy_keeps_old_plan_and_reservation(self):
        from gridfleet.energy import Battery
        from gridfleet.config import ScenarioConfig
        f,result,table,future=self.prepare();old=table.get('r')
        with self.assertRaises(ValueError):
            f.convert_carried_to_crossdock('a',10,trajectory=future,table=table,battery=Battery(500,1),
                  config=ScenarioConfig(),to_charger_wh=5,waiting_wh=2,charger_reachable=True)
        self.assertEqual(table.get('r'),old);self.assertEqual(f.reservations[result.cell],'a')
        self.assertEqual(f.records['a'].state,'CARRIED_INBOUND')

class CrossDockChecksTests(unittest.TestCase):
    def test_kinematics_and_conflict_cannot_drop_original_reservation(self):
        from gridfleet.energy import Battery
        from gridfleet.config import ScenarioConfig
        from gridfleet.motion import build_trajectory
        f,result,table,future=CarriedCrossDockTests().prepare()
        bad=build_trajectory([(1,1),(1,2),(1,3),(1,4),(1,5)],cell_size=1,
              acceleration=100,deceleration=100,max_speed=100,start_time=10)
        with self.assertRaisesRegex(ValueError,'kinematics'):
            f.convert_carried_to_crossdock('a',10,trajectory=bad,table=table,battery=Battery(500,500),
                config=ScenarioConfig(),to_charger_wh=5,waiting_wh=2,charger_reachable=True)
        self.assertEqual(table.get('r').version,1); self.assertEqual(f.reservations[result.cell],'a')
        f,result,table,future=CarriedCrossDockTests().prepare(with_other=True)
        with self.assertRaises(ValueError):
            f.convert_carried_to_crossdock('a',10,trajectory=future,table=table,battery=Battery(500,500),
                config=ScenarioConfig(),to_charger_wh=5,waiting_wh=2,charger_reachable=True)
        self.assertEqual(table.get('r').version,1);self.assertEqual(f.records['a'].state,'CARRIED_INBOUND')

class ConservationTests(unittest.TestCase):
    def test_each_transition_preserves_ledger(self):
        f=FlowTests().make();f.validate()
        f.arrive('a',0);f.validate();f.arrive('b',0);f.validate()
        f.admit('in',0);f.validate();f.reserve('a',0);f.validate()
        f.lift_inbound('a','r',0);f.validate();f.store('a',1);f.validate()
        f.lift_outbound('a','r',10);f.validate();f.deliver('a',11);f.validate()
        f.depart('a',13);f.validate()
    def test_detects_corrupt_index_and_duplicate_ownership(self):
        f=FlowTests().make();f.arrive('a',0);f.admit('in',0);f.reserve('a',0);f.lift_inbound('a','r',0)
        f.carriers['other']='a'
        with self.assertRaises(ValueError):f.validate()

class CorruptionSafetyTests(unittest.TestCase):
    def test_invalid_state_blocks_further_operations(self):
        f=FlowTests().make();f.arrive('a',0);f.queues['in'].append('a')
        with self.assertRaises(ValueError):f.admit('in',0)
        self.assertEqual(f.records['a'].state,'EXTERNAL_QUEUE')

class CrossDockEnergyTests(unittest.TestCase):
    def test_budget_includes_drop_and_high_idle_power(self):
        from gridfleet.energy import Battery
        from gridfleet.config import ScenarioConfig
        f,result,table,future=CarriedCrossDockTests().prepare()
        config=ScenarioConfig(idle_power=1000,lift_drop_power=10000,drop_time=200)
        with self.assertRaisesRegex(ValueError,'energy budget'):
            f.convert_carried_to_crossdock('a',10,trajectory=future,table=table,battery=Battery(500,500),
                config=config,to_charger_wh=0,waiting_wh=0,charger_reachable=True)
        self.assertEqual(table.get('r').version,1);self.assertEqual(f.reservations[result.cell],'a')

class CrossDockIdlePowerTests(unittest.TestCase):
    def test_high_idle_power_is_accounted_conservatively(self):
        from gridfleet.energy import Battery
        from gridfleet.config import ScenarioConfig
        f,result,table,future=CarriedCrossDockTests().prepare()
        with self.assertRaisesRegex(ValueError,'energy budget'):
            f.convert_carried_to_crossdock('a',10,trajectory=future,table=table,battery=Battery(500,100),
                config=ScenarioConfig(idle_power=100000),to_charger_wh=0,waiting_wh=0,charger_reachable=True)
        self.assertEqual(table.get('r').version,1)

class QueueCapacityTests(unittest.TestCase):
    def workload(self):
        return Workload((Inbound('a',0,'in'),Inbound('b',0,'in')),
                        (Outbound('a',10,'out'),Outbound('b',20,'out')),())
    def test_capacity_one_rejects_overflow_without_losing_order(self):
        f=CargoFlow(MAP,self.workload(),(),validate_temporal(MAP,()),inbound_queue_capacity=1)
        f.arrive('a',0);f.arrive('b',0)
        self.assertEqual(f.records['b'].state,'REJECTED')
        self.assertIn('capacity',f.records['b'].reason)
        self.assertEqual(len(f.records),2)
        self.assertEqual(f.admit('in',0),'a');f.validate()
    def test_zero_capacity_allows_direct_handoff(self):
        f=CargoFlow(MAP,self.workload(),(),validate_temporal(MAP,()),inbound_queue_capacity=0)
        f.arrive('a',0);f.arrive('b',0)
        self.assertEqual(f.records['a'].state,'AT_INBOUND')
        self.assertEqual(f.records['b'].state,'REJECTED')
        f.validate()

class AtomicCrossDockLiftTests(unittest.TestCase):
    def prepare(self, with_other=False):
        from gridfleet.config import ScenarioConfig
        from gridfleet.energy import Battery
        from gridfleet.motion import Trajectory,build_trajectory
        from gridfleet.reservations import ReservationTable
        f=FlowTests().make();f.arrive('a',0);f.admit('in',0);r=f.reserve('a',0)
        table=ReservationTable(3,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        stationary=build_trajectory([(0,0)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2)
        table.commit('r',stationary)
        if with_other:
            other=build_trajectory([(1,4)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2)
            table.commit('other',other)
        table.advance_to(10)
        moving=build_trajectory([(0,0),(0,1),(1,1),(1,2),(1,3),(1,4),(1,5)],cell_size=1,
              acceleration=.5,deceleration=.5,max_speed=2,start_time=12)
        trajectory=Trajectory(moving.segments,moving.initial,10)
        kwargs=dict(trajectory=trajectory,table=table,battery=Battery(500,500),config=ScenarioConfig(),
                    to_charger_wh=5,waiting_wh=2,charger_reachable=True)
        return f,r,table,kwargs
    def test_safe_plan_commits_before_lift_and_operation_is_atomic(self):
        from gridfleet.motion import build_trajectory
        f,r,table,kw=self.prepare()
        plan=f.begin_reserved_crossdock_lift('a','r',10,**kw)
        self.assertEqual(plan.locked_until,12);self.assertNotIn(r.cell,f.reservations)
        self.assertEqual(f.records['a'].state,'AT_INBOUND');self.assertEqual(f.busy_robots['r'],'a')
        with self.assertRaises(ValueError):f.complete_reserved_crossdock_lift('a',11,table=table)
        with self.assertRaises(ValueError):
            table.replace_at_stop('r',build_trajectory([(0,0)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2,start_time=11),11)
        table.advance_to(12);f.complete_reserved_crossdock_lift('a',12,table=table)
        self.assertEqual(f.records['a'].state,'CARRIED_OUTBOUND');self.assertEqual(f.carriers['r'],'a')
        self.assertIsNone(f.inbound_active['in']);f.validate()
    def test_failed_budget_keeps_old_plan_and_reservation(self):
        from gridfleet.energy import Battery
        f,r,table,kw=self.prepare();kw['battery']=Battery(500,1);old=table.get('r')
        with self.assertRaises(ValueError):f.begin_reserved_crossdock_lift('a','r',10,**kw)
        self.assertEqual(table.get('r'),old);self.assertEqual(f.reservations[r.cell],'a')
        self.assertIsNone(f.records['a'].pending_robot)

class CrossDockClockTests(unittest.TestCase):
    def test_state_cannot_advance_past_reservation_clock(self):
        f,r,table,kw=AtomicCrossDockLiftTests().prepare()
        table.advance_to(11)
        with self.assertRaises(ValueError):f.begin_reserved_crossdock_lift('a','r',10,**kw)
        self.assertEqual(f.reservations[r.cell],'a')
        self.assertEqual(table.get('r').version,1)

class AtomicLiftConflictTests(unittest.TestCase):
    def test_other_robot_conflict_preserves_reservation_and_busy_state(self):
        f,r,table,kw=AtomicCrossDockLiftTests().prepare(with_other=True);old=table.get('r')
        with self.assertRaises(ValueError):f.begin_reserved_crossdock_lift('a','r',10,**kw)
        self.assertEqual(table.get('r'),old);self.assertEqual(f.reservations[r.cell],'a')
        self.assertEqual(f.records['a'].state,'AT_INBOUND');self.assertFalse(f.busy_robots)

class OutboundReadinessTests(unittest.TestCase):
    def test_release_and_real_unblocking_are_required(self):
        initial=(Stock('early',(1,4),1,'out'),Stock('late',(1,2),10,'out'))
        w=Workload((),(Outbound('early',1,'out'),Outbound('late',10,'out')),('early','late'))
        f=CargoFlow(MAP,w,initial,validate_temporal(MAP,initial))
        self.assertEqual(f.ready_outbound(0),())
        with self.assertRaises(ValueError):f.ready_outbound(10)
        f.advance_to(1)
        self.assertEqual([x[0] for x in f.ready_outbound(1)],['early'])
        f.lift_outbound('early','r',1)
        self.assertEqual(f.ready_outbound(1),())
        f.deliver('early',2);f.depart('early',4);f.advance_to(10)
        self.assertEqual([x[0] for x in f.ready_outbound(10)],['late'])

class PerPortQueueTests(unittest.TestCase):
    def test_independent_port_capacities(self):
        from gridfleet.map import WarehouseMap
        m=WarehouseMap.from_dict({'schemaVersion':1,'rows':3,'cols':6,'cellSizeMeters':1,
          'grid':['IAAAIO','ASSSSA','AACAAA'],
          'facilities':[{'id':'i1','row':0,'col':0,'type':'INBOUND'},{'id':'i2','row':0,'col':4,'type':'INBOUND'},
                        {'id':'o','row':0,'col':5,'type':'OUTBOUND'},{'id':'c','row':2,'col':2,'type':'CHARGING'}]})
        w=Workload((Inbound('a',0,'i1'),Inbound('b',0,'i1'),Inbound('c',0,'i2'),Inbound('d',0,'i2')),
                   tuple(Outbound(x,10,'o') for x in ('a','b','c','d')),())
        f=CargoFlow(m,w,(),validate_temporal(m,()),inbound_queue_capacity={'i1':0,'i2':2})
        for cid in ('a','b','c','d'):f.arrive(cid,0)
        self.assertEqual(f.records['a'].state,'AT_INBOUND');self.assertEqual(f.records['b'].state,'REJECTED')
        self.assertEqual(list(f.queues['i2']),['c','d']);f.validate()
        with self.assertRaises(ValueError):CargoFlow(m,w,(),validate_temporal(m,()),inbound_queue_capacity={'unknown':1})

class NoRelocationTests(unittest.TestCase):
    def test_stored_cargo_cannot_be_unloaded_to_another_storage_cell(self):
        f=FlowTests().make();f.arrive('a',0);f.admit('in',0);f.reserve('a',0)
        f.lift_inbound('a','r',0);f.store('a',1)
        f.lift_outbound('a','r',10)
        with self.assertRaises(ValueError):f.store('a',10)
        self.assertEqual(f.records['a'].state,'CARRIED_OUTBOUND')
        self.assertEqual(f.carriers['r'],'a');self.assertIsNone(f.records['a'].reserved_cell)
        f.validate()

class SimultaneousInboundReservationTests(unittest.TestCase):
    def test_two_arrivals_keep_distinct_reserved_cells_and_revalidate_drops(self):
        from gridfleet.map import WarehouseMap
        m=WarehouseMap.from_dict({'schemaVersion':1,'rows':3,'cols':6,'cellSizeMeters':1,
            'grid':['IAAAIO','ASSSSA','AACAAA'],
            'facilities':[{'id':'i1','row':0,'col':0,'type':'INBOUND'},
                          {'id':'i2','row':0,'col':4,'type':'INBOUND'},
                          {'id':'o','row':0,'col':5,'type':'OUTBOUND'},
                          {'id':'c','row':2,'col':2,'type':'CHARGING'}]})
        work=Workload((Inbound('a',0,'i1'),Inbound('b',0,'i2')),
                      (Outbound('a',100,'o'),Outbound('b',200,'o')),())
        flow=CargoFlow(m,work,(),validate_temporal(m,()))
        flow.arrive('a',0);flow.arrive('b',0)
        flow.admit('i1',0);flow.admit('i2',0)
        a=flow.reserve('a',0);b=flow.reserve('b',0)
        self.assertIsNotNone(a.cell);self.assertIsNotNone(b.cell);self.assertNotEqual(a.cell,b.cell)
        self.assertEqual(flow.reservations,{a.cell:'a',b.cell:'b'})
        flow.lift_inbound('a','r1',0);flow.lift_inbound('b','r2',0)
        self.assertEqual(flow.carriers,{'r1':'a','r2':'b'})
        flow.store('a',1);self.assertEqual(flow.records['b'].reserved_cell,b.cell)
        flow.store('b',1)
        self.assertEqual(flow.inventory,{a.cell:'a',b.cell:'b'});self.assertEqual(flow.reservations,{})
        flow.validate()
