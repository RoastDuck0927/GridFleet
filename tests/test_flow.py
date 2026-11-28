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
