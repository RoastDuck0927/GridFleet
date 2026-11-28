import unittest
from gridfleet.flow import CargoFlow
from gridfleet.metrics import cargo_report
from gridfleet.storage import validate_temporal
from gridfleet.workload import Inbound,Outbound,Workload
from test_storage import MAP

class CargoReportTests(unittest.TestCase):
    def test_real_denominators_crossdock_and_rejection(self):
        w=Workload((Inbound('a',0,'in'),Inbound('b',0,'in')),
                   (Outbound('a',0,'out'),Outbound('b',5,'out')),())
        f=CargoFlow(MAP,w,(),validate_temporal(MAP,()),inbound_queue_capacity=1)
        f.arrive('a',0);f.arrive('b',0);f.admit('in',0)
        f.lift_inbound('a','r',0,cross_dock=True);f.deliver('a',2);f.depart('a',4)
        report=cargo_report(f)
        self.assertEqual((report.planned_outbound,report.completed_outbound,report.failed_outbound),(2,1,1))
        self.assertEqual(report.outbound_completion_rate,.5)
        self.assertEqual(report.inbound_rejection_rate,.5)
        self.assertEqual(report.completed_crossdock,1)
        self.assertEqual(report.outbound_response_samples,1);self.assertEqual(report.mean_outbound_response_s,4)
        self.assertEqual(report.inbound_response_samples,0);self.assertIsNone(report.mean_inbound_response_s)
        self.assertEqual(report.failure_reasons[0][0],'b')
    def test_no_samples_are_not_fabricated(self):
        f=CargoFlow(MAP,Workload((),(),()),(),validate_temporal(MAP,()))
        r=cargo_report(f)
        self.assertIsNone(r.inbound_rejection_rate);self.assertIsNone(r.outbound_completion_rate)
        self.assertIsNone(r.mean_outbound_response_s)

class StoredResponseTests(unittest.TestCase):
    def test_inbound_response_uses_actual_storage_completion(self):
        w=Workload((Inbound('a',2,'in'),),(Outbound('a',20,'out'),),())
        f=CargoFlow(MAP,w,(),validate_temporal(MAP,()))
        f.arrive('a',2);f.admit('in',2);f.reserve('a',2);f.lift_inbound('a','r',2);f.store('a',9)
        report=cargo_report(f)
        self.assertEqual(report.inbound_response_samples,1)
        self.assertEqual(report.mean_inbound_response_s,7)
        self.assertEqual(report.unfinished_outbound,1)
        self.assertEqual(report.outbound_completion_rate,0)

class TimeWeightedTests(unittest.TestCase):
    def test_piecewise_integral_not_sample_average(self):
        from gridfleet.metrics import TimeWeightedMetric
        m=TimeWeightedMetric(2)
        self.assertIsNone(m.mean(0))
        m.update(1,10);m.update(2,4)
        self.assertEqual(m.mean(10),(2+10+4*8)/10)
        self.assertEqual(m.mean(10),m.mean(10))
        with self.assertRaises(ValueError):m.update(1,0)

class PercentileTests(unittest.TestCase):
    def test_explicit_interpolation_and_no_samples(self):
        from gridfleet.metrics import percentile95
        self.assertIsNone(percentile95([]))
        self.assertEqual(percentile95([3]),3)
        self.assertAlmostEqual(percentile95([0,10,20]),19)
        with self.assertRaises(ValueError):percentile95([float('nan')])
