import io
import unittest
from openpyxl import load_workbook
from gridfleet.config import ScenarioConfig
from gridfleet.map import WarehouseMap
from gridfleet.workload import generate_workload, load_workload, save_template, WorkloadError
from test_m1 import MAP

class InputBoundaryTests(unittest.TestCase):
    def setUp(self): self.map = WarehouseMap.from_dict(MAP)
    def book(self):
        f = io.BytesIO(); save_template(f); f.seek(0); return load_workbook(f)
    def read(self, wb):
        f = io.BytesIO(); wb.save(f); f.seek(0); return load_workload(f, self.map)

    def test_missing_sheet_and_wrong_headers(self):
        wb = self.book(); del wb['Outbound']; wb['Inbound']['A1'] = 'Wrong'
        with self.assertRaises(WorkloadError) as e: self.read(wb)
        self.assertEqual({(i.sheet, i.row) for i in e.exception.issues}, {('Outbound',1), ('Inbound',1)})

    def test_invalid_id_time_port_duplicate_and_unknown(self):
        wb = self.book()
        for row in [('A', 0, 'IN-01'), ('A', 1, 'IN-01'), ('B', -2, 'IN-01'),
                    ('C', 'nan', 'IN-01'), ('D', True, 'IN-01'), ('E', 1, 'OUT-01'),
                    (123, 1, 'IN-01')]: wb['Inbound'].append(row)
        for row in [('A', 0, 'OUT-01'), ('A', 1, 'OUT-01'), ('Z', 1, 'OUT-01')]: wb['Outbound'].append(row)
        wb['InitialInventory'].append(['A'])
        with self.assertRaises(WorkloadError) as e: self.read(wb)
        errors = {(i.sheet, i.row) for i in e.exception.issues}
        self.assertTrue({('Inbound',3),('Inbound',4),('Inbound',5),('Inbound',6),('Inbound',7),('Inbound',8),('Outbound',3),('Outbound',4)} <= errors)
        self.assertIn('initial inventory and inbound', str(e.exception))

    def test_generator_rate_weights_and_ranges(self):
        kw = dict(seed=123, initial_storage_rate=1.0, inbound_count=10,
                  inbound_port_weights={'IN-01':1}, outbound_port_weights={'OUT-01':2},
                  storage_seconds_range=(10,20))
        a = generate_workload(self.map, **kw)
        self.assertEqual(a, generate_workload(self.map, **kw))
        self.assertEqual(len(a.initial), 3)
        arrivals = {x.cargo_id:x.arrival_time for x in a.inbound}
        for item in a.outbound:
            duration = item.release_time - arrivals.get(item.cargo_id,0)
            self.assertGreaterEqual(duration, 10); self.assertLessEqual(duration, 20)
        for bad in ({'initial_count':1}, {'inbound_port_weights':{'OUT-01':1}},
                    {'storage_seconds_range':(20,10)}, {'outbound_port_weights':{'OUT-01':0}}):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                generate_workload(self.map, **(kw | bad))

    def test_config_boundaries(self):
        for kw in ({'acceleration':0}, {'time_safety_buffer':0}, {'robot_height':.3},
                   {'loaded_power':float('nan')}, {'initial_soc':1.1}, {'inbound_queue_capacity':-1}):
            with self.subTest(kw=kw), self.assertRaises(ValueError): ScenarioConfig(**kw)

if __name__ == '__main__': unittest.main()
