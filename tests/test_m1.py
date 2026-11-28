import copy
import io
import unittest

from openpyxl import load_workbook
from gridfleet.config import ScenarioConfig
from gridfleet.map import MapError, WarehouseMap
from gridfleet.workload import (Inbound, Outbound, Workload, WorkloadError,
                                generate_workload, load_workload, save_template)
from gridfleet.world import WorldState

MAP = {'schemaVersion': 1, 'rows': 3, 'cols': 5, 'cellSizeMeters': 1,
       'grid': ['IAAAO', 'ASSSA', 'AACAA'],
       'facilities': [{'id': 'IN-01', 'row': 0, 'col': 0, 'type': 'INBOUND'},
                      {'id': 'OUT-01', 'row': 0, 'col': 4, 'type': 'OUTBOUND'},
                      {'id': 'CH-01', 'row': 2, 'col': 2, 'type': 'CHARGING'}]}

class MapTests(unittest.TestCase):
    def test_round_trip(self):
        m = WarehouseMap.from_dict(MAP)
        self.assertEqual(WarehouseMap.from_json(m.to_json()), m)
        self.assertEqual(m.to_dict()['facilities'], MAP['facilities'])

    def test_invalid_maps(self):
        for change in ('dimensions', 'cell', 'duplicate', 'type', 'disconnected', 'size'):
            data = copy.deepcopy(MAP)
            if change == 'dimensions': data['rows'] = 4
            if change == 'cell': data['grid'][1] = 'AS?SA'
            if change == 'duplicate': data['facilities'][1]['id'] = 'IN-01'
            if change == 'type': data['facilities'][1]['type'] = 'CHARGING'
            if change == 'disconnected': data['grid'] = ['IXXXO', 'XSSSA', 'AACAA']
            if change == 'size': data['cellSizeMeters'] = float('nan')
            with self.subTest(change=change), self.assertRaises(MapError):
                WarehouseMap.from_dict(data)

class InputTests(unittest.TestCase):
    def setUp(self): self.map = WarehouseMap.from_dict(MAP)

    def workbook(self, workload):
        f = io.BytesIO()
        save_template(f, workload)
        f.seek(0)
        return f

    def test_generated_excel_roundtrip_and_seed(self):
        a = generate_workload(self.map, seed=42, initial_count=2, inbound_count=3)
        self.assertEqual(a, generate_workload(self.map, seed=42, initial_count=2, inbound_count=3))
        self.assertEqual(load_workload(self.workbook(a), self.map), a)

    def test_release_before_arrival_is_allowed(self):
        w = Workload((Inbound('A', 10, 'IN-01'),), (Outbound('A', 2, 'OUT-01'),), ())
        self.assertEqual(load_workload(self.workbook(w), self.map), w)

    def test_invalid_rows_report_sheet_and_row(self):
        w = Workload((Inbound('A', 1, 'IN-01'), Inbound('A', 2, 'IN-01'),
                      Inbound('B', -1, 'IN-01')),
                     (Outbound('A', 3, 'OUT-01'), Outbound('Z', 4, 'OUT-01'),
                      Outbound('B', 4, 'IN-01')), ('A',))
        with self.assertRaises(WorkloadError) as cm:
            load_workload(self.workbook(w), self.map)
        errors = {(i.sheet, i.row) for i in cm.exception.issues}
        self.assertTrue({('Inbound', 3), ('Inbound', 4), ('Outbound', 3), ('Outbound', 4)} <= errors)
        self.assertIn('initial inventory and inbound', str(cm.exception))

    def test_formula_and_missing_plan(self):
        f = self.workbook(Workload((Inbound('A', 1, 'IN-01'),), (), ()))
        wb = load_workbook(f)
        wb['Inbound']['B2'] = '=1+1'
        output = io.BytesIO(); wb.save(output); output.seek(0)
        with self.assertRaises(WorkloadError) as cm: load_workload(output, self.map)
        self.assertIn('Inbound:2', str(cm.exception))
        self.assertIn('no outbound plan', str(cm.exception))

class StateTests(unittest.TestCase):
    def test_invariants(self):
        m = WarehouseMap.from_dict(MAP)
        WorldState(m, {'a'}, inventory={(1,1): 'a'}).validate()
        cases = [WorldState(m, {'a'}, inventory={(0,1): 'a'}),
                 WorldState(m, {'a'}, inventory={(1,1): 'a'}, carriers={'r': 'a'}),
                 WorldState(m, {'a'}, reservations={(1,1): 'a', (1,2): 'a'}),
                 WorldState(m, {'a'}, energy_wh={'r': -1}),
                 WorldState(m, {'a'}, inventory={(1,1): 'unknown'})]
        for state in cases:
            with self.subTest(state=state), self.assertRaises(ValueError): state.validate()

    def test_config(self):
        self.assertEqual(ScenarioConfig().seed, 42)
        with self.assertRaises(ValueError): ScenarioConfig(charge_low=.95)

if __name__ == '__main__': unittest.main()
