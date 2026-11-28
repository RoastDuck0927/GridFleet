import unittest
from gridfleet.map import WarehouseMap
from gridfleet.storage import InitialCargo, PlanningError, Stock, optimize_initial, validate_temporal

MAP = WarehouseMap.from_dict({'schemaVersion':1, 'rows':3, 'cols':6, 'cellSizeMeters':1,
    'grid':['IAXXXX','CASSSO','XXXXXX'],
    'facilities':[{'id':'in','row':0,'col':0,'type':'INBOUND'},
                  {'id':'charge','row':1,'col':0,'type':'CHARGING'},
                  {'id':'out','row':1,'col':5,'type':'OUTBOUND'}]})

class TemporalTests(unittest.TestCase):
    def test_blocking_cleared_only_by_released_outbound(self):
        stocks = (Stock('late',(1,2),10,'out'), Stock('early',(1,4),1,'out'))
        result = validate_temporal(MAP, stocks)
        self.assertTrue(result.valid)
        self.assertEqual([x.cargo_id for x in result.evidence], ['early','late'])
        self.assertEqual(result.evidence[1].path, ((1,2),(1,3),(1,4),(1,5)))
        inverted = (Stock('early',(1,2),1,'out'), Stock('late',(1,4),10,'out'))
        self.assertFalse(validate_temporal(MAP, inverted).valid)

    def test_permanent_and_equal_release(self):
        permanent = (Stock('a',(1,2),1,'out'), Stock('p',(1,4),None,None))
        self.assertFalse(validate_temporal(MAP, permanent).valid)
        simultaneous = (Stock('a',(1,2),1,'out'), Stock('z',(1,4),1,'out'))
        result = validate_temporal(MAP, simultaneous)
        self.assertTrue(result.valid)
        self.assertEqual([x.cargo_id for x in result.evidence], ['z','a'])

    def test_invalid_or_limited_are_explicit(self):
        with self.assertRaises(ValueError): validate_temporal(MAP,(Stock('x',(1,2),float('nan'),'out'),))
        result = validate_temporal(MAP,(Stock('x',(1,2),1,'out'),), max_states=1)
        self.assertFalse(result.valid); self.assertEqual(result.reason, 'search limit reached')

class InitialLayoutTests(unittest.TestCase):
    def test_optimized_deterministic_and_complete(self):
        cargos = (InitialCargo('early',1,'out'),InitialCargo('late',10,'out'))
        layout = optimize_initial(MAP,cargos,beam_width=8)
        self.assertEqual(layout, optimize_initial(MAP,cargos,beam_width=8))
        self.assertEqual({x.cargo_id for x in layout.stocks}, {'early','late'})
        self.assertTrue(validate_temporal(MAP,layout.stocks).valid)
        positions = {x.cargo_id:x.cell for x in layout.stocks}
        self.assertGreater(positions['early'][1], positions['late'][1])
        self.assertGreater(layout.explored_candidates, len(cargos))
        self.assertEqual(len(layout.evidence),2)

    def test_no_silent_drop(self):
        cargos = tuple(InitialCargo(str(i), i, 'out') for i in range(4))
        with self.assertRaises(PlanningError): optimize_initial(MAP,cargos)

if __name__ == '__main__': unittest.main()

class DynamicStorageTests(unittest.TestCase):
    def test_projected_inventory_blocks_access(self):
        from gridfleet.storage import allocate_storage
        # Earliest release cannot be blocked by the projected later cargo.
        prior = (Stock('late',(1,3),10,'out'),)
        allocation = allocate_storage(MAP, InitialCargo('early',1,'out'), 'in', prior, batch_size=1)
        # Inbound and outbound access are simultaneously considered.
        self.assertIsNone(allocation.cell)
        self.assertIn('no candidate', allocation.reason)

    def test_finds_and_validates_empty_map(self):
        from gridfleet.storage import allocate_storage
        result = allocate_storage(MAP, InitialCargo('a', 5, 'out'), 'in', ())
        self.assertIsNotNone(result.cell)
        self.assertEqual(result.inbound_path[0], (0,0))
        self.assertEqual(result.inbound_path[-1], result.cell)
        self.assertEqual(result.evidence[0].cargo_id, 'a')
