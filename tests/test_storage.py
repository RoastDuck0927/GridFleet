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

class CandidateExpansionTests(unittest.TestCase):
    def test_ranked_search_continues_into_later_batch(self):
        from gridfleet.storage import allocate_storage
        data={'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,
              'grid':['IASSAXO','SSASASS','ASSSSAA','SSSSAXS','CXSSSAS'],
              'facilities':[{'id':'i','row':0,'col':0,'type':'INBOUND'},
                            {'id':'o','row':0,'col':6,'type':'OUTBOUND'},
                            {'id':'c','row':4,'col':0,'type':'CHARGING'}]}
        m=WarehouseMap.from_dict(data)
        prior=(Stock('0',(1,3),10,'o'),Stock('1',(4,2),11,'o'),
               Stock('2',(2,2),9,'o'),Stock('3',(3,0),5,'o'),Stock('4',(4,6),2,'o'))
        result=allocate_storage(m,InitialCargo('new',6,'o'),'i',prior,batch_size=1)
        self.assertEqual(result.cell,(1,5)); self.assertEqual(result.checked,2)
        self.assertTrue(validate_temporal(m,prior+(Stock('new',result.cell,6,'o'),)).valid)

class ScoringTests(unittest.TestCase):
    def test_weights_and_traffic_change_choice_and_are_reported(self):
        from gridfleet.storage import InitialWeights
        weights = InitialWeights(outbound=0, depth=0, blocking=0, traffic=1)
        layout = optimize_initial(MAP, (InitialCargo('x',1,'out'),), weights=weights,
                                  traffic_cost={(1,2):1, (1,3):.5, (1,4):0})
        self.assertEqual(layout.stocks[0].cell,(1,4))
        self.assertEqual(layout.score,0)
        self.assertEqual(dict(layout.score_breakdown)['traffic'],0)
        with self.assertRaises(ValueError): InitialWeights(outbound=0,depth=0,blocking=0,traffic=0)

class TwentyCandidateTests(unittest.TestCase):
    def test_searches_past_first_twenty_rejected_candidates(self):
        from gridfleet.storage import allocate_storage, DynamicWeights
        data={'schemaVersion':1,'rows':3,'cols':27,'cellSizeMeters':1,
              'grid':['IC'+'X'*25, 'A'+'S'*25+'X', 'O'+'X'*23+'S'+'XX'],
              'facilities':[{'id':'i','row':0,'col':0,'type':'INBOUND'},
                            {'id':'c','row':0,'col':1,'type':'CHARGING'},
                            {'id':'o','row':2,'col':0,'type':'OUTBOUND'}]}
        m=WarehouseMap.from_dict(data)
        prior=(Stock('earlier',(1,25),1,'o'),)
        result=allocate_storage(m,InitialCargo('new',10,'o'),'i',prior,batch_size=20,
            weights=DynamicWeights(inbound=.45,outbound=.55,depth=0,blocking=0,traffic=0))
        self.assertEqual(result.cell,(2,24))
        self.assertGreater(result.checked,20)
        self.assertTrue(validate_temporal(m,prior+(Stock('new',result.cell,10,'o'),)).valid)

class ProtectedTransitTests(unittest.TestCase):
    def test_new_drop_preserves_route_to_existing_reservation(self):
        from gridfleet.storage import allocate_storage, ProtectedInbound
        data={'schemaVersion':1,'rows':3,'cols':27,'cellSizeMeters':1,
              'grid':['IC'+'X'*25,'A'+'S'*25+'X','O'+'X'*23+'S'+'XX'],
              'facilities':[{'id':'i','row':0,'col':0,'type':'INBOUND'},
                            {'id':'c','row':0,'col':1,'type':'CHARGING'},
                            {'id':'o','row':2,'col':0,'type':'OUTBOUND'}]}
        m=WarehouseMap.from_dict(data)
        projected=(Stock('prior',(1,25),10,'o'),)
        unprotected=allocate_storage(m,InitialCargo('new',1,'o'),'i',projected)
        protected=allocate_storage(m,InitialCargo('new',1,'o'),'i',projected,
                  protected_inbounds=(ProtectedInbound('prior','i',(1,25)),))
        self.assertEqual(unprotected.cell,(1,1))
        self.assertEqual(protected.cell,(2,24))
        self.assertGreater(protected.checked,20)

class DynamicScoringTests(unittest.TestCase):
    def test_configured_traffic_cost_is_used_and_explained(self):
        from gridfleet.storage import allocate_storage, DynamicWeights
        weights=DynamicWeights(inbound=0,outbound=0,depth=0,blocking=0,traffic=1)
        result=allocate_storage(MAP,InitialCargo('x',3,'out'),'in',(),weights=weights,
                                traffic_cost={(1,2):1,(1,3):.5,(1,4):0})
        self.assertEqual(result.cell,(1,4));self.assertEqual(result.score,0)
        self.assertEqual(dict(result.score_breakdown)['traffic'],0)
        with self.assertRaises(ValueError): DynamicWeights(inbound=0,outbound=0,depth=0,blocking=0,traffic=0)

class SearchProgressTests(unittest.TestCase):
    def test_progress_reflects_real_completed_search(self):
        events=[];cargos=(InitialCargo('early',1,'out'),InitialCargo('late',10,'out'))
        result=optimize_initial(MAP,cargos,progress=events.append)
        self.assertEqual([e.completed for e in events],[1,2])
        self.assertEqual(events[-1].total,2)
        self.assertEqual(events[-1].examined_candidates,result.explored_candidates)
        self.assertAlmostEqual(events[-1].best_score,result.score)
        with self.assertRaises(ValueError):optimize_initial(MAP,cargos,progress='not callable')

class CarriedRetargetCandidateTests(unittest.TestCase):
    def test_search_uses_actual_origin_and_excludes_previous_slot(self):
        from gridfleet.storage import allocate_storage
        result=allocate_storage(MAP,InitialCargo('a',10,'out'),'in',(),origin=(1,3),excluded_cells=frozenset({(1,3)}))
        self.assertIsNotNone(result.cell);self.assertNotEqual(result.cell,(1,3))
        self.assertEqual(result.inbound_path[0],(1,3));self.assertEqual(result.inbound_path[-1],result.cell)
        self.assertTrue(validate_temporal(MAP,(Stock('a',result.cell,10,'out'),)).valid)
    def test_invalid_origin_and_exclusion_are_rejected(self):
        from gridfleet.storage import allocate_storage
        for kwargs in ({'origin':(9,9)},{'origin':(1,0)},{'excluded_cells':{(0,0)}}):
            with self.assertRaises(ValueError):allocate_storage(MAP,InitialCargo('a',10,'out'),'in',(),**kwargs)

class MultipleOutboundTemporalTests(unittest.TestCase):
    def test_each_cargo_must_reach_its_own_outbound_at_release(self):
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':3,'cols':6,'cellSizeMeters':1,
            'grid':['XICXXX','OSSSSO','XXXXXX'],
            'facilities':[{'id':'in','row':0,'col':1,'type':'INBOUND'},
                          {'id':'left','row':1,'col':0,'type':'OUTBOUND'},
                          {'id':'right','row':1,'col':5,'type':'OUTBOUND'},
                          {'id':'charge','row':0,'col':2,'type':'CHARGING'}]})
        blocked=(Stock('early',(1,2),1,'right'),Stock('late',(1,3),10,'left'))
        result=validate_temporal(warehouse,blocked)
        self.assertFalse(result.valid)
        valid=(Stock('early',(1,2),1,'left'),Stock('late',(1,3),10,'right'))
        result=validate_temporal(warehouse,valid)
        self.assertTrue(result.valid)
        self.assertEqual([(item.cargo_id,item.path[-1]) for item in result.evidence],[('early',(1,0)),('late',(1,5))])
