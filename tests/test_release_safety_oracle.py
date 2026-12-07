import unittest
from types import SimpleNamespace
from gridfleet.events import Event
from gridfleet.shared_execution import RecordedEventDetail
from scripts.safety_oracle import early_outbound_lifts_and_conversions,repeated_storage,ownership_conflicts,monitor_ownership_events,executed_fleet_histories

class ReleaseSafetyOracleTests(unittest.TestCase):
    def test_checks_lift_start_not_only_completion_or_departure(self):
        cargo=SimpleNamespace(release_time=10,departed_time=20)
        flow=SimpleNamespace(records={'cargo':cargo})
        meters={'r':SimpleNamespace(config=SimpleNamespace(lift_time=3))}
        def event(kind,at):
            return Event(at,0,0,kind,entity='r',payload=RecordedEventDetail(kind,{'cargoId':'cargo','robotId':'r'}))
        for kind in ('OUTBOUND_LIFT','CROSSDOCK_LIFT'):
            with self.subTest(kind=kind):
                violations=early_outbound_lifts_and_conversions(flow,meters,[event(kind,12)],[])
                self.assertEqual(violations,((kind,'cargo','r',12),))
                self.assertEqual(early_outbound_lifts_and_conversions(flow,meters,[event(kind,13)],[]),())
        self.assertEqual(early_outbound_lifts_and_conversions(flow,meters,[],[(9,'r','cargo',30)]),
                         (('CROSSDOCK_CONVERSION','cargo','r',9),))
        self.assertEqual(early_outbound_lifts_and_conversions(flow,meters,[],[(10,'r','cargo',30)]),())

    def test_departed_cargo_without_a_release_event_is_rejected(self):
        flow=SimpleNamespace(records={'cargo':SimpleNamespace(state='DEPARTED',release_time=10)})
        with self.assertRaisesRegex(ValueError,'lacks a verifiable outbound lift or conversion'):
            early_outbound_lifts_and_conversions(flow,{},[],[])

    def test_unverifiable_lift_is_rejected(self):
        flow=SimpleNamespace(records={});meters={}
        event=Event(12,0,0,'OUTBOUND_LIFT',entity='r')
        with self.assertRaisesRegex(ValueError,'verifiable identities'):
            early_outbound_lifts_and_conversions(flow,meters,[event],[])

    def test_repeated_storage_and_ownership_conflicts_are_detected(self):
        from gridfleet.inventory_time import PalletInterval
        intervals=(PalletInterval('a',(1,1),0,1),PalletInterval('b',(1,2),0,2),
                   PalletInterval('a',(1,1),3,4))
        self.assertEqual(repeated_storage(intervals),('a',))
        self.assertEqual(repeated_storage(intervals[:2]),())
        self.assertEqual(ownership_conflicts({'r1':'a','r2':'a'},{}),(('a',),()))
        self.assertEqual(ownership_conflicts({'r1':'a'},{'r1':'b'}),((),('r1',)))
        self.assertEqual(ownership_conflicts({'r1':'a'},{'r2':'b'}),((),()))

    def test_transient_ownership_conflict_is_seen_between_same_time_events(self):
        from gridfleet.events import EventEngine
        flow=SimpleNamespace(carriers={},busy_robots={})
        def handle(event,engine):
            if event.kind=='DUPLICATE':flow.carriers.update({'r1':'cargo','r2':'cargo'})
            else:flow.carriers.clear()
        engine=EventEngine(handle);runner=SimpleNamespace(engine=engine,clock=SimpleNamespace(flow=flow))
        violations=monitor_ownership_events(runner)
        engine.schedule(1,0,'DUPLICATE');engine.schedule(1,1,'CLEAR');engine.start();engine.step()
        self.assertEqual(violations,[(1.0,('cargo',),(),'DUPLICATE')])
        self.assertEqual(flow.carriers,{})

    def test_charging_and_task_paths_are_merged_and_gaps_are_checked(self):
        from gridfleet.motion import build_trajectory
        def build(cells,start):
            return build_trajectory(cells,cell_size=1,acceleration=.5,deceleration=.5,max_speed=2,start_time=start)
        charging=build([(0,0),(0,1)],0);task=build([(0,1),(0,2)],charging.end_time+1)
        fleet=SimpleNamespace(robots=('r',),initial_positions={'r':charging.initial},paths={'r':[task]},
                              charge_runner=SimpleNamespace(paths={'r':[charging]}))
        result=executed_fleet_histories(fleet)['r']
        self.assertEqual(result.segments,charging.segments+task.segments)
        self.assertEqual(result.position_at(task.end_time),(0.5,2.5))
        fleet.paths['r']=[build([(1,0),(1,1)],charging.end_time+1)]
        with self.assertRaisesRegex(ValueError,'discontinuous'):executed_fleet_histories(fleet)
