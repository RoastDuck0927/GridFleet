import unittest

from gridfleet.config import ScenarioConfig
from gridfleet.fleet_mixed_concurrent import FleetMixedConcurrentDispatcher
from gridfleet.initialize import initialize
from gridfleet.map import WarehouseMap
from gridfleet.motion import Trajectory
from gridfleet.priority import PriorityWeights
from gridfleet.scenario import AlgorithmSettings,Scenario
from gridfleet.workload import Inbound,Outbound,Workload
from test_continuous_oracle import analytic_collision

MAP=WarehouseMap.from_dict({'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,
    'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','IAACAAO'],
    'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},
                  {'id':'in2','row':4,'col':0,'type':'INBOUND'},
                  {'id':'out1','row':0,'col':6,'type':'OUTBOUND'},
                  {'id':'out2','row':4,'col':6,'type':'OUTBOUND'},
                  {'id':'ch','row':4,'col':3,'type':'CHARGING'}]})

class AutomaticMixedFleetTests(unittest.TestCase):
    def make(self,robots=2,weights=None,arrival=0):
        work=Workload((Inbound('new',arrival,'in1'),),(Outbound('initial',0,'out1'),Outbound('new',200,'out2')),('initial',))
        algorithms=AlgorithmSettings() if weights is None else AlgorithmSettings(priority_weights=weights)
        initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=robots,seed=1),algorithms))
        return initial,FleetMixedConcurrentDispatcher(initial)
    def test_real_two_vehicle_mixed_run_completes_without_collision(self):
        initial,runner=self.make();self.assertEqual(runner.run(),'COMPLETED')
        self.assertTrue(all(c.state=='DEPARTED' for c in initial.flow.records.values()))
        self.assertGreaterEqual(initial.flow.records['new'].departed_time,200)
        self.assertGreaterEqual(initial.flow.records['new'].stored_at,0)
        self.assertEqual(len(runner.inbound_assignments),1)
        stored=next(item for item in initial.inventory_timeline.intervals if item.cargo_id=='new')
        self.assertEqual(runner.inbound_assignments[0][3],stored.cell);self.assertEqual(stored.start,initial.flow.records['new'].stored_at)
        histories=[Trajectory(tuple(s for path in runner.paths[r] for s in path.segments),runner.initial_positions[r],0) for r in runner.robots]
        self.assertFalse(analytic_collision(histories[0],histories[1],.475,.475))
        self.assertTrue(all(m.battery.remaining_wh>=25 for m in initial.clock.meters.values()))
        self.assertEqual(initial.flow.inbound_claims,{});self.assertEqual(initial.flow.carriers,{})
    def test_inbound_and_outbound_share_configured_priority_batch(self):
        cases=((PriorityWeights(type=0,wait=0,queue=0,storage=1,unblock=0),'inbound'),
               (PriorityWeights(type=1,wait=0,queue=0,storage=0,unblock=0),'outbound'))
        for weights,expected in cases:
            with self.subTest(expected=expected):
                initial,runner=self.make(robots=1,weights=weights)
                runner.runner.start();runner.runner.step()
                self.assertEqual(bool(runner.inbound_assignments),expected=='inbound')
                self.assertEqual(bool(runner.assignments),expected=='outbound')
                self.assertEqual(runner.run(),'COMPLETED')
    def test_future_arrival_is_not_processed_early(self):
        initial,runner=self.make(robots=1,arrival=10);self.assertEqual(runner.run(),'COMPLETED')
        arrival=[event for event in runner.workload_events.events if event[1:] == ('ARRIVE','new')]
        self.assertEqual(arrival,[(10,'ARRIVE','new')]);self.assertGreaterEqual(runner.inbound_assignments[0][0],10)
    def test_no_legal_storage_rejects_head_and_preserves_denominator(self):
        from gridfleet.metrics import cargo_report
        from test_fleet_motion import MAP as ONE_SLOT
        work=Workload((Inbound('new',0,'in'),),(Outbound('initial',100,'out'),Outbound('new',200,'out')),('initial',))
        initial=initialize(Scenario.create(ONE_SLOT,work,ScenarioConfig(robot_count=1,seed=1)))
        runner=FleetMixedConcurrentDispatcher(initial);self.assertEqual(runner.run(),'COMPLETED')
        self.assertEqual(initial.flow.records['new'].state,'REJECTED')
        report=cargo_report(initial.flow)
        self.assertEqual((report.planned_outbound,report.completed_outbound,report.failed_outbound),(2,1,1))
    def test_traffic_unavailability_alone_does_not_reject_head(self):
        work=Workload((Inbound('new',0,'in1'),),(Outbound('new',200,'out1'),),())
        initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=2,seed=1)))
        runner=FleetMixedConcurrentDispatcher(initial);initial.flow.arrive('new',0);initial.flow.admit('in1',0)
        self.assertIsNotNone(initial.flow._allocation(initial.flow.records['new']).cell)
        self.assertFalse(runner._on_no_task_edges(initial.clock,0,runner.runner))
        self.assertEqual(initial.flow.records['new'].state,'AT_INBOUND')

    def test_two_arrivals_at_one_port_obey_fifo(self):
        work=Workload((Inbound("a",0,"in1"),Inbound("b",0,"in1")),
                      (Outbound("a",200,"out1"),Outbound("b",201,"out2")),())
        initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=1,seed=1)))
        runner=FleetMixedConcurrentDispatcher(initial);self.assertEqual(runner.run(),"COMPLETED")
        self.assertEqual([entry[2] for entry in runner.inbound_assignments],["a","b"])
        admits=[event for event in runner.workload_events.events if event[1]=="ADMIT"]
        self.assertEqual([entry[2] for entry in admits],["a","b"])
        self.assertEqual({x.state for x in initial.flow.records.values()},{"DEPARTED"})

    def test_released_inbound_reports_unsupported_crossdock_without_false_rejection(self):
        work=Workload((Inbound("a",0,"in1"),),(Outbound("a",0,"out1"),),())
        initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=1,seed=1)))
        runner=FleetMixedConcurrentDispatcher(initial);self.assertEqual(runner.run(),"STALLED")
        self.assertIn("cross-dock is not implemented",runner.runner.engine.failure)
        self.assertEqual(initial.flow.records["a"].state,"AT_INBOUND")
