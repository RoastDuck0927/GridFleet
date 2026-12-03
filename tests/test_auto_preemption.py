"""Real automatic preemption respects task priority and physical boundaries."""
import unittest

from gridfleet.config import ScenarioConfig
from gridfleet.fleet_mixed_concurrent import FleetMixedConcurrentDispatcher
from gridfleet.initialize import initialize
from gridfleet.motion import Trajectory
from gridfleet.priority import PriorityWeights
from gridfleet.scenario import AlgorithmSettings,Scenario
from gridfleet.workload import Inbound,Outbound,Workload
from test_continuous_oracle import analytic_collision
from test_fleet_motion import independent_loaded_pallet_collision
from test_fleet_mixed import MAP

WEIGHTS=PriorityWeights(type=0,wait=0,queue=1,storage=0,unblock=0)

class AutomaticPreemptionTests(unittest.TestCase):
    def make(self,*,robots=1,arrival=1,release=0,min_wait=0,min_gain=100):
        initial=("a","c") if robots==2 else ("a",)
        outgoing=[Outbound("a",0,"out2")]
        if robots==2:outgoing.append(Outbound("c",0,"out1"))
        outgoing.append(Outbound("b",release,"out1"))
        work=Workload((Inbound("b",arrival,"in1"),),tuple(outgoing),initial)
        config=ScenarioConfig(robot_count=robots,seed=1,preempt_min_wait=min_wait,preempt_min_gain=min_gain)
        world=initialize(Scenario.create(MAP,work,config,AlgorithmSettings(priority_weights=WEIGHTS)))
        return world,FleetMixedConcurrentDispatcher(world)

    def test_real_two_vehicle_high_priority_preempts_only_at_safe_stop(self):
        world,fleet=self.make(robots=2);self.assertEqual(fleet.run(),"COMPLETED")
        self.assertEqual(len(fleet.auto_preemptions),1)
        requested,robot,old,new=fleet.auto_preemptions[0]
        self.assertEqual((requested,new),(1,"b"))
        stopped,stopped_robot,stopped_cargo=fleet.cancelled_claims[0]
        self.assertEqual((stopped_robot,stopped_cargo),(robot,old))
        self.assertGreater(stopped,requested)
        histories={r:Trajectory(tuple(s for p in fleet.paths[r] for s in p.segments),fleet.initial_positions[r],0) for r in fleet.robots}
        self.assertAlmostEqual(histories[robot].velocity_at(stopped),0)
        self.assertFalse(analytic_collision(histories[fleet.robots[0]],histories[fleet.robots[1]],.475,.475))
        loaded=[(cid,r,pickup,end) for cid,r,_,_,pickup,end in fleet.inbound_intervals+fleet.task_intervals]
        loaded.extend((cid,r,at,end) for at,r,cid,end in fleet.crossdock_conversions)
        for cid,r,start,end in loaded:
            for pallet in world.inventory_timeline.intervals:
                if pallet.cargo_id!=cid:
                    self.assertFalse(independent_loaded_pallet_collision(histories[r],pallet.cell,max(start,pallet.start),min(end,pallet.end)))
        self.assertTrue(all(c.departed_time>=c.release_time for c in world.flow.records.values()))
        self.assertTrue(all(m.battery.remaining_wh>=m.config.energy_reserve*m.battery.capacity_wh for m in world.clock.meters.values()))
        world.flow.validate()

    def test_inbound_preemption_never_bypasses_release_time(self):
        world,fleet=self.make(release=40)
        self.assertEqual(fleet.run(),"COMPLETED");self.assertTrue(fleet.auto_preemptions)
        self.assertGreaterEqual(world.flow.records["b"].departed_time,40)
        self.assertIsNotNone(world.flow.records["b"].stored_at)
        world.flow.validate()

    def test_higher_priority_outbound_cancels_empty_inbound_claim(self):
        work=Workload((Inbound("b",0,"in1"),),(Outbound("a",1,"out2"),Outbound("b",100,"out1")),("a",))
        config=ScenarioConfig(robot_count=1,seed=1,preempt_min_wait=0,preempt_min_gain=100)
        weights=PriorityWeights(type=1,wait=0,queue=0,storage=0,unblock=0)
        world=initialize(Scenario.create(MAP,work,config,AlgorithmSettings(priority_weights=weights)))
        fleet=FleetMixedConcurrentDispatcher(world);observed=[]
        def capture(clock,at,runner):
            if fleet.cancelled_inbound_claims:
                cargo=clock.flow.records["b"]
                observed.append((cargo.state,cargo.reserved_cell,dict(clock.flow.carriers)))
        fleet.runner.add_after_batch(capture)
        self.assertEqual(fleet.run(),"COMPLETED")
        self.assertEqual(fleet.auto_preemptions[0][2:],("b","a"))
        stopped,robot,cargo=fleet.cancelled_inbound_claims[0]
        self.assertEqual((robot,cargo),("R-0001","b"));self.assertGreater(stopped,1)
        self.assertIn(("AT_INBOUND",None,{}),observed)
        self.assertGreaterEqual(world.flow.records["a"].departed_time,1)
        self.assertGreaterEqual(world.flow.records["b"].departed_time,100)
        world.flow.validate()

    def test_lift_loaded_and_drop_are_not_cancelled(self):
        for arrival,expected in ((10,"LIFT"),(12,"LOADED_MOVE"),(20,"DROP")):
            with self.subTest(arrival=arrival):
                world,fleet=self.make(arrival=arrival);observed=[]
                def capture(clock,at,runner):
                    if at==arrival:observed.append(clock.meters["R-0001"].state)
                fleet.runner.add_after_batch(capture)
                self.assertEqual(fleet.run(),"COMPLETED")
                self.assertIn(expected,observed);self.assertFalse(fleet.auto_preemptions)
                self.assertFalse(fleet.cancelled_claims);world.flow.validate()

    def test_failed_safe_cancellation_keeps_original_claim_and_completes(self):
        from unittest.mock import patch
        from gridfleet.reservations import ReservationConflict
        world,fleet=self.make()
        with patch.object(fleet.tx,"cancel_outbound_claim",side_effect=ReservationConflict("injected conflict")):
            self.assertEqual(fleet.run(),"COMPLETED")
        self.assertEqual(len(fleet.auto_preemptions),1)
        self.assertFalse(fleet.cancelled_claims)
        self.assertEqual({c.state for c in world.flow.records.values()},{"DEPARTED"})
        self.assertTrue(all(c.departed_time>=c.release_time for c in world.flow.records.values()))
        world.flow.validate()

    def test_minimum_wait_and_gain_prevent_unnecessary_preemption(self):
        for options in ({"min_wait":300},{"min_gain":1001}):
            with self.subTest(options=options):
                world,fleet=self.make(**options)
                self.assertEqual(fleet.run(),"COMPLETED")
                self.assertFalse(fleet.auto_preemptions);world.flow.validate()

    def test_age_order_and_minimum_gain(self):
        compare=FleetMixedConcurrentDispatcher._preemption_outranks
        self.assertTrue(compare(301,0,"new",299,10000,"old",500))
        self.assertFalse(compare(299,10000,"new",301,0,"old",500))
        self.assertTrue(compare(400,0,"new",350,10000,"old",500))
        self.assertFalse(compare(350,10000,"new",400,0,"old",500))
        self.assertTrue(compare(10,1500,"new",10,1000,"old",500))
        self.assertFalse(compare(10,1499,"new",10,1000,"old",500))

    def test_invalid_preemption_parameters_are_rejected(self):
        for options in ({"preempt_min_wait":-1},{"preempt_min_wait":float("nan")},
                        {"preempt_cooldown":-1},{"preempt_min_gain":0},{"preempt_min_gain":True},
                        {"preempt_min_gain":10001}):
            with self.subTest(options=options):
                with self.assertRaises(ValueError):ScenarioConfig(**options)
