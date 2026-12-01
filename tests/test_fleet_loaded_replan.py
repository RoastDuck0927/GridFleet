"""End-to-end carried route requests on the real fleet clock."""
import unittest
from contextlib import nullcontext
from unittest.mock import patch
from gridfleet.config import ScenarioConfig
from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
from gridfleet.fleet_mixed_concurrent import FleetMixedConcurrentDispatcher
from gridfleet.initialize import initialize
from gridfleet.motion import Trajectory
from gridfleet.scenario import Scenario
from gridfleet.workload import Inbound,Outbound,Workload
from test_continuous_oracle import analytic_collision
from test_fleet_motion import independent_loaded_pallet_collision
from test_fleet_mixed import MAP

class FleetLoadedReplanTests(unittest.TestCase):
    def run_case(self,inbound=False,at_lift=False,fail_guard=False):
        work=(Workload((Inbound("a",0,"in1"),),(Outbound("a",1000,"out1"),),()) if inbound else
              Workload((),(Outbound("a",0,"out1"),Outbound("b",0,"out2")),("a","b")))
        world=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=2,seed=1)))
        fleet=FleetMixedConcurrentDispatcher(world) if inbound else FleetInitialConcurrentDispatcher(world)
        seen={};actual_guard=fleet._refresh_idle_energy
        def observe(current,at,shared):
            if seen:return
            if at_lift:
                for robot,cid in sorted(current.flow.busy_robots.items()):
                    cargo=current.flow.records[cid];plan=current.table.get(robot)
                    stop=cargo.pending_inbound_until if inbound else cargo.pending_outbound_until
                    if stop is None:continue
                    blocked={(0,1)} if inbound else {(3,6)}
                    seen.update(robot=robot,cid=cid,stop=stop,version=plan.version,blocked=blocked)
                    def request(world,when,runner):
                        self.assertEqual(world.flow.busy_robots[robot],cid)
                        fleet.request_carried_replan(robot,when,extra_blocked=blocked)
                        with self.assertRaisesRegex(ValueError,"invalid loaded wait request"):
                            fleet.request_carried_wait(robot,when,1)
                    shared.schedule_action(at+.1,20,request);return
            else:
                for robot,cid in sorted(current.flow.carriers.items()):
                    member=shared.members.get(robot);plan=current.table.get(robot)
                    if member is None or not getattr(member,"loaded",False) or len(plan.trajectory.segments)<2:continue
                    segment=plan.trajectory.segments[0]
                    seen.update(robot=robot,cid=cid,stop=segment.end_time,version=plan.version,blocked=set())
                    def request(world,when,runner):
                        self.assertGreater(abs(world.table.get(robot).trajectory.velocity_at(when)),0)
                        fleet.request_carried_replan(robot,when)
                    shared.schedule_action(segment.start_time+.1,20,request);return
        def guard(current,at,shared):
            if fail_guard and seen and not seen.get("guard") and at==seen["stop"] and current.table.get(seen["robot"]).version>seen["version"]:
                seen["guard"]=True;raise ValueError("injected idle energy protection failure")
            return actual_guard(current,at,shared)
        fleet.runner.add_after_batch(observe)
        with patch.object(fleet,"_refresh_idle_energy",side_effect=guard) if fail_guard else nullcontext():
            self.assertEqual(fleet.run(),"COMPLETED")
        self.assertTrue(seen);robot=seen["robot"]
        if fail_guard:
            self.assertTrue(seen.get("guard"));self.assertEqual(fleet.loaded_replans,[])
            self.assertEqual(len(fleet.loaded_replan_rejections),1)
            self.assertIn("injected idle energy protection failure",fleet.loaded_replan_rejections[0][2])
        else:
            self.assertEqual(len(fleet.loaded_replans),1);at,r,version=fleet.loaded_replans[0]
            self.assertEqual((at,r),(seen["stop"],robot));self.assertGreater(version,seen["version"])
            new=next(path for path in fleet.paths[robot] if path.start_time==at)
            self.assertFalse(any(segment.start_time<at for segment in new.segments))
            intervals=fleet.inbound_intervals if inbound else fleet.task_intervals
            self.assertTrue(any(entry[0]==seen["cid"] and entry[1]==robot and entry[-1]==new.end_time for entry in intervals))
            if seen["blocked"]:
                from gridfleet.occupancy import coverage
                occupied=coverage(new,MAP.rows,MAP.cols,cell_size=1,half_row=.475,half_col=.475,time_buffer=.01)
                self.assertTrue(all(item.cell not in seen["blocked"] for item in occupied if item.end>at+.01))
        self.assertEqual(fleet.loaded_replan_pending,{})
        histories={r:Trajectory(tuple(s for p in fleet.paths[r] for s in p.segments),fleet.initial_positions[r],0) for r in fleet.robots}
        self.assertFalse(analytic_collision(histories[fleet.robots[0]],histories[fleet.robots[1]],.475,.475))
        if inbound:
            loaded=[(cid,r,pickup,end) for cid,r,_,_,pickup,end in fleet.inbound_intervals+fleet.task_intervals]
            loaded.extend((cid,r,at,end) for at,r,cid,end in fleet.crossdock_conversions)
            for cid,r,start,end in loaded:
                for pallet in world.inventory_timeline.intervals:
                    if pallet.cargo_id!=cid:self.assertFalse(independent_loaded_pallet_collision(histories[r],pallet.cell,max(start,pallet.start),min(end,pallet.end)))
        self.assertTrue(all(c.state=="DEPARTED" and c.departed_time>=c.release_time for c in world.flow.records.values()))
        self.assertTrue(all(m.battery.remaining_wh>=m.config.energy_reserve*m.battery.capacity_wh for m in world.clock.meters.values()))
        world.flow.validate()
    def test_outbound_motion_replans_at_next_stop(self):self.run_case()
    def test_outbound_lift_finishes_before_real_detour(self):self.run_case(at_lift=True)
    def test_inbound_motion_replans_at_next_stop(self):self.run_case(inbound=True)
    def test_inbound_lift_finishes_before_real_detour(self):self.run_case(inbound=True,at_lift=True)
    def test_failed_other_robot_energy_guard_restores_original_route(self):self.run_case(fail_guard=True)

    def test_replan_request_precedes_queued_crossdock_conversion_at_same_stop(self):
        work=Workload((Inbound("a",0,"in1"),),(Outbound("a",12,"out1"),),())
        initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=2,seed=1)))
        fleet=FleetMixedConcurrentDispatcher(initial);seen={}
        def request(world,at,shared):
            cargo=world.flow.records["a"];robot=cargo.robot;self.assertEqual(cargo.state,"CARRIED_INBOUND")
            self.assertIn(robot,fleet.conversion_pending)
            seen.update(robot=robot,slot=cargo.reserved_cell,stop=fleet.conversion_pending[robot][1])
            fleet.request_carried_replan(robot,at)
        def observe(world,at,shared):
            if not seen or at!=seen["stop"]:return
            cargo=world.flow.records["a"];self.assertEqual(cargo.state,"CARRIED_INBOUND")
            self.assertEqual(cargo.robot,seen["robot"]);self.assertEqual(world.flow.reservations[seen["slot"]],"a")
            self.assertEqual(len(fleet.loaded_replans),1);self.assertEqual(fleet.crossdock_conversions,[])
            seen["observed"]=True
        fleet.runner.schedule_action(13,20,request);fleet.runner.add_after_batch(observe)
        self.assertEqual(fleet.run(),"COMPLETED");self.assertTrue(seen.get("observed"))
        self.assertEqual(len(fleet.crossdock_conversions),1);self.assertGreater(fleet.crossdock_conversions[0][0],seen["stop"])
        self.assertIsNone(initial.flow.records["a"].stored_at);self.assertGreaterEqual(initial.flow.records["a"].departed_time,12)
        histories=[Trajectory(tuple(s for p in fleet.paths[r] for s in p.segments),fleet.initial_positions[r],0) for r in fleet.robots]
        self.assertFalse(analytic_collision(histories[0],histories[1],.475,.475));initial.flow.validate()

    def test_replan_after_crossdock_updates_real_loaded_interval(self):
        work=Workload((Inbound("a",0,"in1"),),(Outbound("a",12,"out2"),),())
        initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=2,seed=1)))
        fleet=FleetMixedConcurrentDispatcher(initial);seen={}
        def observe(world,at,shared):
            if seen or not fleet.crossdock_conversions:return
            _,robot,cid,old_end=fleet.crossdock_conversions[-1];plan=world.table.get(robot)
            if len(plan.trajectory.segments)<2:return
            segment=plan.trajectory.segments[0];seen.update(robot=robot,cid=cid,stop=segment.end_time,old_end=old_end)
            shared.schedule_action(segment.start_time+.1,20,lambda current,when,runner:fleet.request_carried_replan(robot,when))
        fleet.runner.add_after_batch(observe);self.assertEqual(fleet.run(),"COMPLETED")
        self.assertEqual(len(fleet.loaded_replans),1);self.assertEqual(fleet.loaded_replans[0][0],seen["stop"])
        new=next(path for path in fleet.paths[seen["robot"]] if path.start_time==seen["stop"])
        self.assertNotEqual(new.end_time,seen["old_end"])
        self.assertEqual(fleet.crossdock_conversions[0][-1],new.end_time)
        self.assertIsNone(initial.flow.records["a"].stored_at);self.assertGreaterEqual(initial.flow.records["a"].departed_time,12)
        histories=[Trajectory(tuple(s for p in fleet.paths[r] for s in p.segments),fleet.initial_positions[r],0) for r in fleet.robots]
        self.assertFalse(analytic_collision(histories[0],histories[1],.475,.475));initial.flow.validate()

    def test_wait_after_crossdock_updates_real_loaded_interval(self):
        work=Workload((Inbound("a",0,"in1"),),(Outbound("a",12,"out2"),),())
        initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=2,seed=1)))
        fleet=FleetMixedConcurrentDispatcher(initial);seen={}
        def observe(world,at,shared):
            if seen or not fleet.crossdock_conversions:return
            _,robot,cid,old_end=fleet.crossdock_conversions[-1];plan=world.table.get(robot)
            if len(plan.trajectory.segments)<2:return
            segment=plan.trajectory.segments[0];seen.update(robot=robot,cid=cid,stop=segment.end_time,old_end=old_end)
            shared.schedule_action(segment.start_time+.1,20,lambda current,when,runner:fleet.request_carried_wait(robot,when,3))
        fleet.runner.add_after_batch(observe);self.assertEqual(fleet.run(),"COMPLETED")
        self.assertEqual(fleet.loaded_waits,[(seen["stop"],seen["robot"],3)])
        new=next(path for path in fleet.paths[seen["robot"]] if path.start_time==seen["stop"])
        self.assertGreater(new.end_time,seen["old_end"])
        self.assertEqual(fleet.crossdock_conversions[0][-1],new.end_time)
        self.assertIsNone(initial.flow.records["a"].stored_at);self.assertGreaterEqual(initial.flow.records["a"].departed_time,12)
        histories=[Trajectory(tuple(s for p in fleet.paths[r] for s in p.segments),fleet.initial_positions[r],0) for r in fleet.robots]
        self.assertFalse(analytic_collision(histories[0],histories[1],.475,.475));initial.flow.validate()

    def test_inbound_waits_update_loaded_interval(self):
        from test_fleet_mixed import MixedInboundPreemptionTests
        helper=MixedInboundPreemptionTests()
        for phase in ("lift","destination"):
            with self.subTest(phase=phase):
                fleet,seen=helper.run_case(phase)
                if phase=="lift":
                    path=next(path for path in fleet.paths[seen["robot"]] if path.start_time==seen["stop"])
                    expected=path.end_time
                else:expected=seen["stop"]+3
                self.assertEqual(fleet.inbound_intervals[0][-1],expected)
