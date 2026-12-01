"""Real loaded route replanning at a full stop."""
import unittest
from unittest.mock import patch
from gridfleet.config import ScenarioConfig
from gridfleet.energy import Battery,EnergyMeter
from gridfleet.flow import CargoFlow
from gridfleet.inventory_time import InventoryTimeline,PalletInterval
from gridfleet.motion import Trajectory,build_trajectory
from gridfleet.motion_execution import MotionExecution
from gridfleet.operation_execution import OperationExecution
from gridfleet.reservations import ReservationTable
from gridfleet.storage import Stock,validate_temporal
from gridfleet.workload import Outbound,Workload
from gridfleet.world_clock import WorldClock
from gridfleet.world_transactions import WorldTransactions
from test_fleet_mixed import MAP

class LoadedReplanningTests(unittest.TestCase):
    def prepare(self,with_blocker=False,blocker_cell=(0,3)):
        config=ScenarioConfig(robot_count=1);stocks=(Stock("a",(1,1),0,"out1"),)
        flow=CargoFlow(MAP,Workload((),(Outbound("a",0,"out1"),),("a",)),stocks,validate_temporal(MAP,stocks))
        timeline=InventoryTimeline(MAP);timeline.add(PalletInterval("a",(1,1),0))
        table=ReservationTable(5,7,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        def build(path,start):return build_trajectory(path,cell_size=1,acceleration=.5,deceleration=.5,max_speed=2,direction_change_time=1,start_time=start)
        table.commit("r",build([(1,1)],0));meter=EnergyMeter(Battery(500,500),config,robot_id="r")
        meters={"r":meter}
        if with_blocker:
            table.commit("other",build([blocker_cell],0));meters["other"]=EnergyMeter(Battery(500,500),config,robot_id="other")
        world=WorldClock(flow,table,meters,timeline);tx=WorldTransactions(world)
        move=build([(1,1),(1,2),(1,3),(1,4),(1,5),(1,6),(0,6)],2)
        old=tx.begin_outbound_lift("a","r",0,trajectory=Trajectory(move.segments,move.initial,0),to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        world.advance(0,2,minimums={r:30 for r in meters});tx.complete_outbound_lift("a","r",2,expected_version=old.version,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        meter.transition("IDLE",2)
        return world,tx,old
    def test_replan_avoids_blocked_cell_and_delivers_same_cargo(self):
        world,tx,old=self.prepare();before=world.meters["r"].battery.remaining_wh
        plan=tx.replan_carried_at_stop("r",2,to_charger_wh=5,waiting_wh=0,charger_reachable=True,extra_blocked={(1,3)})
        self.assertGreater(plan.version,old.version);self.assertEqual(world.flow.carriers,{"r":"a"})
        self.assertTrue(all(x.cell!=(1,3) for x in plan.intervals if x.end>2.01))
        self.assertEqual(plan.trajectory.position_at(2),old.trajectory.position_at(2))
        self.assertEqual(plan.trajectory.position_at(plan.trajectory.end_time),(0.5,6.5))
        MotionExecution(world,"r",minimums={"r":30}).run()
        tx.begin_delivery_drop("a","r",world.flow.time,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        OperationExecution(tx,"a","r",minimums={"r":30},to_charger_wh=5,waiting_wh=0,charger_reachable=True).run()
        self.assertEqual(world.flow.records["a"].state,"AT_OUTBOUND");self.assertLess(world.meters["r"].battery.remaining_wh,before)
        world.flow.validate()
    def test_unsafe_or_unreachable_replan_keeps_original_plan(self):
        world,tx,old=self.prepare()
        for blocked,reachable in (({(0,6)},True),(set(),False)):
            with self.subTest(blocked=blocked,reachable=reachable):
                with self.assertRaises(ValueError):tx.replan_carried_at_stop("r",2,to_charger_wh=5,waiting_wh=0,charger_reachable=reachable,extra_blocked=blocked)
                self.assertIs(world.table.get("r"),old);self.assertEqual(world.flow.carriers,{"r":"a"})
    def test_replanned_loaded_path_is_safe_with_other_real_vehicle(self):
        from test_continuous_oracle import analytic_collision
        world,tx,old=self.prepare(with_blocker=True,blocker_cell=(3,5))
        plan=tx.replan_carried_at_stop("r",2,to_charger_wh=5,waiting_wh=0,charger_reachable=True,extra_blocked={(1,3)})
        self.assertFalse(analytic_collision(plan.trajectory,world.table.get("other").trajectory,.475,.475))
        MotionExecution(world,"r",minimums={"r":30,"other":30}).run()
        self.assertEqual(world.table.get("r").trajectory.position_at(world.flow.time),(0.5,6.5))
        self.assertEqual(world.flow.carriers,{"r":"a"});world.flow.validate()

    def test_replan_conflicting_with_real_parked_vehicle_is_rejected(self):
        from gridfleet.reservations import ReservationConflict
        world,tx,old=self.prepare(with_blocker=True);other=world.table.get("other")
        with self.assertRaises(ReservationConflict):
            tx.replan_carried_at_stop("r",2,to_charger_wh=5,waiting_wh=0,charger_reachable=True,extra_blocked={(1,3)})
        self.assertIs(world.table.get("r"),old);self.assertIs(world.table.get("other"),other)
        self.assertEqual(world.flow.carriers,{"r":"a"});world.flow.validate()

    def test_commit_failure_restores_original_plan(self):
        world,tx,old=self.prepare();commit=world.table.commit_proposal
        def fail_after_commit(*args,**kwargs):
            commit(*args,**kwargs);raise RuntimeError("injected commit failure")
        with patch.object(world.table,"commit_proposal",side_effect=fail_after_commit):
            with self.assertRaisesRegex(RuntimeError,"injected commit failure"):
                tx.replan_carried_at_stop("r",2,to_charger_wh=5,waiting_wh=0,charger_reachable=True,extra_blocked={(1,3)})
        self.assertIs(world.table.get("r"),old);self.assertEqual(world.flow.carriers,{"r":"a"});world.flow.validate()

    def test_inbound_replan_keeps_optimized_slot_and_stores_real_pallet(self):
        from test_world_transactions import InboundClaimTransactionTests
        fixture=InboundClaimTransactionTests();world,tx=fixture.prepare();proposal,allocation,target,arrival,pickup,bound=fixture.offer(tx)
        plan=tx.commit_inbound_trip(proposal,0);future=Trajectory(plan.trajectory.segments,plan.trajectory.initial,0)
        tx.begin_inbound_lift("a","r",0,trajectory=future,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        OperationExecution(tx,"a","r",minimums={"r":30},to_charger_wh=5,waiting_wh=0,charger_reachable=True).run()
        at=world.flow.time;old=world.table.get("r")
        replanned=tx.replan_carried_at_stop("r",at,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        self.assertGreater(replanned.version,old.version);self.assertEqual(world.flow.reservations,{target:"a"})
        self.assertEqual(world.flow.carriers,{"r":"a"})
        MotionExecution(world,"r",minimums={"r":30}).run()
        tx.begin_storage_drop("a","r",world.flow.time,to_charger_wh=5,waiting_wh=0,charger_reachable=True)
        OperationExecution(tx,"a","r",minimums={"r":30},to_charger_wh=5,waiting_wh=0,charger_reachable=True).run()
        self.assertEqual(world.flow.inventory,{target:"a"});self.assertEqual(world.flow.records["a"].state,"STORED")
        world.flow.validate();world._check_inventory(world.flow.time)

    def test_shared_clock_replan_invalidates_old_motion_events(self):
        from gridfleet.shared_execution import SharedExecution
        world,tx,old=self.prepare();shared=SharedExecution(world,[MotionExecution(world,"r",minimums={"r":30})],minimums={"r":30});plans=[]
        def replan(current,at,runner):
            plans.append(runner.replan_loaded_at_stop(tx,"r",at,to_charger_wh=5,waiting_wh=0,charger_reachable=True,extra_blocked={(1,3)}))
            self.assertEqual(current.flow.carriers,{"r":"a"})
        shared.schedule_action(2,-1,replan);shared.run()
        self.assertEqual(len(plans),1);self.assertGreater(plans[0].version,old.version)
        self.assertFalse(any(e.entity=="r" and e.version==old.version for e in shared.engine.processed))
        self.assertEqual(world.table.get("r").trajectory.position_at(world.flow.time),(0.5,6.5))
        self.assertEqual(world.flow.carriers,{"r":"a"});world.flow.validate()

    def test_failed_shared_replan_restores_original_execution_and_finishes(self):
        from gridfleet.shared_execution import SharedExecution
        for fail_commit in (False,True):
            with self.subTest(fail_commit=fail_commit):
                world,tx,old=self.prepare();shared=SharedExecution(world,[MotionExecution(world,"r",minimums={"r":30})],minimums={"r":30});seen=[]
                def attempt(current,at,runner):
                    previous=runner.members["r"];queue=list(runner.engine._queue);versions=dict(runner.engine.versions)
                    if fail_commit:
                        actual=runner._add
                        def fail_after_add(member):actual(member);raise RuntimeError("injected execution failure")
                        with patch.object(runner,"_add",side_effect=fail_after_add):
                            with self.assertRaisesRegex(RuntimeError,"injected execution failure"):
                                runner.replan_loaded_at_stop(tx,"r",at,to_charger_wh=5,waiting_wh=0,charger_reachable=True,extra_blocked={(1,3)})
                    else:
                        with self.assertRaisesRegex(ValueError,"no safe loaded route"):
                            runner.replan_loaded_at_stop(tx,"r",at,to_charger_wh=5,waiting_wh=0,charger_reachable=True,extra_blocked={(0,6)})
                    self.assertIs(current.table.get("r"),old);self.assertIs(runner.members["r"],previous)
                    self.assertEqual(runner.engine.versions,versions);self.assertEqual(runner.engine._queue,queue)
                    self.assertEqual(current.flow.carriers,{"r":"a"});seen.append(at)
                shared.schedule_action(2,-1,attempt);shared.run()
                self.assertEqual(seen,[2]);self.assertTrue(any(e.entity=="r" and e.version==old.version for e in shared.engine.processed))
                self.assertEqual(world.table.get("r").trajectory.position_at(world.flow.time),(0.5,6.5))
                self.assertEqual(world.flow.carriers,{"r":"a"});world.flow.validate()

    def test_replan_while_moving_rejects_without_jump_or_cancellation(self):
        from gridfleet.shared_execution import SharedExecution
        world,tx,old=self.prepare();shared=SharedExecution(world,[MotionExecution(world,"r",minimums={"r":30})],minimums={"r":30});seen=[]
        def attempt(current,at,runner):
            before=old.trajectory.position_at(at);self.assertGreater(abs(old.trajectory.velocity_at(at)),0)
            with self.assertRaisesRegex(ValueError,"unlocked full stop"):
                runner.replan_loaded_at_stop(tx,"r",at,to_charger_wh=5,waiting_wh=0,charger_reachable=True,extra_blocked={(1,3)})
            self.assertIs(current.table.get("r"),old);self.assertEqual(current.table.get("r").trajectory.position_at(at),before)
            self.assertEqual(current.flow.carriers,{"r":"a"});seen.append(at)
        shared.schedule_action(2.5,20,attempt);shared.run()
        self.assertEqual(seen,[2.5]);self.assertEqual(world.table.get("r").trajectory.position_at(world.flow.time),(0.5,6.5))
        self.assertEqual(world.flow.carriers,{"r":"a"});world.flow.validate()
