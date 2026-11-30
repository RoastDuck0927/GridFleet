import unittest
from gridfleet.deadlock import WaitEdge,find_cycles

class DeadlockTests(unittest.TestCase):
    def test_persistent_cycle_and_future_release(self):
        edges=(WaitEdge('a','b',0),WaitEdge('b','a',0))
        self.assertEqual(find_cycles(edges,now=9),())
        self.assertEqual(find_cycles(edges,now=10),(('a','b'),))
        ordinary=(WaitEdge('a','b',0,20),WaitEdge('b','a',0))
        self.assertEqual(find_cycles(ordinary,now=10),())
    def test_disjoint_cycles_and_chain(self):
        edges=(WaitEdge('a','b',0),WaitEdge('b','a',0),WaitEdge('c','d',0),
               WaitEdge('d','c',0),WaitEdge('x','a',0))
        self.assertEqual(find_cycles(edges,now=20),(('a','b'),('c','d')))

class YieldTests(unittest.TestCase):
    def test_bounded_recovery_respects_energy_and_reservations(self):
        from gridfleet.deadlock import try_safe_yield
        from gridfleet.energy import Battery
        from gridfleet.config import ScenarioConfig
        from gridfleet.motion import build_trajectory
        from gridfleet.reservations import ReservationTable
        from test_m1 import MAP
        from gridfleet.map import WarehouseMap
        m=WarehouseMap.from_dict(MAP)
        t=ReservationTable(3,5,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=m)
        def stationary(cell):return build_trajectory([cell],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2)
        old=t.commit('a',stationary((1,1)));t.commit('b',stationary((1,2)))
        kw=dict(robot_id='a',at=0,candidates=[(1,2),(0,1)],warehouse_map=m,inventory=set(),loaded=False,
                table=t,config=ScenarioConfig(),to_charger_wh=2,waiting_wh=1,charger_reachable=True)
        low=try_safe_yield(**kw,battery=Battery(500,1))
        self.assertIsNone(low.plan);self.assertEqual(t.get('a'),old)
        success=try_safe_yield(**kw,battery=Battery(500,500))
        self.assertIsNotNone(success.plan);self.assertEqual(success.plan.version,2)
        self.assertIn('not yet verified',success.reason)

class YieldClockTests(unittest.TestCase):
    def test_yield_requires_matching_reservation_clock(self):
        from gridfleet.deadlock import try_safe_yield
        from gridfleet.energy import Battery
        from gridfleet.config import ScenarioConfig
        from gridfleet.motion import build_trajectory
        from gridfleet.reservations import ReservationTable
        from test_m1 import MAP
        from gridfleet.map import WarehouseMap
        m=WarehouseMap.from_dict(MAP);t=ReservationTable(3,5,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=m)
        old=t.commit('r',build_trajectory([(1,1)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2))
        t.advance_to(2)
        with self.assertRaises(ValueError):
            try_safe_yield(robot_id='r',at=1,candidates=[(0,1)],warehouse_map=m,inventory=set(),loaded=False,
                           table=t,battery=Battery(500,500),config=ScenarioConfig(),to_charger_wh=1,waiting_wh=0,charger_reachable=True)
        self.assertEqual(t.get('r'),old)

class RealReservationWaitGraphTests(unittest.TestCase):
    def test_actual_conflicts_build_cycle_with_unknown_release(self):
        from gridfleet.deadlock import edge_from_reservation_conflict
        from gridfleet.motion import build_trajectory
        from gridfleet.reservations import ReservationConflict,ReservationTable
        table=ReservationTable(3,4,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01)
        def path(cells):return build_trajectory(cells,cell_size=1,acceleration=1,deceleration=1,max_speed=1)
        table.commit('a',path([(1,1)]));table.commit('b',path([(1,2)]))
        with self.assertRaises(ReservationConflict) as ac:table.propose_at_stop('a',path([(1,1),(1,2)]),0)
        with self.assertRaises(ReservationConflict) as bc:table.propose_at_stop('b',path([(1,2),(1,1)]),0)
        edges=(edge_from_reservation_conflict('a',ac.exception,since=0),edge_from_reservation_conflict('b',bc.exception,since=0))
        self.assertEqual(find_cycles(edges,now=9),())
        self.assertEqual(find_cycles(edges,now=10),(('a','b'),))
        self.assertEqual(table.get('a').version,1);self.assertEqual(table.get('b').version,1)
    def test_static_conflict_does_not_fabricate_waiting_vehicle(self):
        from gridfleet.deadlock import edge_from_reservation_conflict
        from gridfleet.motion import build_trajectory
        from gridfleet.reservations import ReservationConflict,ReservationTable
        table=ReservationTable(3,4,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01)
        path=build_trajectory([(1,1)],cell_size=1,acceleration=1,deceleration=1,max_speed=1)
        with self.assertRaises(ReservationConflict) as error:table.commit('a',path,blocked_cells={(1,1)})
        with self.assertRaises(ValueError):edge_from_reservation_conflict('a',error.exception,since=0)
    def test_real_future_release_suppresses_cycle_until_reservation_can_clear(self):
        from gridfleet.deadlock import edge_from_reservation_conflict
        from gridfleet.motion import build_trajectory
        from gridfleet.reservations import ReservationConflict,ReservationTable
        table=ReservationTable(3,4,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01)
        def path(cells,start=0):return build_trajectory(cells,cell_size=1,acceleration=1,deceleration=1,max_speed=1,start_time=start)
        table.commit('a',path([(1,0),(1,1),(1,2)],100));table.commit('b',path([(0,1)]))
        with self.assertRaises(ReservationConflict) as ac:table.propose_at_stop('a',path([(1,0),(0,0),(0,1)]),0)
        with self.assertRaises(ReservationConflict) as bc:table.propose_at_stop('b',path([(0,1),(1,1)]),0)
        edges=(edge_from_reservation_conflict('a',ac.exception,since=0),edge_from_reservation_conflict('b',bc.exception,since=0))
        self.assertGreater(bc.exception.expected_release,100)
        self.assertEqual(find_cycles(edges,now=10),())
        self.assertEqual(table.get('a').version,1);self.assertEqual(table.get('b').version,1)
        from gridfleet.deadlock import current_reservation_edges
        table.advance_to(bc.exception.expected_release)
        self.assertEqual(current_reservation_edges(edges,table),(edges[0],))
    def test_replaced_real_reservation_invalidates_observed_wait_edge(self):
        from gridfleet.deadlock import edge_from_reservation_conflict,current_reservation_edges
        from gridfleet.motion import build_trajectory
        from gridfleet.reservations import ReservationConflict,ReservationTable
        table=ReservationTable(3,4,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01)
        def path(cells):return build_trajectory(cells,cell_size=1,acceleration=1,deceleration=1,max_speed=1)
        table.commit('a',path([(1,1)]));table.commit('b',path([(1,2)]))
        with self.assertRaises(ReservationConflict) as error:table.propose_at_stop('a',path([(1,1),(1,2)]),0)
        edge=edge_from_reservation_conflict('a',error.exception,since=0)
        self.assertEqual(edge.holder_version,1);self.assertEqual(current_reservation_edges((edge,),table),(edge,))
        table.replace_at_stop('b',path([(1,2),(2,2)]),0)
        self.assertEqual(current_reservation_edges((edge,),table),())
    def test_waiter_replanning_also_invalidates_old_wait_edge(self):
        from gridfleet.deadlock import edge_from_reservation_conflict,current_reservation_edges
        from gridfleet.motion import build_trajectory
        from gridfleet.reservations import ReservationConflict,ReservationTable
        table=ReservationTable(3,4,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01)
        def path(cells):return build_trajectory(cells,cell_size=1,acceleration=1,deceleration=1,max_speed=1)
        table.commit('a',path([(1,1)]));table.commit('b',path([(1,2)]))
        with self.assertRaises(ReservationConflict) as error:table.propose_at_stop('a',path([(1,1),(1,2)]),0)
        edge=edge_from_reservation_conflict('a',error.exception,since=0)
        table.replace_at_stop('a',path([(1,1),(2,1)]),0)
        self.assertEqual(current_reservation_edges((edge,),table),())

class RealReservationWaitTrackerTests(unittest.TestCase):
    def test_real_waits_age_and_replanning_clears_cycle(self):
        from gridfleet.deadlock import ReservationWaitTracker
        from gridfleet.motion import build_trajectory
        from gridfleet.reservations import ReservationConflict,ReservationTable
        table=ReservationTable(3,4,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01)
        def path(cells,start=0):return build_trajectory(cells,cell_size=1,acceleration=1,deceleration=1,max_speed=1,start_time=start)
        table.commit('a',path([(1,1)]));table.commit('b',path([(1,2)]));tracker=ReservationWaitTracker(table)
        def observe(at):
            with self.assertRaises(ReservationConflict) as a:table.propose_at_stop('a',path([(1,1),(1,2)],at),at)
            with self.assertRaises(ReservationConflict) as b:table.propose_at_stop('b',path([(1,2),(1,1)],at),at)
            tracker.observe('a',a.exception,at=at);tracker.observe('b',b.exception,at=at)
        observe(0);table.advance_to(5);observe(5)
        self.assertEqual([e.since for e in tracker.edges()],[0,0]);self.assertEqual(tracker.cycles(),())
        table.advance_to(10);self.assertEqual(tracker.cycles(),(('a','b'),))
        table.replace_at_stop('b',path([(1,2),(2,2)],10),10)
        self.assertEqual(tracker.edges(),());self.assertEqual(tracker.cycles(),())
    def test_stale_observation_cannot_restart_wait(self):
        from gridfleet.deadlock import ReservationWaitTracker
        from gridfleet.motion import build_trajectory
        from gridfleet.reservations import ReservationConflict,ReservationTable
        table=ReservationTable(3,4,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01)
        def path(cells):return build_trajectory(cells,cell_size=1,acceleration=1,deceleration=1,max_speed=1)
        table.commit('a',path([(1,1)]));table.commit('b',path([(1,2)]))
        with self.assertRaises(ReservationConflict) as failure:table.propose_at_stop('a',path([(1,1),(1,2)]),0)
        table.replace_at_stop('b',path([(1,2),(2,2)]),0);tracker=ReservationWaitTracker(table)
        with self.assertRaisesRegex(ValueError,'stale'):tracker.observe('a',failure.exception,at=0)
        self.assertEqual(tracker.edges(),())

class EventDrivenWaitTrackerTests(unittest.TestCase):
    def prepare(self,callback=None):
        from gridfleet.config import ScenarioConfig
        from gridfleet.deadlock import ReservationWaitTracker
        from gridfleet.energy import Battery,EnergyMeter
        from gridfleet.flow import CargoFlow
        from gridfleet.inventory_time import InventoryTimeline
        from gridfleet.motion import build_trajectory
        from gridfleet.reservations import ReservationConflict,ReservationTable
        from gridfleet.shared_execution import SharedExecution
        from gridfleet.storage import validate_temporal
        from gridfleet.workload import Workload
        from gridfleet.world_clock import WorldClock
        from test_fleet_motion import MAP
        c=ScenarioConfig();flow=CargoFlow(MAP,Workload((),(),()),(),validate_temporal(MAP,()))
        table=ReservationTable(4,6,cell_size=1,half_row=.475,half_col=.475,time_buffer=.01,warehouse_map=MAP)
        def path(cells,start=0):return build_trajectory(cells,cell_size=1,acceleration=c.acceleration,deceleration=c.deceleration,max_speed=c.max_speed,start_time=start)
        table.commit('a',path([(1,1)]));table.commit('b',path([(1,2)]))
        meters={r:EnergyMeter(Battery(500,500),c,robot_id=r) for r in ('a','b')}
        world=WorldClock(flow,table,meters,InventoryTimeline(MAP));shared=SharedExecution(world,[],minimums={'a':25,'b':25})
        tracker=ReservationWaitTracker(table);reports=[]
        def report(world,at,runner,cycles):
            reports.append((at,cycles))
            if callback is not None:callback(world,at,runner,cycles)
        tracker.bind_runner(shared,report)
        with self.assertRaises(ReservationConflict) as a:table.propose_at_stop('a',path([(1,1),(1,2)]),0)
        with self.assertRaises(ReservationConflict) as b:table.propose_at_stop('b',path([(1,2),(1,1)]),0)
        tracker.observe('a',a.exception,at=0);tracker.observe('b',b.exception,at=0)
        return world,shared,tracker,reports,path
    def test_real_shared_clock_reports_persistent_cycle_once(self):
        world,shared,tracker,reports,path=self.prepare();shared.run()
        self.assertEqual(reports,[(10,(('a','b'),))]);self.assertEqual(world.flow.time,10)
        self.assertLess(world.meters['a'].battery.remaining_wh,500)
    def test_changed_request_restarts_deadlock_timer(self):
        from gridfleet.reservations import ReservationConflict
        world,shared,tracker,reports,path=self.prepare()
        def change(current,at,runner):
            with self.assertRaises(ReservationConflict) as failure:
                current.table.propose_at_stop("a",path([(1,1),(1,2)],at),at)
            tracker.observe("a",failure.exception,at=at,request_id="different-task")
        shared.schedule_action(5,0,change);shared.schedule_action(8,0,change);shared.run()
        self.assertEqual(reports,[(15,(("a","b"),))])
        self.assertEqual([edge.since for edge in tracker.edges()],[5,0])

    def test_replanning_before_deadline_cancels_stale_cycle_timer(self):
        from gridfleet.dstar import for_task
        from gridfleet.energy import trajectory_energy
        from gridfleet.motion_execution import MotionExecution
        from gridfleet.world_transactions import WorldTransactions
        world,shared,tracker,reports,path=self.prepare();c=world.meters['b'].config
        def clear(current,at,runner):
            charge_path=for_task(current.flow.map,(2,2),(2,0),loaded=False,inventory=set(),allowed_facilities=frozenset({'charge'})).path()
            charge=trajectory_energy(path(charge_path,at),move_power_w=c.empty_power,idle_power_w=c.idle_power)
            WorldTransactions(current).plan_empty_trip('b',(2,2),at,to_charger_wh=charge,waiting_wh=0,charger_reachable=True)
            runner.add(MotionExecution(current,'b',minimums=runner.minimums))
        shared.schedule_action(5,0,clear);shared.run()
        self.assertEqual(reports,[]);self.assertEqual(tracker.edges(),())
        self.assertLess(world.flow.time,10);self.assertEqual(world.table.get('b').trajectory.position_at(world.flow.time),(2.5,2.5))
    def test_finished_runner_rejects_new_observation_without_mutation(self):
        from gridfleet.reservations import ReservationConflict
        world,shared,tracker,reports,path=self.prepare();shared.run();before=tracker.edges()
        with self.assertRaises(ReservationConflict) as failure:
            world.table.propose_at_stop('a',path([(1,1),(1,2)],world.flow.time),world.flow.time)
        with self.assertRaisesRegex(ValueError,'no longer active'):
            tracker.observe('a',failure.exception,at=world.flow.time)
        self.assertEqual(tracker.edges(),before)
    def test_cycle_callback_performs_real_safe_reposition_and_clears_wait(self):
        from gridfleet.dstar import for_task
        from gridfleet.energy import energy_for,trajectory_energy
        from gridfleet.motion import build_trajectory
        from gridfleet.motion_execution import MotionExecution
        from gridfleet.world_transactions import WorldTransactions
        from test_continuous_oracle import analytic_collision
        moves=[]
        def recover(world,at,runner,cycles):
            c=world.meters['b'].config;self.assertEqual(cycles,(('a','b'),))
            def build(cells):return build_trajectory(cells,cell_size=1,acceleration=c.acceleration,deceleration=c.deceleration,max_speed=c.max_speed,start_time=at)
            b_charge=for_task(world.flow.map,(2,2),(2,0),loaded=False,inventory=set(),allowed_facilities=frozenset({'charge'})).path()
            a_charge=for_task(world.flow.map,(1,1),(2,0),loaded=False,inventory=set(),allowed_facilities=frozenset({'charge'})).path()
            self.assertIsNotNone(b_charge);self.assertIsNotNone(a_charge)
            b_wh=trajectory_energy(build(b_charge),move_power_w=c.empty_power,idle_power_w=c.idle_power)
            a_wh=trajectory_energy(build(a_charge),move_power_w=c.empty_power,idle_power_w=c.idle_power)
            move=build([(1,2),(2,2)])
            self.assertTrue(world.meters['a'].battery.can_accept(0,a_wh,energy_for(c.idle_power,move.end_time-at),c.energy_reserve,charger_reachable=True))
            plan=WorldTransactions(world).plan_empty_trip('b',(2,2),at,to_charger_wh=b_wh,waiting_wh=0,charger_reachable=True)
            moves.append(plan);runner.add(MotionExecution(world,'b',minimums=runner.minimums))
        world,shared,tracker,reports,path=self.prepare(callback=recover);shared.run()
        self.assertEqual(reports,[(10,(('a','b'),))]);self.assertEqual(len(moves),1)
        self.assertEqual(tracker.edges(),());self.assertEqual(world.table.get('b').trajectory.position_at(world.flow.time),(2.5,2.5))
        self.assertFalse(analytic_collision(world.table.get('a').trajectory,moves[0].trajectory,.475,.475))
        self.assertGreater(world.meters['a'].battery.remaining_wh,25);self.assertGreater(world.meters['b'].battery.remaining_wh,25)

class AutomaticFleetTrafficCycleTests(unittest.TestCase):
    def prepare(self):
        from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
        from gridfleet.reservations import ReservationConflict
        fixture=EventDrivenWaitTrackerTests();world,shared,tracker,reports,path=fixture.prepare()
        tracker.clear('a');tracker.clear('b')
        dispatcher=object.__new__(FleetInitialConcurrentDispatcher)
        dispatcher.clock=world;dispatcher.runner=shared;dispatcher.config=world.meters['a'].config
        dispatcher.robots=('a','b');dispatcher.floors={'a':25,'b':25};dispatcher.claims={};dispatcher.protected={}
        dispatcher.charge_pending=set();dispatcher.charging_active=False;dispatcher.charge_runner=None
        dispatcher.empty_holds={};dispatcher.loaded_holds={};dispatcher.recovery_active=False;dispatcher.paths={'a':[],'b':[]}
        dispatcher.repositions=[];dispatcher._reposition_states=set();dispatcher._reposition_attempts=0
        dispatcher.traffic_waits=tracker;dispatcher.traffic_cycles=[];dispatcher._traffic_signature=None;dispatcher._traffic_failed_signature=None;dispatcher._traffic_defer_until=None
        tracker._callback=dispatcher._recover_traffic_cycle
        with self.assertRaises(ReservationConflict) as a:world.table.propose_at_stop('a',path([(1,1),(1,2)]),0)
        with self.assertRaises(ReservationConflict) as b:world.table.propose_at_stop('b',path([(1,2),(1,1)]),0)
        dispatcher._candidate_conflicts={('a','ta'):a.exception,('b','tb'):b.exception}
        return world,shared,tracker,dispatcher,path
    def test_real_persistent_cycle_schedules_safe_fleet_yield(self):
        from gridfleet.assignment import WaitingTask
        from test_continuous_oracle import analytic_collision
        world,shared,tracker,dispatcher,path=self.prepare()
        dispatcher._track_traffic_intents(0,(WaitingTask('ta',1,0),WaitingTask('tb',1,0)))
        shared.run()
        self.assertEqual(dispatcher.traffic_cycles,[(10,(('a','b'),),'safe yield scheduled')])
        self.assertEqual(len(dispatcher.repositions),1);self.assertEqual(tracker.edges(),())
        robot=dispatcher.repositions[0][1];other='a' if robot=='b' else 'b'
        self.assertFalse(analytic_collision(dispatcher.paths[robot][0],world.table.get(other).trajectory,.475,.475))
        self.assertTrue(all(m.battery.remaining_wh>=25 for m in world.meters.values()))
    def test_acyclic_real_conflict_does_not_create_deadlock_timer(self):
        from gridfleet.assignment import WaitingTask
        world,shared,tracker,dispatcher,path=self.prepare()
        dispatcher._candidate_conflicts={key:value for key,value in dispatcher._candidate_conflicts.items() if key[0]=='a'}
        dispatcher._track_traffic_intents(0,(WaitingTask('ta',1,0),))
        self.assertEqual(tracker.edges(),());self.assertIsNone(shared.engine.next_time)

    def test_future_event_defers_potential_cycle_recovery(self):
        from gridfleet.assignment import WaitingTask
        world,shared,tracker,dispatcher,path=self.prepare();seen=[]
        dispatcher._track_traffic_intents(0,(WaitingTask("ta",1,0),WaitingTask("tb",1,0)))
        shared.schedule_action(20,20,lambda current,at,runner:seen.append(at))
        shared.run()
        self.assertEqual(seen,[20]);self.assertEqual(dispatcher.repositions,[])
        self.assertEqual(dispatcher.traffic_cycles,[(10,(("a","b"),),"deferred until future event")])
    def test_unavailable_recovery_is_reported_once_without_forcing_motion(self):
        from unittest.mock import patch
        from gridfleet.assignment import WaitingTask
        world,shared,tracker,dispatcher,path=self.prepare()
        dispatcher._track_traffic_intents(0,(WaitingTask('ta',1,0),WaitingTask('tb',1,0)))
        before={r:world.table.get(r) for r in ('a','b')}
        with patch.object(dispatcher,'_clear_idle_blocker',return_value=False):shared.run()
        self.assertEqual(dispatcher.traffic_cycles,[(10,(('a','b'),),'bounded yield unavailable')])
        self.assertEqual(dispatcher.repositions,[]);self.assertEqual(tracker.edges(),())
        self.assertEqual({r:world.table.get(r) for r in before},before)
