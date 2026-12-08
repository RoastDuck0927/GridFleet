import unittest

from gridfleet.config import ScenarioConfig
from gridfleet.flow import StorageDropBlocked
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

    def test_released_inbound_crossdocks_without_storage(self):
        work=Workload((Inbound("a",0,"in1"),),(Outbound("a",0,"out1"),),())
        initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=1,seed=1)))
        runner=FleetMixedConcurrentDispatcher(initial);self.assertEqual(runner.run(),"COMPLETED")
        cargo=initial.flow.records["a"]
        self.assertEqual(cargo.state,"DEPARTED");self.assertIsNone(cargo.stored_at)
        self.assertGreaterEqual(cargo.outbound_started,cargo.release_time)
        self.assertEqual(len(runner.crossdock_assignments),1);self.assertEqual(runner.inbound_assignments,[])
    def test_full_storage_still_accepts_released_crossdock(self):
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':2,'cols':4,'cellSizeMeters':1,
            'grid':['IAAO','CSXX'],
            'facilities':[{'id':'in','row':0,'col':0,'type':'INBOUND'},
                          {'id':'out','row':0,'col':3,'type':'OUTBOUND'},
                          {'id':'charge','row':1,'col':0,'type':'CHARGING'}]})
        work=Workload((Inbound('a',0,'in'),),(Outbound('i',100,'out'),Outbound('a',0,'out')),('i',))
        initial=initialize(Scenario.create(warehouse,work,ScenarioConfig(robot_count=1,seed=1)))
        runner=FleetMixedConcurrentDispatcher(initial);self.assertEqual(runner.run(),'COMPLETED')
        cargo=initial.flow.records['a'];self.assertEqual(cargo.state,'DEPARTED');self.assertIsNone(cargo.stored_at)
        self.assertEqual(len(runner.crossdock_assignments),1);self.assertEqual(runner.inbound_assignments,[])
        initial_interval=next(x for x in initial.inventory_timeline.intervals if x.cargo_id=='i')
        self.assertGreaterEqual(initial_interval.end,100);self.assertGreaterEqual(cargo.outbound_started,cargo.release_time)
    def test_arrived_head_waits_for_release_then_crossdocks(self):
        work=Workload((Inbound('a',0,'in1'),),(Outbound('a',2,'out1'),),())
        initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=1,seed=1)))
        runner=FleetMixedConcurrentDispatcher(initial);self.assertEqual(runner.run(),'COMPLETED')
        cargo=initial.flow.records['a'];self.assertEqual(cargo.state,'DEPARTED');self.assertIsNone(cargo.stored_at)
        self.assertGreaterEqual(cargo.outbound_started,2);self.assertGreaterEqual(runner.crossdock_assignments[0][0],2)

    def test_two_robot_released_crossdocks_preserve_real_metrics_and_safety(self):
        from gridfleet.metrics import cargo_report
        work=Workload((Inbound("a",0,"in1"),Inbound("b",0,"in2")),
                      (Outbound("a",0,"out1"),Outbound("b",0,"out2")),())
        initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=2,seed=5)))
        runner=FleetMixedConcurrentDispatcher(initial);self.assertEqual(runner.run(),"COMPLETED")
        report=cargo_report(initial.flow)
        self.assertEqual((report.planned_outbound,report.completed_outbound,report.completed_crossdock),(2,2,2))
        self.assertEqual(report.inbound_response_samples,0);self.assertEqual(len(runner.crossdock_assignments),2)
        self.assertTrue(all(x.stored_at is None and x.departed_time>=x.release_time for x in initial.flow.records.values()))
        histories=[Trajectory(tuple(s for path in runner.paths[r] for s in path.segments),runner.initial_positions[r],0) for r in runner.robots]
        self.assertFalse(analytic_collision(histories[0],histories[1],.475,.475))
        self.assertTrue(all(m.battery.remaining_wh>=25 for m in initial.clock.meters.values()))
    def test_release_during_lift_or_motion_converts_at_safe_stop(self):
        from gridfleet.metrics import cargo_report
        for release,expected in ((10,'AT_INBOUND'),(12,'CARRIED_INBOUND')):
            with self.subTest(release=release):
                work=Workload((Inbound('a',0,'in1'),),(Outbound('a',release,'out1'),),())
                initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=2,seed=1)))
                runner=FleetMixedConcurrentDispatcher(initial);seen=[]
                def observe(world,at,shared):
                    if at==release:
                        cargo=world.flow.records['a'];seen.append((cargo.state,cargo.reserved_cell,cargo.pending_inbound_robot))
                runner.runner.add_after_batch(observe);self.assertEqual(runner.run(),'COMPLETED')
                self.assertEqual(seen[0][0],expected);self.assertIsNotNone(seen[0][1])
                if release==10:self.assertIsNotNone(seen[0][2])
                cargo=initial.flow.records['a'];self.assertIsNone(cargo.stored_at)
                self.assertEqual(len(runner.crossdock_conversions),1);self.assertGreaterEqual(runner.crossdock_conversions[0][0],release)
                self.assertGreaterEqual(cargo.outbound_started,release);self.assertEqual(cargo_report(initial.flow).completed_crossdock,1)
                self.assertEqual(initial.flow.reservations,{})
                histories=[Trajectory(tuple(s for path in runner.paths[r] for s in path.segments),runner.initial_positions[r],0) for r in runner.robots]
                self.assertFalse(analytic_collision(histories[0],histories[1],.475,.475))
    def test_failed_carried_conversion_keeps_slot_and_completes_normal_storage(self):
        from unittest.mock import patch
        from gridfleet.metrics import cargo_report
        work=Workload((Inbound('a',0,'in1'),),(Outbound('a',12,'out1'),),())
        initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=2,seed=1)))
        runner=FleetMixedConcurrentDispatcher(initial);attempts=[]
        def deny(cid,robot,at,**kwargs):
            cargo=initial.flow.records[cid];self.assertEqual(cargo.state,'CARRIED_INBOUND')
            self.assertEqual(initial.flow.reservations.get(cargo.reserved_cell),cid)
            attempts.append((at,cargo.reserved_cell));raise ValueError('injected unsafe conversion')
        with patch.object(runner.tx,'convert_carried_to_crossdock',side_effect=deny):
            self.assertEqual(runner.run(),'COMPLETED')
        self.assertTrue(attempts);self.assertEqual(runner.crossdock_conversions,[])
        cargo=initial.flow.records['a'];self.assertIsNotNone(cargo.stored_at)
        self.assertEqual(cargo_report(initial.flow).completed_crossdock,0)
        slot=next(x for x in initial.inventory_timeline.intervals if x.cargo_id=='a')
        self.assertEqual(slot.cell,attempts[0][1]);self.assertEqual(slot.start,cargo.stored_at)
    def test_pause_resume_keeps_mixed_conversion_deterministic(self):
        work=Workload((Inbound('a',0,'in1'),),(Outbound('a',12,'out1'),),())
        runs=[]
        for pause in (False,True):
            initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=2,seed=1)))
            runner=FleetMixedConcurrentDispatcher(initial)
            runner.runner.schedule_action(13,20,(lambda world,at,shared:shared.engine.pause()) if pause else (lambda world,at,shared:None))
            if pause:
                self.assertEqual(runner.run(),'PAUSED');self.assertEqual(initial.clock.flow.time,13)
                snapshot=tuple((r,m.battery.remaining_wh,m.state) for r,m in sorted(initial.clock.meters.items()))
                with self.assertRaises(ValueError):runner.run()
                self.assertEqual(initial.clock.flow.time,13)
                self.assertEqual(snapshot,tuple((r,m.battery.remaining_wh,m.state) for r,m in sorted(initial.clock.meters.items())))
                runner.runner.engine.resume()
            self.assertEqual(runner.run(),'COMPLETED');self.assertEqual(len(runner.crossdock_conversions),1)
            events=tuple((e.time,e.kind,e.entity,e.version) for e in runner.runner.engine.processed if e.kind!='WORLD_ACTION')
            energy=tuple((r,m.battery.remaining_wh,m.state_seconds,m.empty_distance_m,m.loaded_distance_m) for r,m in sorted(initial.clock.meters.items()))
            runs.append((initial.flow.records['a'],tuple(initial.inventory_timeline.intervals),runner.paths,events,energy))
        self.assertEqual(runs[0],runs[1])
    def test_inbound_carrier_waits_for_real_outbound_clearance(self):
        work=Workload((Inbound('a',0,'in1'),Inbound('b',5,'in2')),
            (Outbound('i',0,'out1'),Outbound('j',30,'out2'),Outbound('a',80,'out1'),Outbound('b',90,'out2')),('i','j'))
        initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=2,seed=1)))
        runner=FleetMixedConcurrentDispatcher(initial);waits=[]
        def observe(world,at,shared):
            unresolved=any(c.state in ('CARRIED_OUTBOUND','AT_OUTBOUND') or c.pending_robot is not None or c.pending_outbound_robot is not None for c in world.flow.records.values())
            for cargo in world.flow.records.values():
                if unresolved and cargo.state=='CARRIED_INBOUND' and cargo.robot not in shared.members and world.meters[cargo.robot].state=='WAIT':
                    self.assertEqual(world.flow.reservations.get(cargo.reserved_cell),cargo.cargo_id)
                    waits.append((at,cargo.robot,cargo.cargo_id))
        runner.runner.add_after_batch(observe);self.assertEqual(runner.run(),'COMPLETED')
        self.assertTrue(waits);self.assertTrue(all(c.state=='DEPARTED' for c in initial.flow.records.values()))
        self.assertTrue(all(c.departed_time>=c.release_time for c in initial.flow.records.values()))
        histories=[Trajectory(tuple(s for path in runner.paths[r] for s in path.segments),runner.initial_positions[r],0) for r in runner.robots]
        self.assertFalse(analytic_collision(histories[0],histories[1],.475,.475))
        self.assertTrue(all(m.battery.remaining_wh>=25 for m in initial.clock.meters.values()))
    def test_four_vehicle_goal_aware_reposition_updates_charge_protection(self):
        work=Workload((Inbound('a',0,'in1'),Inbound('b',5,'in2')),
            (Outbound('i',0,'out1'),Outbound('j',30,'out2'),Outbound('a',80,'out1'),Outbound('b',90,'out2')),('i','j'))
        initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=4,seed=3)))
        runner=FleetMixedConcurrentDispatcher(initial);checked=[]
        def observe(world,at,shared):
            if len(checked)==len(runner.repositions):return
            when,robot,start,target=runner.repositions[-1];self.assertEqual(at,when)
            others={runner._position_cell(r,at) for r in runner.robots if r!=robot}
            route=runner._charger_route(robot,target,world.table.get(robot).trajectory.end_time,others)
            self.assertIsNotNone(route);self.assertEqual(runner.protected[robot][0],set(route[3]))
            checked.append((robot,target))
        runner.runner.add_after_batch(observe);self.assertEqual(runner.run(),'COMPLETED')
        self.assertGreaterEqual(len(checked),1);self.assertEqual(len(checked),len(runner.repositions))
        self.assertTrue(all(c.state=='DEPARTED' and c.departed_time>=c.release_time for c in initial.flow.records.values()))
        histories=[Trajectory(tuple(s for path in runner.paths[r] for s in path.segments),runner.initial_positions[r],0) for r in runner.robots]
        for i in range(len(histories)):
            for j in range(i+1,len(histories)):self.assertFalse(analytic_collision(histories[i],histories[j],.475,.475))
        self.assertTrue(all(m.battery.remaining_wh>=25 for m in initial.clock.meters.values()))
    def test_blocking_recovery_clears_actual_crossdock_route(self):
        work=Workload((Inbound('a',0,'in1'),Inbound('b',5,'in2')),
            (Outbound('i',0,'out1'),Outbound('j',30,'out2'),Outbound('a',80,'out1'),Outbound('b',90,'out2')),('i','j'))
        for count,seed in ((3,2),(4,1),(4,2),(3,4),(3,6),(4,4),(4,6),(4,8)):
            with self.subTest(count=count,seed=seed):
                initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=count,seed=seed)))
                runner=FleetMixedConcurrentDispatcher(initial);self.assertEqual(runner.run(),'COMPLETED')
                self.assertTrue(runner.repositions);self.assertTrue(all(c.state=='DEPARTED' and c.departed_time>=c.release_time for c in initial.flow.records.values()))
                histories=[Trajectory(tuple(s for path in runner.paths[r] for s in path.segments),runner.initial_positions[r],0) for r in runner.robots]
                for i in range(len(histories)):
                    for j in range(i+1,len(histories)):self.assertFalse(analytic_collision(histories[i],histories[j],.475,.475))
                self.assertTrue(all(m.battery.remaining_wh>=25 for m in initial.clock.meters.values()))
                initial.flow.validate()
    def test_low_energy_two_vehicle_mixed_run_charges_and_completes(self):
        work=Workload((Inbound('a',0,'in1'),),(Outbound('i',0,'out1'),Outbound('a',6000,'out2')),('i',))
        config=ScenarioConfig(robot_count=2,seed=1,initial_soc=.19)
        initial=initialize(Scenario.create(MAP,work,config));runner=FleetMixedConcurrentDispatcher(initial)
        self.assertEqual(runner.run(),'COMPLETED');sessions=runner.charge_runner.sessions
        self.assertEqual(len(sessions),2);self.assertEqual({x[0] for x in sessions},set(runner.robots))
        for robot,station,start,end,before,after in sessions:
            self.assertGreater(after,before)
            self.assertAlmostEqual(after-before,config.charging_power*(end-start)/3600,places=7)
        ordered=sorted(sessions,key=lambda item:item[2]);self.assertGreaterEqual(ordered[1][2],ordered[0][3])
        histories=[]
        for robot in runner.robots:
            paths=runner.charge_runner.paths.get(robot,[])+runner.paths[robot]
            segments=tuple(sorted((s for path in paths for s in path.segments),key=lambda s:s.start_time))
            histories.append(Trajectory(segments,runner.initial_positions[robot],0))
        self.assertFalse(analytic_collision(histories[0],histories[1],.475,.475))
        self.assertTrue(all(m.battery.remaining_wh>=config.energy_reserve*config.battery_capacity_wh for m in initial.clock.meters.values()))
        self.assertTrue(all(c.state=='DEPARTED' and c.departed_time>=c.release_time for c in initial.flow.records.values()))
        self.assertEqual(initial.flow.charging_robots,{});self.assertEqual(initial.flow.charging_requests,{})
    def test_four_low_energy_vehicles_clear_charger_and_complete(self):
        from scripts.safety_oracle import executed_fleet_histories,early_outbound_lifts_and_conversions,repeated_storage,monitor_ownership_events
        from test_fleet_motion import independent_loaded_pallet_collision
        work=Workload((Inbound('a',0,'in1'),Inbound('b',0,'in2')),
            (Outbound('i',0,'out1'),Outbound('j',0,'out2'),Outbound('k',0,'out1'),Outbound('l',0,'out2'),
             Outbound('a',90,'out1'),Outbound('b',90,'out2')),('i','j','k','l'))
        config=ScenarioConfig(robot_count=4,seed=1,initial_soc=.2)
        initial=initialize(Scenario.create(MAP,work,config));fleet=FleetMixedConcurrentDispatcher(initial)
        minimum={r:m.battery.remaining_wh for r,m in initial.clock.meters.items()}
        ownership=monitor_ownership_events(fleet.runner)
        def observe(clock,at,runner):
            for r,m in clock.meters.items():minimum[r]=min(minimum[r],m.battery.remaining_wh)
        fleet.runner.add_after_batch(observe)
        self.assertEqual(fleet.run(),'COMPLETED');self.assertEqual(len(fleet.charge_runner.sessions),4)
        self.assertTrue(all(c.state=='DEPARTED' for c in initial.flow.records.values()))
        self.assertFalse(early_outbound_lifts_and_conversions(initial.flow,initial.clock.meters,fleet.runner.engine.processed,fleet.crossdock_conversions))
        self.assertFalse(ownership);self.assertFalse(repeated_storage(initial.inventory_timeline.intervals))
        self.assertTrue(all(value>=config.energy_reserve*config.battery_capacity_wh for value in minimum.values()))
        histories=executed_fleet_histories(fleet)
        for i,r in enumerate(fleet.robots):
            for other in fleet.robots[i+1:]:self.assertFalse(analytic_collision(histories[r],histories[other],.475,.475))
        loaded=[(cid,r,pickup,end) for cid,r,_,_,pickup,end in fleet.inbound_intervals+fleet.task_intervals]
        loaded.extend((cid,r,at,end) for at,r,cid,end in fleet.crossdock_conversions)
        for cid,r,start,end in loaded:
            for pallet in initial.inventory_timeline.intervals:
                if pallet.cargo_id!=cid:
                    self.assertFalse(independent_loaded_pallet_collision(histories[r],pallet.cell,max(start,pallet.start),min(end,pallet.end)))
        self.assertFalse(initial.flow.charging_requests);self.assertFalse(initial.flow.charging_robots);initial.flow.validate()

    def test_rejected_fifo_head_allows_next_released_cargo_to_crossdock(self):
        from gridfleet.metrics import cargo_report
        warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':2,'cols':4,'cellSizeMeters':1,
            'grid':['IAAO','CSXX'],
            'facilities':[{'id':'in','row':0,'col':0,'type':'INBOUND'},
                          {'id':'out','row':0,'col':3,'type':'OUTBOUND'},
                          {'id':'charge','row':1,'col':0,'type':'CHARGING'}]})
        work=Workload((Inbound('a',0,'in'),Inbound('b',0,'in')),
                      (Outbound('i',100,'out'),Outbound('a',200,'out'),Outbound('b',0,'out')),('i',))
        initial=initialize(Scenario.create(warehouse,work,ScenarioConfig(robot_count=1,seed=1)))
        runner=FleetMixedConcurrentDispatcher(initial);self.assertEqual(runner.run(),'COMPLETED')
        self.assertEqual(initial.flow.records['a'].state,'REJECTED')
        self.assertEqual(initial.flow.records['b'].state,'DEPARTED');self.assertIsNone(initial.flow.records['b'].stored_at)
        admits=[event[2] for event in runner.workload_events.events if event[1]=='ADMIT'];self.assertEqual(admits,['a','b'])
        report=cargo_report(initial.flow)
        self.assertEqual((report.planned_outbound,report.completed_outbound,report.failed_outbound,report.completed_crossdock),(3,2,1,1))
        self.assertGreaterEqual(initial.flow.records['i'].departed_time,100)

class MixedInboundPreemptionTests(unittest.TestCase):
    def run_case(self,phase):
        work=Workload((Inbound('a',0,'in1'),),(Outbound('a',1000,'out1'),),())
        initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=2,seed=1)))
        runner=FleetMixedConcurrentDispatcher(initial);seen={}
        def observe(world,at,shared):
            if seen:return
            cargo=world.flow.records['a'];robot=None;request_at=None;stop=None
            if phase=='lift' and cargo.pending_inbound_robot is not None:
                robot=cargo.pending_inbound_robot;request_at=at+.1;stop=cargo.pending_inbound_until
            elif phase=='drop' and cargo.pending_drop_until is not None:
                robot=cargo.robot;request_at=at+.1;stop=cargo.pending_drop_until
            elif phase=='destination' and cargo.state=='CARRIED_INBOUND' and cargo.robot in shared.members:
                robot=cargo.robot;plan=world.table.get(robot);segment=plan.trajectory.segments[-1]
                if segment.start_time<at: return
                request_at=segment.start_time+.1;stop=segment.end_time
            if robot is None:return
            seen.update(robot=robot,stop=stop,phase=phase)
            def request(current,when,execution):runner.request_carried_wait(robot,when,3)
            def inspect(current,when,execution):
                item=current.flow.records['a'];self.assertEqual(current.meters[robot].state,'WAIT')
                if phase=='drop':
                    self.assertEqual(item.state,'STORED');self.assertNotIn(robot,current.flow.carriers)
                    self.assertEqual(current.flow.inventory[item.cell],'a')
                else:
                    self.assertEqual(item.state,'CARRIED_INBOUND');self.assertEqual(current.flow.carriers[robot],'a')
                    self.assertEqual(current.flow.reservations[item.reserved_cell],'a')
                seen['inspected']=True
            shared.schedule_action(request_at,20,request);shared.schedule_action(stop+1,20,inspect)
        runner.runner.add_after_batch(observe);self.assertEqual(runner.run(),'COMPLETED')
        self.assertTrue(seen.get('inspected'));self.assertEqual(initial.flow.records['a'].state,'DEPARTED')
        self.assertGreaterEqual(initial.flow.records['a'].departed_time,1000)
        histories=[Trajectory(tuple(s for path in runner.paths[r] for s in path.segments),runner.initial_positions[r],0) for r in runner.robots]
        self.assertFalse(analytic_collision(histories[0],histories[1],.475,.475))
        return runner,seen
    def test_inbound_lift_request_waits_until_atomic_completion(self):
        runner,seen=self.run_case('lift')
        self.assertEqual(runner.loaded_waits,[(seen['stop'],seen['robot'],3)])
    def test_inbound_destination_wait_preserves_carrier_and_slot(self):
        runner,seen=self.run_case('destination')
        self.assertEqual(runner.loaded_waits,[(seen['stop'],seen['robot'],3)])
    def test_storage_drop_request_waits_for_atomic_completion(self):
        runner,seen=self.run_case('drop')
        self.assertEqual(runner.post_drop_waits,[(seen['stop'],seen['robot'],3)])
    def test_release_during_requested_wait_does_not_interrupt_hold(self):
        work=Workload((Inbound('a',0,'in1'),),(Outbound('a',12,'out1'),),())
        initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=2,seed=1)))
        runner=FleetMixedConcurrentDispatcher(initial);seen={}
        def observe(world,at,shared):
            cargo=world.flow.records['a']
            if seen or cargo.pending_inbound_robot is None:return
            robot=cargo.pending_inbound_robot;finish=cargo.pending_inbound_until
            seen.update(robot=robot,finish=finish)
            shared.schedule_action(at+.1,20,lambda current,when,execution:runner.request_carried_wait(robot,when,3))
            def inspect(current,when,execution):
                item=current.flow.records['a'];self.assertGreaterEqual(when,item.release_time)
                self.assertEqual(item.state,'CARRIED_INBOUND');self.assertIn(robot,runner.loaded_waiting)
                self.assertEqual(current.flow.reservations[item.reserved_cell],'a');seen['held']=True
            shared.schedule_action(13,20,inspect)
        runner.runner.add_after_batch(observe);self.assertEqual(runner.run(),'COMPLETED')
        self.assertTrue(seen.get('held'));self.assertEqual(len(runner.crossdock_conversions),1)
        self.assertGreaterEqual(runner.crossdock_conversions[0][0],seen['finish']+3)
        self.assertIsNone(initial.flow.records['a'].stored_at)
    def test_crossdock_lift_request_waits_after_atomic_pickup(self):
        work=Workload((Inbound('a',0,'in1'),),(Outbound('a',0,'out1'),),())
        initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=2,seed=1)))
        runner=FleetMixedConcurrentDispatcher(initial);seen={}
        def observe(world,at,shared):
            cargo=world.flow.records['a']
            if seen or cargo.pending_robot is None:return
            robot=cargo.pending_robot;finish=cargo.pending_until;seen.update(robot=robot,finish=finish)
            shared.schedule_action(at+.1,20,lambda current,when,execution:runner.request_carried_wait(robot,when,3))
            def inspect(current,when,execution):
                self.assertEqual(current.flow.records['a'].state,'CARRIED_OUTBOUND')
                self.assertEqual(current.flow.carriers[robot],'a');self.assertEqual(current.meters[robot].state,'WAIT')
                self.assertEqual(current.flow.reservations,{});seen['held']=True
            shared.schedule_action(finish+1,20,inspect)
        runner.runner.add_after_batch(observe);self.assertEqual(runner.run(),'COMPLETED')
        self.assertTrue(seen.get('held'));self.assertEqual(runner.loaded_waits,[(seen['finish'],seen['robot'],3)])
        self.assertIsNone(initial.flow.records['a'].stored_at)
    def test_wait_request_takes_precedence_over_earlier_scheduled_conversion(self):
        work=Workload((Inbound('a',0,'in1'),),(Outbound('a',12,'out1'),),())
        initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=2,seed=1)))
        runner=FleetMixedConcurrentDispatcher(initial);seen={}
        def request(world,at,shared):
            robot=next(iter(world.flow.carriers));plan=world.table.get(robot)
            self.assertEqual(world.flow.records['a'].state,'CARRIED_INBOUND')
            self.assertIn(robot,runner.conversion_pending)
            segment=next(s for s in plan.trajectory.segments if s.start_time<=at<s.end_time)
            seen.update(robot=robot,stop=segment.end_time)
            runner.request_carried_wait(robot,at,3)
            def inspect(current,when,execution):
                cargo=current.flow.records['a'];self.assertEqual(cargo.state,'CARRIED_INBOUND')
                self.assertEqual(current.flow.carriers[robot],'a');self.assertEqual(current.flow.reservations[cargo.reserved_cell],'a')
                self.assertEqual(current.meters[robot].state,'WAIT');seen['held']=True
            shared.schedule_action(segment.end_time+1,20,inspect)
        runner.runner.schedule_action(13,20,request)
        self.assertEqual(runner.run(),'COMPLETED');self.assertTrue(seen.get('held'))
        self.assertGreaterEqual(runner.crossdock_conversions[0][0],seen['stop']+3)
        self.assertIsNone(initial.flow.records['a'].stored_at)

class MixedInboundApproachPreemptionTests(unittest.TestCase):
    def test_empty_approach_cancel_preserves_fifo_head_and_reassigns(self):
        for release in (0,1000):
            with self.subTest(release=release):
                work=Workload((Inbound('a',0,'in1'),),(Outbound('a',release,'out1'),),())
                initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=2,seed=1)))
                runner=FleetMixedConcurrentDispatcher(initial);seen={}
                def request(world,at,shared):
                    robot=next(iter(runner.inbound_jobs));plan=world.table.get(robot);arrival=runner.inbound_jobs[robot][1]
                    segment=next(s for s in plan.trajectory.segments if s.start_time<=at<s.end_time)
                    self.assertLess(segment.end_time,arrival);self.assertGreater(abs(plan.trajectory.velocity_at(at)),0)
                    seen.update(robot=robot,stop=segment.end_time,old_version=plan.version)
                    runner.request_claim_preemption(robot,at)
                    def inspect(current,when,execution):
                        cargo=current.flow.records['a'];self.assertEqual(cargo.state,'AT_INBOUND')
                        self.assertEqual(current.flow.inbound_active['in1'],'a');self.assertIsNone(cargo.reserved_cell)
                        self.assertNotIn(robot,current.flow.inbound_claims);self.assertGreater(current.table.get(robot).version,seen['old_version'])
                        seen['inspected']=True
                    shared.schedule_action(segment.end_time,2,inspect)
                runner.runner.schedule_action(.1,20,request);self.assertEqual(runner.run(),'COMPLETED')
                self.assertTrue(seen.get('inspected'))
                self.assertEqual(runner.cancelled_inbound_claims,[(seen['stop'],seen['robot'],'a')])
                self.assertEqual(initial.flow.records['a'].state,'DEPARTED')
                self.assertGreaterEqual(initial.flow.records['a'].departed_time,release)
                self.assertEqual(initial.flow.records['a'].stored_at is None,release==0)
                histories=[Trajectory(tuple(s for path in runner.paths[r] for s in path.segments),runner.initial_positions[r],0) for r in runner.robots]
                self.assertFalse(analytic_collision(histories[0],histories[1],.475,.475))
    def test_failed_inbound_cancel_keeps_claim_and_retries_at_pickup(self):
        from unittest.mock import patch
        from gridfleet.reservations import ReservationConflict
        work=Workload((Inbound('a',0,'in1'),),(Outbound('a',1000,'out1'),),())
        initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=2,seed=1)))
        runner=FleetMixedConcurrentDispatcher(initial);seen={};original=runner.tx.cancel_inbound_claim
        def guarded(cid,robot,at,**kwargs):
            if at==seen['stop']:
                seen['blocked']=True;raise ReservationConflict('injected unsafe stop')
            return original(cid,robot,at,**kwargs)
        def request(world,at,shared):
            robot=next(iter(runner.inbound_jobs));plan=world.table.get(robot);arrival=runner.inbound_jobs[robot][1]
            stop=next(s.end_time for s in plan.trajectory.segments if s.start_time<=at<s.end_time)
            seen.update(robot=robot,stop=stop,arrival=arrival,version=plan.version,slot=world.flow.records['a'].reserved_cell)
            runner.request_claim_preemption(robot,at)
            def inspect(current,when,execution):
                self.assertTrue(seen.get('blocked'));self.assertEqual(current.table.get(robot).version,seen['version'])
                self.assertEqual(current.flow.inbound_claims[robot],'a');self.assertEqual(current.flow.reservations[seen['slot']],'a')
                seen['inspected']=True
            shared.schedule_action(stop,2,inspect)
        runner.runner.schedule_action(.1,20,request)
        with patch.object(runner.tx,'cancel_inbound_claim',side_effect=guarded):
            self.assertEqual(runner.run(),'COMPLETED')
        self.assertTrue(seen.get('inspected'))
        self.assertEqual(runner.cancelled_inbound_claims[0],(seen['arrival'],seen['robot'],'a'))
        self.assertEqual(initial.flow.records['a'].state,'DEPARTED')

class NaturalMixedTrafficCycleTests(unittest.TestCase):
    def test_real_candidate_cycle_defers_for_future_business_events(self):
        from gridfleet.metrics import cargo_report
        work=Workload((Inbound('a',0,'in1'),Inbound('b',0,'in2')),
            (Outbound('i',0,'out1'),Outbound('j',0,'out2'),Outbound('k',0,'out1'),Outbound('l',0,'out2'),
             Outbound('a',90,'out1'),Outbound('b',90,'out2')),('i','j','k','l'))
        initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=8,seed=6,recovery_fallback_attempts=0)))
        runner=FleetMixedConcurrentDispatcher(initial);self.assertEqual(runner.run(),'STALLED')
        self.assertTrue(any(reason=='deferred until future event' for _,_,reason in runner.traffic_cycles))
        self.assertGreaterEqual(initial.flow.time,90);self.assertGreater(cargo_report(initial.flow).unfinished_outbound,0)
        self.assertTrue(all(c.departed_time is None or c.departed_time>=c.release_time for c in initial.flow.records.values()))
        histories=[Trajectory(tuple(s for path in runner.paths[r] for s in path.segments),runner.initial_positions[r],0) for r in runner.robots]
        for i in range(len(histories)):
            for j in range(i+1,len(histories)):self.assertFalse(analytic_collision(histories[i],histories[j],.475,.475))
        initial.flow.validate()

    def test_recovery_rotates_vehicles_in_real_six_car_run(self):
        self._assert_real_recovery(6)

    def test_recovery_rotates_vehicles_before_inbound_release(self):
        self._assert_real_recovery(4)

    def test_stored_outbound_recovery_four_cars(self):
        self._assert_real_recovery(4,seed=2)

    def test_stored_outbound_recovery_six_cars(self):
        self._assert_real_recovery(6,seed=2)

    def test_recovery_clears_aged_stock_exit_in_eight_car_run(self):
        self._assert_real_recovery(8,seed=5)

    def test_extended_recovery_completes_eight_car_seed_one(self):
        self._assert_real_recovery(8,seed=1)

    def test_extended_recovery_completes_eight_car_seed_three(self):
        self._assert_real_recovery(8,seed=3)

    def test_alternative_yield_recovers_previously_stalled_eight_car_run(self):
        class ObservedFleet(FleetMixedConcurrentDispatcher):
            def __init__(self,initialized):
                self.alternative_orders=0
                super().__init__(initialized)
            def _recovery_target_order(self,robot,start,candidates,positions,at):
                if self._alternative_recovery_active:self.alternative_orders+=1
                return super()._recovery_target_order(robot,start,candidates,positions,at)
        fleet=self._assert_real_recovery(8,seed=7,runner_class=ObservedFleet)
        self.assertGreater(fleet.alternative_orders,0)
        self.assertFalse(fleet._alternative_recovery_active)

    def test_stored_only_recovery_in_eight_car_run(self):
        self._assert_real_recovery(8,seed=8)

    def _assert_real_recovery(self,robot_count,seed=1,runner_class=FleetMixedConcurrentDispatcher):
        from test_fleet_motion import independent_loaded_pallet_collision
        work=Workload((Inbound("a",0,"in1"),Inbound("b",0,"in2")),
            (Outbound("i",0,"out1"),Outbound("j",0,"out2"),Outbound("k",0,"out1"),Outbound("l",0,"out2"),
             Outbound("a",90,"out1"),Outbound("b",90,"out2")),("i","j","k","l"))
        initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=robot_count,seed=seed)))
        runner=runner_class(initial)
        self.assertEqual(runner.run(),"COMPLETED")
        self.assertGreaterEqual(len({move[1] for move in runner.repositions}),2)
        histories={r:Trajectory(tuple(s for path in runner.paths[r] for s in path.segments),runner.initial_positions[r],0) for r in runner.robots}
        for i,r in enumerate(runner.robots):
            for other in runner.robots[i+1:]:self.assertFalse(analytic_collision(histories[r],histories[other],.475,.475))
        loaded=[(cid,robot,pickup,end) for cid,robot,_,_,pickup,end in runner.inbound_intervals+runner.task_intervals]
        loaded.extend((cid,robot,at,end) for at,robot,cid,end in runner.crossdock_conversions)
        for cid,robot,start,end in loaded:
            for pallet in initial.inventory_timeline.intervals:
                if pallet.cargo_id!=cid:
                    self.assertFalse(independent_loaded_pallet_collision(histories[robot],pallet.cell,max(start,pallet.start),min(end,pallet.end)))
        self.assertTrue(all(c.departed_time is None or c.departed_time>=c.release_time for c in initial.flow.records.values()))
        self.assertTrue(all(m.battery.remaining_wh>=m.config.energy_reserve*m.battery.capacity_wh for m in initial.clock.meters.values()))
        initial.flow.validate()
        return runner

    def test_atomic_storage_drop_blocks_new_outbound_work(self):
        from test_fleet_motion import independent_loaded_pallet_collision
        class AlternativeRecovery(FleetMixedConcurrentDispatcher):
            def _recovery_robot_order(self,positions,at):
                flow=self.clock.flow
                if any(cid is not None and at>=flow.records[cid].release_time for cid in flow.inbound_active.values()):
                    return super()._recovery_robot_order(positions,at)
                targets=[c.cell for c in flow.records.values() if c.state=="STORED" and at>=c.release_time]
                if not targets:return super()._recovery_robot_order(positions,at)
                recent=self.repositions[-self._reposition_attempts:] if self._reposition_attempts else ()
                return tuple(sorted(self.robots,key=lambda r:(sum(x[1]==r for x in recent),min(abs(positions[r][0]-x)+abs(positions[r][1]-y) for x,y in targets),r)))
        work=Workload((Inbound("a",0,"in1"),Inbound("b",0,"in2")),
            (Outbound("i",0,"out1"),Outbound("j",0,"out2"),Outbound("k",0,"out1"),Outbound("l",0,"out2"),
             Outbound("a",90,"out1"),Outbound("b",90,"out2")),("i","j","k","l"))
        initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=6,seed=5)))
        runner=AlternativeRecovery(initial);self.assertIn(runner.run(),("COMPLETED","STALLED"))
        stored=initial.flow.records["a"].stored_at
        self.assertIsNotNone(stored)
        self.assertTrue(any(at==stored for at,_,_ in runner.assignments))
        histories={r:Trajectory(tuple(s for path in runner.paths[r] for s in path.segments),runner.initial_positions[r],0) for r in runner.robots}
        for i,r in enumerate(runner.robots):
            for other in runner.robots[i+1:]:self.assertFalse(analytic_collision(histories[r],histories[other],.475,.475))
        loaded=[(cid,robot,pickup,end) for cid,robot,_,_,pickup,end in runner.inbound_intervals+runner.task_intervals]
        loaded.extend((cid,robot,at,end) for at,robot,cid,end in runner.crossdock_conversions)
        for cid,robot,start,end in loaded:
            for pallet in initial.inventory_timeline.intervals:
                if pallet.cargo_id!=cid:
                    self.assertFalse(independent_loaded_pallet_collision(histories[robot],pallet.cell,max(start,pallet.start),min(end,pallet.end)))
        self.assertTrue(all(c.departed_time is None or c.departed_time>=c.release_time for c in initial.flow.records.values()))
        self.assertTrue(all(m.battery.remaining_wh>=m.config.energy_reserve*m.battery.capacity_wh for m in initial.clock.meters.values()))
        initial.flow.validate()

class MixedClearanceOrderingTests(unittest.TestCase):
    def test_inbound_wait_starts_ready_outbound_actions_in_same_batch(self):
        from test_fleet_motion import independent_loaded_pallet_collision
        class ObservedFleet(FleetMixedConcurrentDispatcher):
            def __init__(self,initialized):
                self.clearance_cases=[];super().__init__(initialized)
            def _start_ready_outbound(self,world,at,runner):
                waiting=any(x.state=="CARRIED_INBOUND" and x.robot not in runner.members for x in world.flow.records.values())
                delivery=any(x.state=="CARRIED_OUTBOUND" and x.robot not in runner.members for x in world.flow.records.values())
                approach=any(robot not in runner.members and at>=item[1] for robot,item in self.claims.items())
                if waiting and (delivery or approach):self.clearance_cases.append((at,delivery,approach))
                return super()._start_ready_outbound(world,at,runner)
        for case in (0,10,11,20):
            with self.subTest(case=case):
                n=2+case%5;seed=1+case//5;a=case%4*5;b=(case*3%5)*7
                r=(0,10+case%3*10,30+case%4*10,60+case%3*10)
                work=Workload((Inbound("a",a,"in1"),Inbound("b",b,"in2")),
                    (Outbound("i",r[0],"out1"),Outbound("j",r[1],"out2"),Outbound("k",r[1],"out1"),Outbound("l",r[2],"out2"),
                     Outbound("a",r[2],"out1"),Outbound("b",r[3],"out2")),("i","j","k","l"))
                # This fixture depends on the historical recovery search order
                # to exercise simultaneous carrier and outbound clearance.
                initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=n,seed=seed,max_local_recovery_attempts=5)))
                fleet=ObservedFleet(initial);status=fleet.run()
                self.assertIn(status,("COMPLETED","STALLED"));self.assertTrue(fleet.clearance_cases)
                self.assertEqual(status,"COMPLETED")
                histories={robot:Trajectory(tuple(s for path in fleet.paths[robot] for s in path.segments),fleet.initial_positions[robot],0) for robot in fleet.robots}
                for i,robot in enumerate(fleet.robots):
                    for other in fleet.robots[i+1:]:self.assertFalse(analytic_collision(histories[robot],histories[other],.475,.475))
                loaded=[(cid,robot,pickup,end) for cid,robot,_,_,pickup,end in fleet.inbound_intervals+fleet.task_intervals]
                loaded.extend((cid,robot,at,end) for at,robot,cid,end in fleet.crossdock_conversions)
                for cid,robot,start,end in loaded:
                    for pallet in initial.inventory_timeline.intervals:
                        if pallet.cargo_id!=cid:self.assertFalse(independent_loaded_pallet_collision(histories[robot],pallet.cell,max(start,pallet.start),min(end,pallet.end)))
                self.assertTrue(all(c.departed_time is None or c.departed_time>=c.release_time for c in initial.flow.records.values()))
                self.assertTrue(all(m.battery.remaining_wh>=m.config.energy_reserve*m.battery.capacity_wh for m in initial.clock.meters.values()))
                initial.flow.validate()

class MixedZeroDurationTests(unittest.TestCase):
    def test_zero_duration_operations_and_zero_idle_power_run_safely(self):
        work=Workload((Inbound("a",0,"in1"),),(Outbound("i",0,"out1"),Outbound("a",50,"out2")),("i",))
        for options in ({"lift_time":0,"drop_time":0,"outbound_processing_time":0,"direction_change_time":0},{"idle_power":0}):
            with self.subTest(options=options):
                initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=2,seed=1,**options)))
                fleet=FleetMixedConcurrentDispatcher(initial);self.assertEqual(fleet.run(),"COMPLETED")
                histories=[Trajectory(tuple(s for path in fleet.paths[robot] for s in path.segments),fleet.initial_positions[robot],0) for robot in fleet.robots]
                self.assertFalse(analytic_collision(histories[0],histories[1],.475,.475))
                self.assertTrue(all(c.state=="DEPARTED" and c.departed_time>=c.release_time for c in initial.flow.records.values()))
                self.assertTrue(all(m.battery.remaining_wh>=m.config.energy_reserve*m.battery.capacity_wh for m in initial.clock.meters.values()))
                initial.flow.validate()

class EmptyMixedWorkloadTests(unittest.TestCase):
    def test_empty_workload_reaches_terminal_and_reports_no_samples(self):
        from gridfleet.metrics import cargo_report
        for soc in (1,.19):
            with self.subTest(soc=soc):
                config=ScenarioConfig(robot_count=1,seed=1,initial_soc=soc)
                initial=initialize(Scenario.create(MAP,Workload((),(),()),config))
                fleet=FleetMixedConcurrentDispatcher(initial);self.assertEqual(fleet.run(),"COMPLETED")
                report=cargo_report(initial.flow)
                self.assertEqual((report.planned_inbound,report.planned_outbound,report.unfinished_outbound),(0,0,0))
                self.assertIsNone(report.inbound_rejection_rate);self.assertIsNone(report.outbound_completion_rate)
                self.assertIsNone(report.mean_inbound_response_s);self.assertIsNone(report.mean_outbound_response_s)
                self.assertFalse(initial.flow.inventory);self.assertFalse(initial.flow.reservations)
                if soc==1:self.assertEqual(initial.flow.time,0)
                else:
                    self.assertEqual(len(fleet.charge_runner.sessions),1)
                    _,_,start,end,before,after=fleet.charge_runner.sessions[0]
                    self.assertAlmostEqual(after-before,config.charging_power*(end-start)/3600,places=7)
                self.assertTrue(all(m.battery.remaining_wh>=config.energy_reserve*m.battery.capacity_wh for m in initial.clock.meters.values()))
                initial.flow.validate()

class MixedChargingSafetyTests(unittest.TestCase):
    def test_insufficient_queue_wait_budget_fails_before_draining_battery(self):
        work=Workload((Inbound("a",0,"in1"),Inbound("b",5,"in2")),
            (Outbound("i",0,"out1"),Outbound("j",30,"out2"),Outbound("a",80,"out1"),Outbound("b",90,"out2")),("i","j"))
        config=ScenarioConfig(robot_count=3,seed=1,initial_soc=.19,idle_power=50)
        initial=initialize(Scenario.create(MAP,work,config));fleet=FleetMixedConcurrentDispatcher(initial)
        before={r:m.battery.remaining_wh for r,m in initial.clock.meters.items()}
        with self.assertRaisesRegex(ValueError,"no charger safely reachable with conservative waiting energy"):
            fleet.run()
        self.assertEqual(fleet.runner.engine.status,"FAILED")
        failure=fleet.runner.engine.failure
        self.assertIn("no charger safely reachable",failure)
        for field in ("robot=", "time=", "cell=", "remaining_wh=", "reserve_wh=", "queue_lengths=", "estimated_wait_seconds="):
            self.assertIn(field,failure)
        self.assertEqual(initial.flow.time,0);self.assertEqual(fleet.charge_runner.sessions,[])
        self.assertEqual({r:m.battery.remaining_wh for r,m in initial.clock.meters.items()},before)
        self.assertTrue(all(wh>=config.energy_reserve*config.battery_capacity_wh for wh in before.values()))
        self.assertEqual(set(initial.flow.inventory.values()),{"i","j"});initial.flow.validate()

class MixedZeroCapacityQueueTests(unittest.TestCase):
    def test_direct_admissions_and_overflow_have_real_events_and_counts(self):
        from gridfleet.metrics import cargo_report
        work=Workload((Inbound("a",0,"in1"),Inbound("b",0,"in1"),Inbound("c",100,"in1")),
            (Outbound("a",0,"out1"),Outbound("b",0,"out1"),Outbound("c",100,"out2")),())
        initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=2,seed=1,inbound_queue_capacity=0)))
        fleet=FleetMixedConcurrentDispatcher(initial);self.assertEqual(fleet.run(),"COMPLETED")
        events=fleet.workload_events.events
        self.assertEqual([event for event in events if event[1]=="ADMIT"],[(0,"ADMIT","a"),(100,"ADMIT","c")])
        self.assertEqual(initial.flow.records["b"].reason,"inbound queue capacity exceeded")
        report=cargo_report(initial.flow)
        self.assertEqual((report.planned_inbound,report.rejected_inbound,report.planned_outbound,report.completed_outbound,report.failed_outbound),(3,1,3,2,1))
        self.assertEqual(report.failure_reasons,(("b","inbound queue capacity exceeded"),))
        histories=[Trajectory(tuple(s for path in fleet.paths[r] for s in path.segments),fleet.initial_positions[r],0) for r in fleet.robots]
        self.assertFalse(analytic_collision(histories[0],histories[1],.475,.475))
        self.assertTrue(all(c.departed_time is None or c.departed_time>=c.release_time for c in initial.flow.records.values()))
        initial.flow.validate()

class MixedAssignmentStrategyTests(unittest.TestCase):
    def test_nearest_and_hungarian_execute_real_mixed_work(self):
        from test_fleet_motion import independent_loaded_pallet_collision
        work=Workload((Inbound("a",0,"in1"),Inbound("b",5,"in2")),
            (Outbound("i",0,"out1"),Outbound("j",30,"out2"),Outbound("a",80,"out1"),Outbound("b",90,"out2")),("i","j"))
        for strategy in ("hungarian","nearest"):
            with self.subTest(strategy=strategy):
                initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=3,seed=2,assignment=strategy)))
                fleet=FleetMixedConcurrentDispatcher(initial);self.assertEqual(fleet.run(),"COMPLETED")
                self.assertTrue(fleet.assignments);self.assertTrue(fleet.inbound_assignments or fleet.crossdock_assignments)
                histories={r:Trajectory(tuple(s for p in fleet.paths[r] for s in p.segments),fleet.initial_positions[r],0) for r in fleet.robots}
                for i,r in enumerate(fleet.robots):
                    for other in fleet.robots[i+1:]:self.assertFalse(analytic_collision(histories[r],histories[other],.475,.475))
                loaded=[(cid,r,pickup,end) for cid,r,_,_,pickup,end in fleet.inbound_intervals+fleet.task_intervals]
                loaded.extend((cid,r,at,end) for at,r,cid,end in fleet.crossdock_conversions)
                for cid,r,start,end in loaded:
                    for pallet in initial.inventory_timeline.intervals:
                        if pallet.cargo_id!=cid:self.assertFalse(independent_loaded_pallet_collision(histories[r],pallet.cell,max(start,pallet.start),min(end,pallet.end)))
                self.assertTrue(all(c.state=="DEPARTED" and c.departed_time>=c.release_time for c in initial.flow.records.values()))
                self.assertTrue(all(m.battery.remaining_wh>=m.config.energy_reserve*m.battery.capacity_wh for m in initial.clock.meters.values()))
                initial.flow.validate()

class MixedPerPortQueueTests(unittest.TestCase):
    def test_per_port_capacities_and_fifo_preserve_rejection_denominator(self):
        from gridfleet.metrics import cargo_report
        inbound=tuple(Inbound(cid,0,port) for cid,port in (("a","in1"),("b","in2"),("c","in1"),("d","in2")))
        outbound=tuple(Outbound(cid,80,"out1" if i%2==0 else "out2") for i,cid in enumerate(("a","b","c","d")))
        config=ScenarioConfig(robot_count=2,seed=1,inbound_queue_capacity=None,inbound_queue_capacities=(("in1",0),("in2",1)))
        initial=initialize(Scenario.create(MAP,Workload(inbound,outbound,()),config));fleet=FleetMixedConcurrentDispatcher(initial)
        self.assertEqual(fleet.run(),"COMPLETED")
        self.assertEqual([cid for _,kind,cid in fleet.workload_events.events if kind=="ADMIT"], ["a","b","d"])
        self.assertEqual(initial.flow.records["c"].reason,"inbound queue capacity exceeded")
        report=cargo_report(initial.flow)
        self.assertEqual((report.planned_inbound,report.rejected_inbound,report.planned_outbound,report.completed_outbound,report.failed_outbound),(4,1,4,3,1))
        histories=[Trajectory(tuple(s for p in fleet.paths[r] for s in p.segments),fleet.initial_positions[r],0) for r in fleet.robots]
        self.assertFalse(analytic_collision(histories[0],histories[1],.475,.475))
        self.assertTrue(all(c.departed_time is None or c.departed_time>=c.release_time for c in initial.flow.records.values()))
        initial.flow.validate()

class MixedStorageRetargetTests(unittest.TestCase):
    def test_real_optimized_retarget_and_atomic_failure_rollback(self):
        from unittest.mock import patch
        from test_fleet_motion import independent_loaded_pallet_collision
        work=Workload((Inbound("a",0,"in1"),),(Outbound("a",1000,"out1"),),())
        for fail in (False,True):
            with self.subTest(fail=fail):
                initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=2,seed=1)))
                fleet=FleetMixedConcurrentDispatcher(initial);seen={}
                def observe(world,at,shared):
                    cargo=world.flow.records["a"]
                    if cargo.state!="CARRIED_INBOUND" or cargo.robot not in shared.members or seen:return
                    robot=cargo.robot;end=world.table.get(robot).trajectory.end_time;seen["scheduled"]=end
                    with self.assertRaisesRegex(ValueError,"stopped inbound carrier"):
                        fleet.request_inbound_retarget(robot,at)
                    def request(current,when,execution):
                        item=current.flow.records["a"];old=item.reserved_cell;old_plan=current.table.get(robot)
                        energy=current.meters[robot].battery.remaining_wh;versions=dict(execution.engine.versions)
                        if fail:
                            with patch.object(fleet,"_refresh_idle_energy",side_effect=ValueError("injected unsafe idle budget")):
                                with self.assertRaisesRegex(ValueError,"injected unsafe idle budget"):
                                    fleet.request_inbound_retarget(robot,when)
                            self.assertEqual(current.table.get(robot),old_plan)
                            self.assertEqual(current.flow.records["a"].reserved_cell,old)
                            self.assertEqual(current.flow.carriers[robot],"a")
                            self.assertEqual(current.meters[robot].battery.remaining_wh,energy)
                            self.assertEqual(execution.engine.versions,versions)
                            self.assertNotIn(robot,execution.members);seen["new"]=old
                        else:
                            new=fleet.request_inbound_retarget(robot,when);self.assertNotEqual(new,old)
                            self.assertEqual(current.flow.carriers[robot],"a")
                            self.assertEqual(current.flow.reservations,{new:"a"})
                            self.assertNotIn(old,current.flow.inventory);seen["new"]=new
                        seen["old"]=old
                    shared.schedule_action(end,10,request)
                fleet.runner.add_after_batch(observe);self.assertEqual(fleet.run(),"COMPLETED")
                self.assertIn("new",seen);self.assertEqual(len(fleet.storage_retargets),0 if fail else 1)
                pallet=next(p for p in initial.inventory_timeline.intervals if p.cargo_id=="a")
                self.assertEqual(pallet.cell,seen["new"]);self.assertEqual(initial.flow.records["a"].state,"DEPARTED")
                histories={r:Trajectory(tuple(s for path in fleet.paths[r] for s in path.segments),fleet.initial_positions[r],0) for r in fleet.robots}
                self.assertFalse(analytic_collision(histories[fleet.robots[0]],histories[fleet.robots[1]],.475,.475))
                for cid,r,_,_,pickup,end in fleet.inbound_intervals:
                    for other in initial.inventory_timeline.intervals:
                        if other.cargo_id!=cid:self.assertFalse(independent_loaded_pallet_collision(histories[r],other.cell,max(pickup,other.start),min(end,other.end)))
                self.assertTrue(all(m.battery.remaining_wh>=m.config.energy_reserve*m.battery.capacity_wh for m in initial.clock.meters.values()))
                self.assertGreaterEqual(initial.flow.records["a"].departed_time,1000);initial.flow.validate()

class AutomaticStorageRetargetTests(unittest.TestCase):
    def make_fleet(self):
        work=Workload((Inbound("a",0,"in1"),),(Outbound("a",1000,"out1"),),())
        initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=2,seed=1)))
        return initial,FleetMixedConcurrentDispatcher(initial)
    def test_blocked_unload_triggers_real_optimized_retarget(self):
        from unittest.mock import patch
        initial,fleet=self.make_fleet();original=fleet.tx.begin_storage_drop;blocked=[]
        def deny_first(cid,robot,at,**kwargs):
            if not blocked:
                cargo=initial.flow.records[cid];blocked.append((at,robot,cargo.reserved_cell))
                self.assertEqual(initial.flow.carriers[robot],cid)
                raise StorageDropBlocked("unload revalidation failed: injected temporary conflict")
            return original(cid,robot,at,**kwargs)
        with patch.object(fleet.tx,"begin_storage_drop",side_effect=deny_first):
            self.assertEqual(fleet.run(),"COMPLETED")
        self.assertEqual(len(blocked),1);self.assertEqual(len(fleet.storage_retargets),1)
        at,robot,cid,old,new,station=fleet.storage_retargets[0]
        self.assertEqual((at,robot,old),blocked[0]);self.assertNotEqual(old,new)
        self.assertEqual(next(p.cell for p in initial.inventory_timeline.intervals if p.cargo_id==cid),new)
        self.assertEqual(initial.flow.records[cid].state,"DEPARTED");self.assertGreaterEqual(initial.flow.records[cid].departed_time,1000)
        histories=[Trajectory(tuple(s for p in fleet.paths[r] for s in p.segments),fleet.initial_positions[r],0) for r in fleet.robots]
        self.assertFalse(analytic_collision(histories[0],histories[1],.475,.475))
        self.assertTrue(all(m.battery.remaining_wh>=m.config.energy_reserve*m.battery.capacity_wh for m in initial.clock.meters.values()))
        initial.flow.validate()
    def test_no_safe_retarget_preserves_carrier_and_original_reservation(self):
        from unittest.mock import patch
        initial,fleet=self.make_fleet();blocked=[]
        def deny_drop(cid,robot,at,**kwargs):
            blocked.append((cid,robot,initial.flow.records[cid].reserved_cell,initial.clock.table.get(robot)))
            raise StorageDropBlocked("unload revalidation failed: injected conflict")
        with patch.object(fleet.tx,"begin_storage_drop",side_effect=deny_drop), patch.object(fleet.tx,"search_and_retarget_inbound",side_effect=ValueError("no safe candidate")):
            with self.assertRaisesRegex(ValueError,"safe retarget unavailable"):
                fleet.run()
        cid,robot,cell,plan=blocked[0]
        self.assertEqual(fleet.runner.engine.status,"FAILED");self.assertEqual(initial.flow.carriers,{robot:cid})
        self.assertEqual(initial.flow.reservations,{cell:cid});self.assertEqual(initial.clock.table.get(robot),plan)
        self.assertEqual(fleet.storage_retargets,[]);self.assertEqual(initial.flow.inventory,{})
        self.assertGreaterEqual(initial.clock.meters[robot].battery.remaining_wh,25);initial.flow.validate()

    def test_repeated_storage_conflicts_stop_after_configured_retarget_limit(self):
        from unittest.mock import patch
        work=Workload((Inbound("a",0,"in1"),),(Outbound("a",1000,"out1"),),())
        config=ScenarioConfig(robot_count=2,seed=1,max_local_recovery_attempts=2)
        initial=initialize(Scenario.create(MAP,work,config));fleet=FleetMixedConcurrentDispatcher(initial)
        with patch.object(fleet.tx,"begin_storage_drop",side_effect=StorageDropBlocked("unload revalidation failed: injected persistent conflict")):
            with self.assertRaisesRegex(ValueError,"bounded automatic storage retarget attempts exhausted"):
                fleet.run()
        self.assertEqual(len(fleet.storage_retargets),2);self.assertEqual(fleet.auto_storage_retarget_attempts["a"],2)
        cargo=initial.flow.records["a"];self.assertEqual(cargo.state,"CARRIED_INBOUND")
        self.assertEqual(initial.flow.carriers[cargo.robot],"a");self.assertEqual(initial.flow.reservations[cargo.reserved_cell],"a")
        self.assertEqual(initial.flow.inventory,{});self.assertGreaterEqual(initial.clock.meters[cargo.robot].battery.remaining_wh,25)
        initial.flow.validate()

    def test_blocked_unload_waits_for_real_inflight_vehicle(self):
        from unittest.mock import patch
        work=Workload((Inbound("a",10,"in1"),Inbound("b",7,"in2")),
            (Outbound("i",0,"out1"),Outbound("j",30,"out2"),Outbound("k",30,"out1"),Outbound("l",50,"out2"),
             Outbound("a",50,"out1"),Outbound("b",80,"out2")),("i","j","k","l"))
        initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=4,seed=1)))
        fleet=FleetMixedConcurrentDispatcher(initial);original=fleet.tx.begin_storage_drop;blocked=[];observed=[]
        def deny_first(cid,robot,at,**kwargs):
            if not blocked and fleet.runner.members:
                cargo=initial.flow.records[cid];blocked.append((cid,robot,at,cargo.reserved_cell))
                raise StorageDropBlocked("new pallet conflicts with an existing vehicle reservation")
            return original(cid,robot,at,**kwargs)
        def observe(world,at,shared):
            if not blocked or at!=blocked[0][2]:return
            cid,robot,_,cell=blocked[0];cargo=world.flow.records[cid]
            self.assertEqual(cargo.state,"CARRIED_INBOUND");self.assertEqual(cargo.robot,robot)
            self.assertEqual(world.flow.reservations[cell],cid);self.assertEqual(world.meters[robot].state,"WAIT")
            self.assertTrue(shared.members);observed.append(at)
        fleet.runner.add_after_batch(observe)
        with patch.object(fleet.tx,"begin_storage_drop",side_effect=deny_first):
            self.assertIn(fleet.run(),("COMPLETED","STALLED"))
        self.assertTrue(blocked);self.assertTrue(observed)
        histories={r:Trajectory(tuple(s for p in fleet.paths[r] for s in p.segments),fleet.initial_positions[r],0) for r in fleet.robots}
        for i,r in enumerate(fleet.robots):
            for other in fleet.robots[i+1:]:self.assertFalse(analytic_collision(histories[r],histories[other],.475,.475))
        self.assertTrue(all(c.departed_time is None or c.departed_time>=c.release_time for c in initial.flow.records.values()))
        self.assertTrue(all(m.battery.remaining_wh>=m.config.energy_reserve*m.battery.capacity_wh for m in initial.clock.meters.values()))
        initial.flow.validate()

    def test_energy_error_does_not_trigger_automatic_retarget(self):
        from unittest.mock import patch
        initial,fleet=self.make_fleet()
        with patch.object(fleet.tx,"begin_storage_drop",side_effect=ValueError("energy budget does not permit storage drop")):
            with self.assertRaisesRegex(ValueError,"energy budget does not permit storage drop"):
                fleet.run()
        cargo=initial.flow.records["a"]
        self.assertEqual(fleet.runner.engine.status,"FAILED");self.assertEqual(fleet.storage_retargets,[])
        self.assertEqual(fleet.auto_storage_retarget_attempts,{})
        self.assertEqual(initial.flow.carriers[cargo.robot],"a");self.assertEqual(initial.flow.reservations[cargo.reserved_cell],"a")
        initial.flow.validate()

class RetargetConcurrentArrivalTests(unittest.TestCase):
    def test_new_inbound_arrives_during_real_retarget_motion(self):
        from test_fleet_motion import independent_loaded_pallet_collision
        work=Workload((Inbound("a",0,"in1"),Inbound("b",23,"in2")),(Outbound("a",1000,"out1"),Outbound("b",1001,"out2")),())
        initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=2,seed=1)))
        fleet=FleetMixedConcurrentDispatcher(initial);seen={}
        def observe(world,at,shared):
            cargo=world.flow.records["a"]
            if cargo.state!="CARRIED_INBOUND" or cargo.robot not in shared.members or seen:return
            robot=cargo.robot;end=world.table.get(robot).trajectory.end_time;seen["scheduled"]=end
            def retarget(current,when,execution):
                new=fleet.request_inbound_retarget(robot,when)
                seen.update(robot=robot,start=when,end=current.table.get(robot).trajectory.end_time,cell=new)
            shared.schedule_action(end,10,retarget)
        fleet.runner.add_after_batch(observe);self.assertEqual(fleet.run(),"COMPLETED")
        self.assertLess(seen["start"],23);self.assertLess(23,seen["end"])
        self.assertTrue(any(at==23 and r!=seen["robot"] and cid=="b" for at,r,cid,_ in fleet.inbound_assignments))
        self.assertEqual(next(p.cell for p in initial.inventory_timeline.intervals if p.cargo_id=="a"),seen["cell"])
        histories={r:Trajectory(tuple(s for p in fleet.paths[r] for s in p.segments),fleet.initial_positions[r],0) for r in fleet.robots}
        self.assertFalse(analytic_collision(histories[fleet.robots[0]],histories[fleet.robots[1]],.475,.475))
        loaded=[(cid,r,pickup,end) for cid,r,_,_,pickup,end in fleet.inbound_intervals+fleet.task_intervals]
        loaded.extend((cid,r,at,end) for at,r,cid,end in fleet.crossdock_conversions)
        for cid,r,start,end in loaded:
            for pallet in initial.inventory_timeline.intervals:
                if pallet.cargo_id!=cid:self.assertFalse(independent_loaded_pallet_collision(histories[r],pallet.cell,max(start,pallet.start),min(end,pallet.end)))
        self.assertTrue(all(c.state=="DEPARTED" and c.departed_time>=c.release_time for c in initial.flow.records.values()))
        self.assertTrue(all(m.battery.remaining_wh>=m.config.energy_reserve*m.battery.capacity_wh for m in initial.clock.meters.values()))
        initial.flow.validate()

    def test_pause_during_retarget_matches_uninterrupted_real_run(self):
        work=Workload((Inbound("a",0,"in1"),Inbound("b",23,"in2")),(Outbound("a",1000,"out1"),Outbound("b",1001,"out2")),())
        results=[]
        for paused in (False,True):
            initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=2,seed=1)))
            fleet=FleetMixedConcurrentDispatcher(initial);seen={}
            def observe(world,at,shared):
                cargo=world.flow.records["a"]
                if cargo.state!="CARRIED_INBOUND" or cargo.robot not in shared.members or seen:return
                robot=cargo.robot;end=world.table.get(robot).trajectory.end_time;seen["scheduled"]=end
                def retarget(current,when,execution):
                    fleet.request_inbound_retarget(robot,when);seen["end"]=current.table.get(robot).trajectory.end_time
                shared.schedule_action(end,10,retarget)
            fleet.runner.add_after_batch(observe)
            fleet.runner.schedule_action(23.2,20,(lambda world,at,shared:shared.engine.pause()) if paused else (lambda world,at,shared:None))
            if paused:
                self.assertEqual(fleet.run(),"PAUSED");self.assertLess(23.2,seen["end"])
                before=tuple((r,m.battery.remaining_wh,m.state) for r,m in sorted(initial.clock.meters.items()))
                with self.assertRaises(ValueError):fleet.run()
                self.assertEqual(initial.flow.time,23.2)
                self.assertEqual(before,tuple((r,m.battery.remaining_wh,m.state) for r,m in sorted(initial.clock.meters.items())))
                fleet.runner.engine.resume()
            self.assertEqual(fleet.run(),"COMPLETED")
            events=tuple((e.time,e.kind,e.entity,e.version) for e in fleet.runner.engine.processed if e.kind!="WORLD_ACTION")
            energy=tuple((r,m.battery.remaining_wh,m.state_seconds,m.empty_distance_m,m.loaded_distance_m) for r,m in sorted(initial.clock.meters.items()))
            results.append((fleet.storage_retargets,fleet.inbound_assignments,fleet.assignments,fleet.paths,events,energy,
                            tuple(initial.inventory_timeline.intervals),tuple(initial.flow.records.values())))
        self.assertEqual(results[0],results[1])

class MixedRectangularVehicleTests(unittest.TestCase):
    def test_loaded_footprint_does_not_rotate_across_both_axes(self):
        work=Workload((Inbound("a",0,"in1"),),(Outbound("i",0,"out1"),Outbound("a",200,"out2")),("i",))
        config=ScenarioConfig(robot_count=2,seed=1,robot_length=.6,robot_width=.8,pallet_length=.75,pallet_width=.85)
        initial=initialize(Scenario.create(MAP,work,config));fleet=FleetMixedConcurrentDispatcher(initial);observed=[]
        def observe(world,at,shared):
            for robot,cid in world.flow.carriers.items():
                plan=world.table.get(robot)
                axes={0 if s.start[0]!=s.end[0] else 1 for s in plan.trajectory.segments}
                observed.append((plan.half_row,plan.half_col,axes))
        fleet.runner.add_after_batch(observe);self.assertEqual(fleet.run(),"COMPLETED")
        self.assertTrue(observed);self.assertEqual(set.union(*(axes for _,_,axes in observed)),{0,1})
        self.assertTrue(all(abs(row-.425)<1e-12 and abs(col-.475)<1e-12 for row,col,_ in observed))
        histories=[Trajectory(tuple(s for p in fleet.paths[r] for s in p.segments),fleet.initial_positions[r],0) for r in fleet.robots]
        self.assertFalse(analytic_collision(histories[0],histories[1],.475,.475))
        self.assertTrue(all(c.state=="DEPARTED" and c.departed_time>=c.release_time for c in initial.flow.records.values()))
        self.assertTrue(all(m.battery.remaining_wh>=config.energy_reserve*config.battery_capacity_wh for m in initial.clock.meters.values()))
        initial.flow.validate()
