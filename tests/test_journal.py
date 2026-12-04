"""Recorded snapshots and analytic motion must match the live engine."""
from dataclasses import asdict
import json
import unittest

from gridfleet.config import ScenarioConfig
from gridfleet.fleet_mixed_concurrent import FleetMixedConcurrentDispatcher
from gridfleet.initialize import initialize
from gridfleet.journal import RunJournal,open_journal,seal_journal
from gridfleet.scenario import Scenario
from gridfleet.traffic_view import live_reservations
from gridfleet.workload import Inbound,Outbound,Workload
from test_fleet_mixed import MAP


class JournalTests(unittest.TestCase):
    def run_recorded(self,initial_soc):
        work=Workload((Inbound("new",0,"in1"),),(Outbound("initial",0,"out1"),Outbound("new",200,"out2")),("initial",))
        scenario=Scenario.create(MAP,work,ScenarioConfig(robot_count=2,seed=1,initial_soc=initial_soc))
        world=initialize(scenario);fleet=FleetMixedConcurrentDispatcher(world)
        boundary={};between=[]
        def capture(clock,at,runner):
            boundary[at]={"cargo":json.loads(json.dumps({cid:asdict(item) for cid,item in clock.flow.records.items()})),
                          "robots":{r:(m.state,clock.table.get(r).trajectory.position_at(at),m.battery.remaining_wh)
                                    for r,m in clock.meters.items()},
                          "carriers":dict(clock.flow.carriers),"traffic":live_reservations(clock.table)}
        fleet.runner.add_batch_finalizer(capture)
        journal=RunJournal(scenario,fleet.runner)
        advance=fleet.runner.engine.advance
        def capture_between(before,after):
            mid=(before+after)/2;clock=fleet.clock
            between.append((mid,{r:(m.state,clock.table.get(r).trajectory.position_at(mid),m.preview_at(mid).remaining_wh)
                                 for r,m in clock.meters.items()},
                            json.loads(json.dumps({cid:asdict(item) for cid,item in clock.flow.records.items()}))))
            advance(before,after)
        fleet.runner.engine.advance=capture_between
        self.assertEqual(fleet.run(),"COMPLETED")
        envelope=json.loads(json.dumps(journal.finish()))
        return envelope,boundary,between

    def test_event_boundaries_and_midpoints_match_real_engine(self):
        for initial_soc in (1.0,.19):
            with self.subTest(initial_soc=initial_soc):
                envelope,boundary,between=self.run_recorded(initial_soc)
                replay=open_journal(envelope)
                self.assertTrue(envelope["payload"]["events"])
                for at,expected in boundary.items():
                    actual=replay.seek(at)
                    self.assertEqual(actual["cargo"],expected["cargo"])
                    self.assertEqual(actual["carriers"],expected["carriers"])
                    self.assertEqual(actual["trafficReservations"],expected["traffic"])
                    snap=replay.snapshots[__import__("bisect").bisect_right(replay.times,at)-1]
                    self.assertEqual(actual["lastSeq"],snap["eventCount"]-1)
                    for robot,(state,position,energy) in expected["robots"].items():
                        self.assertEqual(actual["robots"][robot]["trajectory"],asdict(replay.trajectories[snap["robots"][robot]["trajectory"]]))
                        self.assertEqual(actual["robots"][robot]["state"],state)
                        for a,b in zip(actual["robots"][robot]["position"],position):self.assertAlmostEqual(a,b,places=9)
                        self.assertAlmostEqual(actual["robots"][robot]["remainingWh"],energy,places=9)
                self.assertTrue(between)
                for at,robots,cargo in between:
                    actual=replay.seek(at);self.assertEqual(actual["cargo"],cargo)
                    for robot,(state,position,energy) in robots.items():
                        self.assertEqual(actual["robots"][robot]["state"],state)
                        for a,b in zip(actual["robots"][robot]["position"],position):self.assertAlmostEqual(a,b,places=9)
                        self.assertAlmostEqual(actual["robots"][robot]["remainingWh"],energy,places=9)
                if initial_soc<.2:
                    self.assertTrue(any(any(r["state"]=="CHARGING" for r in snap["robots"].values())
                                        for snap in envelope["payload"]["snapshots"]))

    def test_workload_details_match_actual_processed_business_events(self):
        work=Workload((Inbound('new',0,'in1'),),(Outbound('initial',0,'out1'),Outbound('new',200,'out2')),('initial',))
        scenario=Scenario.create(MAP,work,ScenarioConfig(robot_count=2,seed=1))
        fleet=FleetMixedConcurrentDispatcher(initialize(scenario));journal=RunJournal(scenario,fleet.runner)
        self.assertEqual(fleet.run(),'COMPLETED');envelope=journal.finish()
        details=[(event['time'],event['detail']['kind'],event['detail']['payload']['cargoId'])
                 for event in envelope['payload']['events'] if 'detail' in event and event['detail']['kind'] in ('ARRIVE','RELEASE','DEPART')]
        expected=[(at,kind,cargo) for at,kind,cargo in fleet.workload_events.events if kind in ('ARRIVE','RELEASE','DEPART')]
        self.assertEqual(details,expected)
        ports={x.cargo_id:x.outbound_port for x in work.outbound}
        ports_in={x.cargo_id:x.inbound_port for x in work.inbound}
        for event in envelope['payload']['events']:
            if 'detail' not in event or event['detail']['kind'] not in ('ARRIVE','RELEASE','DEPART'):continue
            detail=event['detail'];payload=detail['payload'];cid=payload['cargoId']
            if detail['kind']=='ARRIVE':self.assertEqual(payload['inboundPort'],ports_in[cid])
            else:self.assertEqual(payload['outboundPort'],ports[cid])
        self.assertEqual(open_journal(envelope).seek(envelope['payload']['duration'])['engineStatus'],'COMPLETED')
        from copy import deepcopy
        damaged=deepcopy(envelope['payload']);event=next(x for x in damaged['events'] if 'detail' in x)
        del event['detail']['payload']
        with self.assertRaisesRegex(ValueError,'event detail'):open_journal(seal_journal(damaged))

    def test_motion_and_cargo_operation_details_match_actual_members(self):
        work=Workload((Inbound('new',0,'in1'),),(Outbound('initial',0,'out1'),Outbound('new',200,'out2')),('initial',))
        scenario=Scenario.create(MAP,work,ScenarioConfig(robot_count=2,seed=1))
        fleet=FleetMixedConcurrentDispatcher(initialize(scenario));journal=RunJournal(scenario,fleet.runner)
        self.assertEqual(fleet.run(),'COMPLETED');events=journal.finish()['payload']['events']
        operations={'CROSSDOCK_LIFT','INBOUND_LIFT','OUTBOUND_LIFT','STORAGE_DROP','DELIVERY_DROP'}
        motion={'MOVE','WAIT','FINISH'};seen_operations=set();seen_motion=set()
        for event in events:
            if event['kind'] not in operations|motion:continue
            detail=event['detail'];payload=detail['payload']
            self.assertEqual(detail['kind'],event['kind']);self.assertEqual(payload['robotId'],event['entity'])
            self.assertEqual(payload['reservationVersion'],event['version'])
            if event['kind'] in operations:
                seen_operations.add(event['kind']);self.assertIn(payload['cargoId'],('initial','new'))
            else:
                seen_motion.add(event['kind']);self.assertIs(type(payload['loaded']),bool)
                if payload['loaded']:self.assertIn(payload['cargoId'],('initial','new'))
                else:self.assertIsNone(payload['cargoId'])
        self.assertTrue(seen_operations);self.assertTrue(seen_motion)

    def test_charging_details_match_real_completed_sessions(self):
        work=Workload((Inbound('new',0,'in1'),),(Outbound('initial',0,'out1'),Outbound('new',200,'out2')),('initial',))
        scenario=Scenario.create(MAP,work,ScenarioConfig(robot_count=2,seed=1,initial_soc=.19))
        fleet=FleetMixedConcurrentDispatcher(initialize(scenario));journal=RunJournal(scenario,fleet.runner)
        self.assertEqual(fleet.run(),'COMPLETED');events=journal.finish()['payload']['events']
        actual=[(event['time'],event['detail']['payload']['robotId'],event['detail']['payload']['stationId'])
                for event in events if event.get('detail',{}).get('kind')=='CHARGE_COMPLETE']
        expected=[(end,robot,station) for robot,station,start,end,before,after in fleet.charge_runner.sessions]
        self.assertTrue(expected);self.assertEqual(actual,expected)
        releases=[event for event in events if event.get('detail',{}).get('kind')=='CHARGE_STATION_RELEASED']
        self.assertTrue(releases)
        self.assertTrue(all(event['detail']['payload']['stationId'] in {s[2] for s in expected} for event in releases))

    def test_recorded_action_copies_its_input(self):
        from gridfleet.shared_execution import RecordedWorldAction
        data={'cargoId':'a','nested':{'value':1}}
        action=RecordedWorldAction(lambda world,at,runner:None,'ARRIVE',data)
        data['nested']['value']=2;self.assertEqual(action.details['payload']['nested']['value'],1)
        result=action.details;result['payload']['nested']['value']=3
        self.assertEqual(action.details['payload']['nested']['value'],1)
        with self.assertRaises(ValueError):RecordedWorldAction(lambda w,t,r:None,'ARRIVE',{'invalid':float('nan')})

    def test_optional_recording_does_not_change_simulation(self):
        from gridfleet.headless import run_headless
        work=Workload((Inbound("new",0,"in1"),),(Outbound("initial",0,"out1"),Outbound("new",200,"out2")),("initial",))
        scenario=Scenario.create(MAP,work,ScenarioConfig(robot_count=2,seed=1))
        without=run_headless(scenario);with_journal=run_headless(scenario,record_journal=True)
        without.pop("wallSeconds");with_journal.pop("wallSeconds")
        envelope=with_journal.pop("journal")
        self.assertEqual(with_journal,without)
        self.assertEqual(open_journal(envelope).seek(envelope["payload"]["duration"])["engineStatus"],"COMPLETED")

    def test_seek_result_and_original_envelope_cannot_mutate_replay(self):
        envelope,_,_=self.run_recorded(1.0)
        replay=open_journal(envelope);at=replay.duration
        expected=replay.seek(at)
        modified=replay.seek(at)
        modified["cargo"]["new"]["state"]="REJECTED"
        modified["inboundPorts"].clear()
        modified["trafficReservations"][0]["cell"][0]=999
        robot=next(iter(modified["robots"]))
        modified["robots"][robot]["trajectory"]["initial"]=(999,999)
        envelope["payload"]["snapshots"].clear()
        self.assertEqual(replay.seek(at),expected)

    def test_complete_scenario_hash_and_legacy_payload(self):
        from copy import deepcopy
        envelope,_,_=self.run_recorded(1.0)
        payload=deepcopy(envelope["payload"])
        self.assertEqual(payload["schemaVersion"],2)
        self.assertEqual(len(payload["workload"]["inbound"]),1)
        payload["workload"]["inbound"][0]["arrival_time"]+=1
        with self.assertRaisesRegex(ValueError,"scenario hash"):open_journal(seal_journal(payload))
        legacy=deepcopy(envelope["payload"]);legacy["schemaVersion"]=1
        del legacy["workload"];del legacy["algorithms"];del legacy["trafficPlans"]
        old=open_journal(seal_journal(legacy)).seek(legacy["duration"])
        self.assertEqual(old["engineStatus"],"COMPLETED");self.assertIsNone(old["trafficReservations"])

    def test_older_frozen_config_without_fallback_field_remains_readable(self):
        from copy import deepcopy
        from hashlib import sha256
        envelope,_,_=self.run_recorded(1.0);payload=deepcopy(envelope['payload'])
        del payload['config']['recovery_fallback_attempts']
        old_scenario={'schemaVersion':1,'map':payload['map'],'config':payload['config'],
                      'algorithms':payload['algorithms'],'workload':payload['workload']}
        encoded=json.dumps(old_scenario,ensure_ascii=False,sort_keys=True,separators=(',',':'),allow_nan=False).encode('utf-8')
        payload['scenarioHash']=sha256(encoded).hexdigest()
        self.assertEqual(open_journal(seal_journal(payload)).seek(payload['duration'])['engineStatus'],'COMPLETED')

    def test_resealed_incomplete_or_invalid_trajectory_is_rejected(self):
        from copy import deepcopy
        envelope,_,_=self.run_recorded(1.0)
        payload=deepcopy(envelope["payload"]);payload["snapshots"][-1]["time"]-=1
        with self.assertRaises(ValueError):open_journal(seal_journal(payload))
        payload=deepcopy(envelope["payload"]);key=next(iter(payload["trafficPlans"]))
        payload["trafficPlans"][key][0]["cell"]=[-1,0]
        with self.assertRaisesRegex(ValueError,'traffic reservation'):open_journal(seal_journal(payload))
        payload=deepcopy(envelope["payload"]);payload["trafficPlans"].clear()
        with self.assertRaisesRegex(ValueError,'missing traffic'):open_journal(seal_journal(payload))
        payload=deepcopy(envelope["payload"]);payload["trajectories"].clear()
        with self.assertRaises(ValueError):open_journal(seal_journal(payload))
        payload=deepcopy(envelope["payload"])
        key=next(key for key,trajectory in payload["trajectories"].items() if trajectory["segments"])
        payload["trajectories"][key]["segments"][0]["profile"]["max_speed"]=-1
        with self.assertRaises(ValueError):open_journal(seal_journal(payload))

    def test_corruption_and_invalid_seek_are_explicit(self):
        envelope,_,_=self.run_recorded(1.0)
        replay=open_journal(envelope)
        for at in (-1,float("nan"),replay.duration+1):
            with self.assertRaises(ValueError):replay.seek(at)
        envelope["payload"]["duration"]+=1
        with self.assertRaisesRegex(ValueError,"checksum"):open_journal(envelope)
        with self.assertRaises(ValueError):open_journal(seal_journal({"schemaVersion":1}))
