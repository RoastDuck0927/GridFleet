"""Optional event-boundary journal for real, read-only simulation replay."""
from bisect import bisect_right
from copy import deepcopy
from dataclasses import asdict
from hashlib import sha256
import json
from math import isfinite
from uuid import uuid4

from gridfleet.energy import energy_for
from gridfleet.motion import MotionProfile,StraightSegment,Trajectory,validate_kinematics
from gridfleet.scenario import Scenario
from gridfleet.shared_execution import RecordedEventDetail,RecordedWorldAction,SharedExecution


def _canonical(data):
    return json.dumps(data,ensure_ascii=False,sort_keys=True,separators=(",",":"),allow_nan=False).encode("utf-8")


def seal_journal(payload):
    return {"schemaVersion":1,"sha256":sha256(_canonical(payload)).hexdigest(),"payload":payload}


def open_journal(envelope):
    if not isinstance(envelope,dict) or set(envelope)!={"schemaVersion","sha256","payload"} or envelope["schemaVersion"]!=1:
        raise ValueError("invalid journal envelope")
    if not isinstance(envelope["sha256"],str) or sha256(_canonical(envelope["payload"])).hexdigest()!=envelope["sha256"]:
        raise ValueError("journal checksum mismatch")
    payload=envelope["payload"]
    if not isinstance(payload,dict) or type(payload.get("schemaVersion")) is not int or payload["schemaVersion"] not in (1,2):
        raise ValueError("unsupported journal payload")
    return ReplayJournal(deepcopy(payload))


class RunJournal:
    """Capture actual world changes after each shared event batch."""
    def __init__(self,scenario,runner):
        if not isinstance(scenario,Scenario) or not isinstance(runner,SharedExecution):
            raise ValueError("frozen scenario and shared execution required")
        self.scenario=scenario;self.runner=runner;self.snapshots=[];self.trajectories={};self.traffic_plans={}
        self.last_cargo={};self.run_id=uuid4().hex;self.finished=False
        self._capture(runner.clock,runner.engine.time,runner)
        runner.add_batch_finalizer(self._capture)

    def _capture(self,clock,at,runner):
        cargo={cid:asdict(item) for cid,item in sorted(clock.flow.records.items())}
        changes={cid:item for cid,item in cargo.items() if self.last_cargo.get(cid)!=item}
        self.last_cargo=cargo
        robots={}
        for robot,meter in sorted(clock.meters.items()):
            plan=clock.table.get(robot)
            if plan is None:raise ValueError("journal requires a reservation for every robot")
            key=f"{robot}:{plan.version}"
            if key not in self.trajectories:self.trajectories[key]=asdict(plan.trajectory)
            if key not in self.traffic_plans:
                from gridfleet.traffic_view import plan_intervals
                self.traffic_plans[key]=plan_intervals(plan)
            robots[robot]={"state":meter.state,"remainingWh":meter.battery.remaining_wh,
                           "consumedWh":meter.consumed_wh,"chargedWh":meter.charged_wh,
                           "chargePowerW":meter._station.power_w if meter.state=="CHARGING" and meter._station else None,
                           "trajectory":key}
        self.snapshots.append({"time":at,"sequence":len(self.snapshots),"eventCount":len(runner.engine.processed),
            "engineStatus":runner.engine.status,"cargoChanges":changes,"robots":robots,
            "inboundPorts":dict(clock.flow.inbound_active),"outboundPorts":dict(clock.flow.outbound_active),
            "queues":{port:list(queue) for port,queue in clock.flow.queues.items()},
            "carriers":dict(clock.flow.carriers),"reservations":[{"cell":list(cell),"cargo":cid}
                for cell,cid in sorted(clock.flow.reservations.items())],
            "chargingRobots":dict(clock.flow.charging_robots)})

    def finish(self):
        if self.finished:raise ValueError("journal already finalized")
        engine=self.runner.engine
        if engine.status not in ("COMPLETED","STALLED","STOPPED","FAILED"):
            raise ValueError("cannot finalize an active journal")
        self._capture(self.runner.clock,engine.time,self.runner);self.finished=True
        events=[]
        for i,event in enumerate(engine.processed):
            record={"index":i,"time":event.time,"priority":event.priority,"sequence":event.sequence,
                    "kind":event.kind,"entity":event.entity,"version":event.version}
            if isinstance(event.payload,(RecordedWorldAction,RecordedEventDetail)):record['detail']=event.payload.details
            events.append(record)
        return seal_journal({"schemaVersion":2,"runId":self.run_id,"scenarioHash":self.scenario.content_hash,
            "map":self.scenario.warehouse_map.to_dict(),"config":asdict(self.scenario.config),
            "algorithms":asdict(self.scenario.algorithms),"workload":asdict(self.scenario.workload),
            "status":engine.status,"reason":engine.failure,"duration":engine.time,
            "events":events,"snapshots":self.snapshots,"trajectories":self.trajectories,"trafficPlans":self.traffic_plans})


def _trajectory(data):
    try:
        segments=tuple(StraightSegment(tuple(segment["start"]),tuple(segment["end"]),
                         segment["start_time"],MotionProfile(**segment["profile"])) for segment in data["segments"])
        return Trajectory(segments,tuple(data["initial"]),data["start_time"])
    except (KeyError,TypeError,ValueError) as exc:
        raise ValueError("invalid journal trajectory") from exc


class ReplayJournal:
    """Read-only reconstruction from actual event snapshots and motion profiles."""
    def __init__(self,payload):
        try:
            from gridfleet.config import ScenarioConfig
            self.payload=payload;self.snapshots=payload["snapshots"];self.duration=payload["duration"]
            events=payload["events"];status=payload["status"]
            if not isinstance(self.snapshots,list) or not self.snapshots or not isinstance(events,list):
                raise ValueError("invalid journal records")
            self.times=[snapshot["time"] for snapshot in self.snapshots]
            if (any(not isinstance(t,(int,float)) or isinstance(t,bool) or not isfinite(t) or t<0 for t in self.times)
                    or self.times!=sorted(self.times) or self.times[0]!=0 or not isinstance(self.duration,(int,float))
                    or isinstance(self.duration,bool) or not isfinite(self.duration) or self.duration!=self.times[-1]):
                raise ValueError("invalid journal times")
            counts=[snapshot["eventCount"] for snapshot in self.snapshots]
            if (status not in ("COMPLETED","STALLED","STOPPED","FAILED")
                    or self.snapshots[-1]["engineStatus"]!=status
                    or any(snapshot["sequence"]!=i for i,snapshot in enumerate(self.snapshots))
                    or any(type(count) is not int or not 0<=count<=len(events) for count in counts)
                    or counts!=sorted(counts) or counts[-1]!=len(events)):
                raise ValueError("invalid journal sequence")
            event_times=[event["time"] for event in events]
            if (any(not isinstance(t,(int,float)) or isinstance(t,bool) or not isfinite(t) or not 0<=t<=self.duration for t in event_times)
                    or event_times!=sorted(event_times)
                    or any(event["index"]!=i for i,event in enumerate(events))):
                raise ValueError("invalid journal events")
            for event in events:
                if 'detail' in event:
                    detail=event['detail']
                    if (not isinstance(detail,dict) or set(detail)!={'kind','payload'}
                            or not isinstance(detail['kind'],str) or not detail['kind'] or not isinstance(detail['payload'],dict)
                            or (event['kind']!='WORLD_ACTION' and detail['kind']!=event['kind'])):
                        raise ValueError("invalid journal event detail")
            if payload["schemaVersion"]==2:
                scenario={"schemaVersion":1,"map":payload["map"],"config":payload["config"],
                          "algorithms":payload["algorithms"],"workload":payload["workload"]}
                if sha256(_canonical(scenario)).hexdigest()!=payload["scenarioHash"]:
                    raise ValueError("journal scenario hash mismatch")
            config=dict(payload["config"])
            config["inbound_queue_capacities"]=tuple(tuple(item) for item in config["inbound_queue_capacities"])
            config=ScenarioConfig(**config)
            self.trajectories={key:_trajectory(value) for key,value in payload["trajectories"].items()}
            for trajectory in self.trajectories.values():
                if len(trajectory.initial)!=2 or any(isinstance(x,bool) or not isinstance(x,(int,float)) or not isfinite(x) for x in trajectory.initial):
                    raise ValueError("invalid trajectory origin")
                validate_kinematics(trajectory,config)
            self.traffic_plans=payload.get("trafficPlans")
            if self.traffic_plans is not None:
                if not isinstance(self.traffic_plans,dict):raise ValueError("invalid traffic plans")
                rows=payload["map"]["rows"];cols=payload["map"]["cols"]
                for key,intervals in self.traffic_plans.items():
                    if not isinstance(key,str) or key not in self.trajectories or not isinstance(intervals,list):
                        raise ValueError("invalid traffic plan")
                    for interval in intervals:
                        cell=interval.get("cell");start=interval.get("start");end=interval.get("end")
                        if (not isinstance(cell,(list,tuple)) or len(cell)!=2 or any(type(v) is not int for v in cell)
                                or not (0<=cell[0]<rows and 0<=cell[1]<cols)
                                or isinstance(start,bool) or not isinstance(start,(int,float)) or not isfinite(start) or start<0
                                or (end is not None and (isinstance(end,bool) or not isinstance(end,(int,float)) or not isfinite(end) or end<=start))):
                            raise ValueError("invalid traffic reservation interval")
            required={"cargoChanges","robots","inboundPorts","outboundPorts","queues","carriers","reservations","chargingRobots"}
            for snapshot in self.snapshots:
                if not required<=snapshot.keys() or not isinstance(snapshot["cargoChanges"],dict) or not isinstance(snapshot["robots"],dict):
                    raise ValueError("invalid journal snapshot")
                if any(record["trajectory"] not in self.trajectories for record in snapshot["robots"].values()):
                    raise ValueError("missing journal trajectory")
                if self.traffic_plans is not None and any(record["trajectory"] not in self.traffic_plans for record in snapshot["robots"].values()):
                    raise ValueError("missing traffic reservation plan")
        except (KeyError,TypeError,AttributeError) as exc:raise ValueError("invalid journal payload") from exc

    def seek(self,at):
        if isinstance(at,bool) or not isinstance(at,(int,float)) or not isfinite(at) or not 0<=at<=self.duration:
            raise ValueError("replay time outside recorded run")
        index=bisect_right(self.times,at)-1
        if index<0:raise ValueError("no snapshot for replay time")
        cargo={}
        for snapshot in self.snapshots[:index+1]:cargo.update(snapshot["cargoChanges"])
        snapshot=self.snapshots[index];dt=at-snapshot["time"];config=self.payload["config"]
        powers={"IDLE":"idle_power","WAIT":"idle_power","TURN":"idle_power","EMPTY_MOVE":"empty_power",
                "LOADED_MOVE":"loaded_power","LIFT":"lift_drop_power","DROP":"lift_drop_power"}
        robots={}
        try:
            for robot,record in snapshot["robots"].items():
                trajectory=self.trajectories[record["trajectory"]]
                state=record["state"]
                if state=="CHARGING":
                    remaining=record["remainingWh"]+energy_for(record["chargePowerW"],dt)
                else:
                    remaining=record["remainingWh"]-energy_for(config[powers[state]],dt)
                robots[robot]={"state":state,"position":trajectory.position_at(at),"velocity":trajectory.velocity_at(at),
                               "remainingWh":remaining,"trajectory":asdict(trajectory)}
            traffic=None if self.traffic_plans is None else [dict(robot=robot,**deepcopy(item))
                for robot,record in sorted(snapshot["robots"].items()) for item in self.traffic_plans[record["trajectory"]]]
            return {"time":float(at),"engineStatus":snapshot["engineStatus"],"lastSeq":snapshot["eventCount"]-1,
                    "trafficReservations":traffic,
                    "cargo":deepcopy(cargo),"robots":robots,
                    "inboundPorts":deepcopy(snapshot["inboundPorts"]),"outboundPorts":deepcopy(snapshot["outboundPorts"]),
                    "queues":deepcopy(snapshot["queues"]),"carriers":deepcopy(snapshot["carriers"]),
                    "reservations":deepcopy(snapshot["reservations"]),"chargingRobots":deepcopy(snapshot["chargingRobots"])}
        except (KeyError,TypeError,ValueError) as exc:raise ValueError("invalid or incomplete replay snapshot") from exc
