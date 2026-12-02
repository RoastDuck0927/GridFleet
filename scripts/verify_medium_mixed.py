"""Reproduce an 8x12 mixed-fleet run with independent safety checks."""
from pathlib import Path
import argparse
import json
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tests"))
from test_continuous_oracle import analytic_collision
from test_fleet_motion import independent_loaded_pallet_collision
from gridfleet.config import ScenarioConfig
from gridfleet.fleet_mixed_concurrent import FleetMixedConcurrentDispatcher
from gridfleet.initialize import initialize
from gridfleet.map import WarehouseMap
from gridfleet.metrics import cargo_report
from gridfleet.motion import Trajectory
from gridfleet.scenario import Scenario
from gridfleet.workload import Inbound,Outbound,Workload

warehouse=WarehouseMap.from_dict({"schemaVersion":1,"rows":8,"cols":12,"cellSizeMeters":1,
    "grid":["IAAAAAAAAAAO","ASSSSSSSSSSA","AAAAAAAAAAAA","ASSSSSSSSSSA","AAAAAAAAAAAA","ASSSSSSSSSSA","AAAAAAAAAAAA","IAAAACAAAAAO"],
    "facilities":[{"id":"in1","row":0,"col":0,"type":"INBOUND"},{"id":"in2","row":7,"col":0,"type":"INBOUND"},
                  {"id":"out1","row":0,"col":11,"type":"OUTBOUND"},{"id":"out2","row":7,"col":11,"type":"OUTBOUND"},
                  {"id":"ch","row":7,"col":5,"type":"CHARGING"}]})
inbound=tuple(Inbound(chr(97+i),20*i,"in1" if i%2==0 else "in2") for i in range(4))
outbound=tuple(Outbound(chr(105+i),40*i,"out1" if i%2==0 else "out2") for i in range(4))+tuple(
    Outbound(chr(97+i),120+20*i,"out1" if i%2==0 else "out2") for i in range(4))
work=Workload(inbound,outbound,("i","j","k","l"));results=[]
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument("--recovery-attempts",type=int,default=10,help="maximum bounded local recovery attempts (default: 10)")
args=parser.parse_args()
if args.recovery_attempts<=0:parser.error("recovery attempts must be positive")
for count in (4,6,8,10,12,16):
    world=initialize(Scenario.create(warehouse,work,ScenarioConfig(robot_count=count,seed=1,max_local_recovery_attempts=args.recovery_attempts)))
    fleet=FleetMixedConcurrentDispatcher(world);status=fleet.run();world.flow.validate();report=cargo_report(world.flow)
    histories={r:Trajectory(tuple(s for p in fleet.paths[r] for s in p.segments),fleet.initial_positions[r],0) for r in fleet.robots}
    collisions=sum(analytic_collision(histories[r],histories[o],.475,.475) for i,r in enumerate(fleet.robots) for o in fleet.robots[i+1:])
    loaded=[(cid,r,pickup,end) for cid,r,_,_,pickup,end in fleet.inbound_intervals+fleet.task_intervals]
    loaded.extend((cid,r,at,end) for at,r,cid,end in fleet.crossdock_conversions)
    pallets=sum(independent_loaded_pallet_collision(histories[r],p.cell,max(start,p.start),min(end,p.end))
                for cid,r,start,end in loaded for p in world.inventory_timeline.intervals if p.cargo_id!=cid)
    early=sum(c.departed_time is not None and c.departed_time<c.release_time for c in world.flow.records.values())
    energy=sum(m.battery.remaining_wh<m.config.energy_reserve*m.battery.capacity_wh for m in world.clock.meters.values())
    conservation=int(report.planned_outbound!=8 or report.completed_outbound+report.failed_outbound+report.unfinished_outbound!=8)
    result={"robots":count,"seed":1,"recovery_attempts":args.recovery_attempts,"status":status,"logical_seconds":world.flow.time,"completed_outbound":report.completed_outbound,
            "robot_collisions":collisions,"pallet_conflicts":pallets,"early_departures":early,"energy_violations":energy,"accounting_violations":conservation,"reason":fleet.runner.engine.failure}
    results.append(result);print(json.dumps(result),flush=True)
    if collisions or pallets or early or energy or conservation:raise SystemExit(1)
print(json.dumps({"samples":len(results),"completed":sum(r["status"]=="COMPLETED" for r in results),"stalled":sum(r["status"]=="STALLED" for r in results)}))
