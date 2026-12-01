"""Reproduce multi-port finite-queue runs with independent safety checks."""
from pathlib import Path
import json
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tests"))
from test_continuous_oracle import analytic_collision
from test_fleet_motion import independent_loaded_pallet_collision
from test_fleet_mixed import MAP
from gridfleet.config import ScenarioConfig
from gridfleet.fleet_mixed_concurrent import FleetMixedConcurrentDispatcher
from gridfleet.initialize import initialize
from gridfleet.metrics import cargo_report
from gridfleet.motion import Trajectory
from gridfleet.scenario import Scenario
from gridfleet.workload import Inbound,Outbound,Workload

results=[]
for case in range(27):
    seed=case%3+1;count=2+(case//3)%3;capacity=(case//9)%3
    inbound=tuple(Inbound(chr(97+i),i*(case%4),"in1" if i%2==0 else "in2") for i in range(4))
    outbound=tuple(Outbound(chr(97+i),30+15*i+case%5,"out1" if i%2==0 else "out2") for i in range(4))
    world=initialize(Scenario.create(MAP,Workload(inbound,outbound,()),ScenarioConfig(robot_count=count,seed=seed,inbound_queue_capacity=capacity)))
    fleet=FleetMixedConcurrentDispatcher(world);status=fleet.run();world.flow.validate()
    histories={r:Trajectory(tuple(s for p in fleet.paths[r] for s in p.segments),fleet.initial_positions[r],0) for r in fleet.robots}
    collisions=sum(analytic_collision(histories[r],histories[o],.475,.475) for i,r in enumerate(fleet.robots) for o in fleet.robots[i+1:])
    loaded=[(cid,r,pickup,end) for cid,r,_,_,pickup,end in fleet.inbound_intervals+fleet.task_intervals]
    loaded.extend((cid,r,at,end) for at,r,cid,end in fleet.crossdock_conversions)
    pallets=sum(independent_loaded_pallet_collision(histories[r],p.cell,max(start,p.start),min(end,p.end))
                for cid,r,start,end in loaded for p in world.inventory_timeline.intervals if p.cargo_id!=cid)
    early=sum(c.departed_time is not None and c.departed_time<c.release_time for c in world.flow.records.values())
    energy=sum(m.battery.remaining_wh<m.config.energy_reserve*m.battery.capacity_wh for m in world.clock.meters.values())
    violations=0
    for port in ("in1","in2"):
        expected=[x.cargo_id for x in inbound if x.inbound_port==port]
        admitted=[cid for _,kind,cid in fleet.workload_events.events if kind=="ADMIT" and world.flow.records[cid].inbound_port==port]
        if len(admitted)!=len(set(admitted)) or admitted!=sorted(admitted,key=expected.index):violations+=1
    report=cargo_report(world.flow)
    if report.planned_outbound!=4 or report.planned_inbound!=4 or report.completed_outbound+report.failed_outbound+report.unfinished_outbound!=4:violations+=1
    result={"case":case,"robots":count,"seed":seed,"capacity":capacity,"status":status,"robot_collisions":collisions,
            "pallet_conflicts":pallets,"early_departures":early,"energy_violations":energy,"queue_or_count_violations":violations}
    results.append(result);print(json.dumps(result),flush=True)
    if collisions or pallets or early or energy or violations:raise SystemExit(1)
print(json.dumps({"samples":len(results),"completed":sum(r["status"]=="COMPLETED" for r in results),"stalled":sum(r["status"]=="STALLED" for r in results)}))
