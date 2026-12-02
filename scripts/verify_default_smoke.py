"""Run a small real mixed workload on the default warehouse map."""
from pathlib import Path
import argparse
from time import perf_counter
import json
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tests"))
from test_continuous_oracle import analytic_collision
from test_fleet_motion import independent_loaded_pallet_collision
from gridfleet.config import ScenarioConfig
from gridfleet.fleet_mixed_concurrent import FleetMixedConcurrentDispatcher
from gridfleet.initialize import initialize
from gridfleet.map import default_map
from gridfleet.metrics import cargo_report
from gridfleet.motion import Trajectory
from gridfleet.scenario import Scenario
from gridfleet.workload import Inbound,Outbound,Workload

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument("--robots",type=int,default=2,help="number of real simulated vehicles (default: 2)")
parser.add_argument("--recovery-attempts",type=int,default=10,help="maximum local recovery attempts (default: 10)")
args=parser.parse_args()
if args.robots<=0 or args.recovery_attempts<=0:parser.error("robot count and recovery attempts must be positive")
started=perf_counter()
work=Workload((Inbound("a",0,"IN-01"),),(Outbound("i",0,"OUT-01"),Outbound("j",50,"OUT-01"),Outbound("a",200,"OUT-01")),("i","j"))
world=initialize(Scenario.create(default_map(),work,ScenarioConfig(robot_count=args.robots,seed=1,max_local_recovery_attempts=args.recovery_attempts)))
initialized=perf_counter();fleet=FleetMixedConcurrentDispatcher(world);status=fleet.run();report=cargo_report(world.flow)
histories={r:Trajectory(tuple(s for p in fleet.paths[r] for s in p.segments),fleet.initial_positions[r],0) for r in fleet.robots}
collisions=sum(analytic_collision(histories[r],histories[o],.475,.475) for i,r in enumerate(fleet.robots) for o in fleet.robots[i+1:])
loaded=[(cid,r,pickup,end) for cid,r,_,_,pickup,end in fleet.inbound_intervals+fleet.task_intervals]
loaded.extend((cid,r,at,end) for at,r,cid,end in fleet.crossdock_conversions)
pallets=sum(independent_loaded_pallet_collision(histories[r],p.cell,max(start,p.start),min(end,p.end))
            for cid,r,start,end in loaded for p in world.inventory_timeline.intervals if p.cargo_id!=cid)
early=sum(c.departed_time is not None and c.departed_time<c.release_time for c in world.flow.records.values())
energy=sum(m.battery.remaining_wh<m.config.energy_reserve*m.battery.capacity_wh for m in world.clock.meters.values())
world.flow.validate()
result={"rows":30,"cols":50,"robots":args.robots,"recovery_attempts":args.recovery_attempts,"initial_stock":len(world.layout.stocks),"planned_outbound":report.planned_outbound,
        "completed_outbound":report.completed_outbound,"status":status,"reason":fleet.runner.engine.failure,
        "robot_collisions":collisions,"pallet_conflicts":pallets,"early_departures":early,"energy_violations":energy,
        "logical_seconds":world.flow.time,"initialize_wall_seconds":initialized-started,"total_wall_seconds":perf_counter()-started}
print(json.dumps(result),flush=True)
if status!="COMPLETED" or len(world.layout.stocks)!=2 or report.planned_outbound!=3 or report.completed_outbound!=3 or collisions or pallets or early or energy:
    raise SystemExit(1)
