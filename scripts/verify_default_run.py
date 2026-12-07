"""Run the real default workload and independently check the executed paths.

For a bounded diagnostic run, invoke this script under the system timeout
command. A timeout yields partial progress only, not an acceptance result.
"""
from pathlib import Path
import faulthandler
import json
import signal
import sys

# Diagnostic only: dump the live Python stack without terminating a long run.
# SIGUSR1 is unavailable on some platforms; normal execution does not depend on it.
if hasattr(signal,"SIGUSR1"):
    faulthandler.register(signal.SIGUSR1,all_threads=True)
from time import monotonic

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
sys.path.insert(0,str(Path(__file__).resolve().parent))
from safety_oracle import early_outbound_lifts_and_conversions,repeated_storage,ownership_conflicts,monitor_ownership_events,executed_fleet_histories
from gridfleet.workload import generate_workload

started=monotonic();warehouse=default_map()
work=generate_workload(warehouse,seed=42,inbound_count=1000,initial_storage_rate=.6)
world=initialize(Scenario.create(warehouse,work,ScenarioConfig(robot_count=30,seed=42)))
print(json.dumps({"phase":"initialized","seconds":monotonic()-started,"optimized_initial":len(world.layout.stocks),
                  "inbound":len(work.inbound),"robots":len(world.robot_positions)}),flush=True)
fleet=FleetMixedConcurrentDispatcher(world);last=[started]
minimum={r:m.battery.remaining_wh for r,m in world.clock.meters.items()}
ownership=monitor_ownership_events(fleet.runner)
def progress(clock,at,runner):
    for r,m in clock.meters.items():minimum[r]=min(minimum[r],m.battery.remaining_wh)
    cargo,robots=ownership_conflicts(clock.flow.carriers,clock.flow.busy_robots)
    if cargo or robots:ownership.append((at,cargo,robots))
    now=monotonic()
    if now-last[0]<20:return
    last[0]=now
    print(json.dumps({"phase":"running","seconds":now-started,"logical_time":at,
                      "departed":sum(c.state=="DEPARTED" for c in clock.flow.records.values()),
                      "assignments":len(fleet.assignments)+len(fleet.inbound_assignments)+len(fleet.crossdock_assignments)}),flush=True)
fleet.runner.add_after_batch(progress)
status=fleet.run();world.flow.validate();report=cargo_report(world.flow)
print(json.dumps({"phase":"checking","status":status,"reason":fleet.runner.engine.failure,
                  "logical_time":world.flow.time,"seconds":monotonic()-started}),flush=True)
histories=executed_fleet_histories(fleet)
collisions=sum(analytic_collision(histories[r],histories[o],.475,.475) for i,r in enumerate(fleet.robots) for o in fleet.robots[i+1:])
loaded=[(cid,r,pickup,end) for cid,r,_,_,pickup,end in fleet.inbound_intervals+fleet.task_intervals]
loaded.extend((cid,r,at,end) for at,r,cid,end in fleet.crossdock_conversions)
pallets=sum(independent_loaded_pallet_collision(histories[r],p.cell,max(start,p.start),min(end,p.end))
            for cid,r,start,end in loaded for p in world.inventory_timeline.intervals if p.cargo_id!=cid)
early=sum(c.departed_time is not None and c.departed_time<c.release_time for c in world.flow.records.values())
early_lifts=early_outbound_lifts_and_conversions(world.flow,world.clock.meters,fleet.runner.engine.processed,fleet.crossdock_conversions)
restorage=repeated_storage(world.inventory_timeline.intervals)
energy=sum(minimum[r]<m.config.energy_reserve*m.battery.capacity_wh for r,m in world.clock.meters.items())
result={"phase":"finished","status":status,"reason":fleet.runner.engine.failure,"seconds":monotonic()-started,
        "logical_time":world.flow.time,"planned_outbound":report.planned_outbound,
        "completed_outbound":report.completed_outbound,"failed_outbound":report.failed_outbound,
        "unfinished_outbound":report.unfinished_outbound,"robot_collisions":collisions,
        "charging_sessions":len(fleet.charge_runner.sessions) if fleet.charge_runner is not None else 0,"pallet_conflicts":pallets,"early_departures":early,"early_lifts_or_conversions":len(early_lifts),"restorage":len(restorage),"ownership_conflicts":len(ownership),"energy_violations_at_event_boundaries":energy,
        "minimum_observed_wh":min(minimum.values())}
print(json.dumps(result),flush=True)
if status!="COMPLETED" or collisions or pallets or early or early_lifts or restorage or ownership or energy:raise SystemExit(1)
