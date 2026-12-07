"""Reproduce bounded mixed-fleet recovery samples and independent safety checks."""
from pathlib import Path
import argparse
import json
from math import isfinite
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tests'))
from test_continuous_oracle import analytic_collision
from test_fleet_motion import independent_loaded_pallet_collision
from test_fleet_mixed import MAP
from gridfleet.config import ScenarioConfig
from gridfleet.fleet_mixed_concurrent import FleetMixedConcurrentDispatcher
from gridfleet.initialize import initialize
from gridfleet.motion import Trajectory
from gridfleet.scenario import Scenario
from gridfleet.workload import Inbound,Outbound,Workload
sys.path.insert(0,str(Path(__file__).resolve().parent))
from safety_oracle import early_outbound_lifts_and_conversions,repeated_storage,ownership_conflicts,monitor_ownership_events,executed_fleet_histories

work=Workload((Inbound("a",0,"in1"),Inbound("b",0,"in2")),
    (Outbound("i",0,"out1"),Outbound("j",0,"out2"),Outbound("k",0,"out1"),Outbound("l",0,"out2"),
     Outbound("a",90,"out1"),Outbound("b",90,"out2")),("i","j","k","l"))
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--seed-start',type=int,default=1)
parser.add_argument('--seed-count',type=int,default=8)
parser.add_argument('--robots',type=int,nargs='+',default=(4,6,8))
parser.add_argument('--initial-soc',type=float,default=1.0)
args=parser.parse_args()
if args.seed_start<0 or args.seed_count<=0 or any(count<=0 for count in args.robots) or not isfinite(args.initial_soc) or not 0<=args.initial_soc<=1:
    parser.error('nonnegative first seed, positive seed count and robot counts, and SOC in [0,1] required')
results=[]
for count in args.robots:
    for seed in range(args.seed_start,args.seed_start+args.seed_count):
        initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=count,seed=seed,initial_soc=args.initial_soc)))
        dispatcher=FleetMixedConcurrentDispatcher(initial)
        minimum={robot:meter.battery.remaining_wh for robot,meter in initial.clock.meters.items()}
        ownership=monitor_ownership_events(dispatcher.runner)
        def record_energy(clock,at,runner):
            for robot,meter in clock.meters.items():minimum[robot]=min(minimum[robot],meter.battery.remaining_wh)
            cargo,robots=ownership_conflicts(clock.flow.carriers,clock.flow.busy_robots)
            if cargo or robots:ownership.append((at,cargo,robots))
        dispatcher.runner.add_after_batch(record_energy)
        status=dispatcher.run();initial.flow.validate()
        histories=executed_fleet_histories(dispatcher)
        collisions=sum(analytic_collision(histories[r],histories[o],.475,.475) for i,r in enumerate(dispatcher.robots) for o in dispatcher.robots[i+1:])
        loaded=[(cid,robot,pickup,end) for cid,robot,_,_,pickup,end in dispatcher.inbound_intervals+dispatcher.task_intervals]
        loaded.extend((cid,robot,at,end) for at,robot,cid,end in dispatcher.crossdock_conversions)
        pallet_conflicts=sum(independent_loaded_pallet_collision(histories[robot],pallet.cell,max(start,pallet.start),min(end,pallet.end))
            for cid,robot,start,end in loaded for pallet in initial.inventory_timeline.intervals if pallet.cargo_id!=cid)
        early=sum(c.departed_time is not None and c.departed_time<c.release_time for c in initial.flow.records.values())
        early_lifts=early_outbound_lifts_and_conversions(initial.flow,initial.clock.meters,dispatcher.runner.engine.processed,dispatcher.crossdock_conversions)
        energy_violations=sum(minimum[r]<m.config.energy_reserve*m.battery.capacity_wh for r,m in initial.clock.meters.items())
        restorage=repeated_storage(initial.inventory_timeline.intervals)
        result={'robots':count,'seed':seed,'initial_soc':args.initial_soc,'status':status,'robot_collisions':collisions,'pallet_conflicts':pallet_conflicts,
                'early_departures':early,'early_lifts_or_conversions':len(early_lifts),'restorage':len(restorage),'ownership_conflicts':len(ownership),'energy_violations':energy_violations,'energy_check':'event_boundaries',
                'minimum_reserve_margin_wh':min(minimum[r]-m.config.energy_reserve*m.battery.capacity_wh for r,m in initial.clock.meters.items()),
                'charging_sessions':len(dispatcher.charge_runner.sessions) if dispatcher.charge_runner is not None else 0,'repositions':len(dispatcher.repositions),
                'reason':dispatcher.runner.engine.failure}
        results.append(result);print(json.dumps(result,ensure_ascii=False),flush=True)
print(json.dumps({'samples':len(results),'completed':sum(x['status']=='COMPLETED' for x in results),
                  'stalled':sum(x['status']=='STALLED' for x in results)},ensure_ascii=False),flush=True)
if any(x['robot_collisions'] or x['pallet_conflicts'] or x['early_departures'] or x['early_lifts_or_conversions'] or x['restorage'] or x['ownership_conflicts'] or x['energy_violations'] for x in results):
    raise SystemExit(1)
