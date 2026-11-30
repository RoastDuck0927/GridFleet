"""Reproduce bounded mixed-fleet recovery samples and independent safety checks."""
from pathlib import Path
import json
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

work=Workload((Inbound("a",0,"in1"),Inbound("b",0,"in2")),
    (Outbound("i",0,"out1"),Outbound("j",0,"out2"),Outbound("k",0,"out1"),Outbound("l",0,"out2"),
     Outbound("a",90,"out1"),Outbound("b",90,"out2")),("i","j","k","l"))
results=[]
for count in (4,6,8):
    for seed in range(1,9):
        initial=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=count,seed=seed)))
        dispatcher=FleetMixedConcurrentDispatcher(initial);status=dispatcher.run();initial.flow.validate()
        histories={r:Trajectory(tuple(s for p in dispatcher.paths[r] for s in p.segments),dispatcher.initial_positions[r],0) for r in dispatcher.robots}
        collisions=sum(analytic_collision(histories[r],histories[o],.475,.475) for i,r in enumerate(dispatcher.robots) for o in dispatcher.robots[i+1:])
        loaded=[(cid,robot,pickup,end) for cid,robot,_,_,pickup,end in dispatcher.inbound_intervals+dispatcher.task_intervals]
        loaded.extend((cid,robot,at,end) for at,robot,cid,end in dispatcher.crossdock_conversions)
        pallet_conflicts=sum(independent_loaded_pallet_collision(histories[robot],pallet.cell,max(start,pallet.start),min(end,pallet.end))
            for cid,robot,start,end in loaded for pallet in initial.inventory_timeline.intervals if pallet.cargo_id!=cid)
        early=sum(c.departed_time is not None and c.departed_time<c.release_time for c in initial.flow.records.values())
        energy_violations=sum(m.battery.remaining_wh<m.config.energy_reserve*m.battery.capacity_wh for m in initial.clock.meters.values())
        result={'robots':count,'seed':seed,'status':status,'robot_collisions':collisions,'pallet_conflicts':pallet_conflicts,
                'early_departures':early,'energy_violations':energy_violations,'repositions':len(dispatcher.repositions),
                'reason':dispatcher.runner.engine.failure}
        results.append(result);print(json.dumps(result,ensure_ascii=False),flush=True)
print(json.dumps({'samples':len(results),'completed':sum(x['status']=='COMPLETED' for x in results),
                  'stalled':sum(x['status']=='STALLED' for x in results)},ensure_ascii=False),flush=True)
if any(x['robot_collisions'] or x['pallet_conflicts'] or x['early_departures'] or x['energy_violations'] for x in results):
    raise SystemExit(1)
