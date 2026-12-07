"""Run a real, low-load 100x100 scenario and independently check safety.

This is a smoke test, not proof that high-density 100x100 workloads meet any
throughput or frame-rate target. Use system timeout to bound wall-clock time.
"""
from pathlib import Path
import argparse
import json
import sys
from time import perf_counter

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tests'))
from test_continuous_oracle import analytic_collision
from test_fleet_motion import independent_loaded_pallet_collision
from gridfleet.config import ScenarioConfig
from gridfleet.fleet_mixed_concurrent import FleetMixedConcurrentDispatcher
from gridfleet.initialize import initialize
from gridfleet.map import WarehouseMap
from gridfleet.metrics import cargo_report
from gridfleet.motion import Trajectory
from gridfleet.scenario import Scenario
sys.path.insert(0,str(Path(__file__).resolve().parent))
from safety_oracle import early_outbound_lifts_and_conversions,repeated_storage,ownership_conflicts,monitor_ownership_events,executed_fleet_histories
from gridfleet.workload import Inbound,Outbound,Workload

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--robots',type=int,default=4);parser.add_argument('--initial',type=int,default=2);parser.add_argument('--inbound',type=int,default=1);parser.add_argument('--seed',type=int,default=1)
args=parser.parse_args()
if args.robots<=0 or args.initial<0 or args.inbound<0:parser.error('robots must be positive, counts nonnegative')
started=perf_counter();rows=cols=100
cells=[['A' if r in (0,rows-1) or c in (0,cols-1) or r%5==0 or c%5==0 else 'S' for c in range(cols)] for r in range(rows)]
cells[0][0]='I';cells[0][-1]='O';cells[-1][0]='C'
warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':rows,'cols':cols,'cellSizeMeters':1,'grid':[''.join(row) for row in cells],
 'facilities':[{'id':'in','row':0,'col':0,'type':'INBOUND'},{'id':'out','row':0,'col':cols-1,'type':'OUTBOUND'},
               {'id':'charge','row':rows-1,'col':0,'type':'CHARGING'}]})
initial=tuple('initial-a' if i==0 else 'initial-b' if i==1 else f'initial-{i:04}' for i in range(args.initial))
inbound=tuple(Inbound('new' if i==0 else f'new-{i:04}',100*i,'in') for i in range(args.inbound))
outbound=tuple(Outbound(cid,300*i,'out') for i,cid in enumerate(initial))+tuple(Outbound(item.cargo_id,item.arrival_time+500,'out') for item in inbound)
work=Workload(inbound,outbound,initial)
world=initialize(Scenario.create(warehouse,work,ScenarioConfig(robot_count=args.robots,seed=args.seed)));fleet=FleetMixedConcurrentDispatcher(world)
print(json.dumps({'phase':'initialized','wallSeconds':perf_counter()-started,'optimizedInitial':len(world.layout.stocks),'robots':args.robots,'inbound':args.inbound,'seed':args.seed}),flush=True)
minimum={r:m.battery.remaining_wh for r,m in world.clock.meters.items()}
ownership=monitor_ownership_events(fleet.runner)
def record(clock,at,runner):
 for r,m in clock.meters.items():minimum[r]=min(minimum[r],m.battery.remaining_wh)
 cargo,robots=ownership_conflicts(clock.flow.carriers,clock.flow.busy_robots)
 if cargo or robots:ownership.append((at,cargo,robots))
fleet.runner.add_after_batch(record);status=fleet.run();world.flow.validate();report=cargo_report(world.flow)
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
result={'phase':'finished','status':status,'reason':fleet.runner.engine.failure,'logicalSeconds':world.flow.time,'wallSeconds':perf_counter()-started,
 'plannedOutbound':report.planned_outbound,'completedOutbound':report.completed_outbound,'failedOutbound':report.failed_outbound,
 'unfinishedOutbound':report.unfinished_outbound,'chargingSessions':len(fleet.charge_runner.sessions) if fleet.charge_runner is not None else 0,'robotCollisions':collisions,'palletConflicts':pallets,'earlyDepartures':early,'earlyLiftsOrConversions':len(early_lifts),'restorage':len(restorage),'ownershipConflicts':len(ownership),'energyViolationsAtEventBoundaries':energy}
print(json.dumps(result),flush=True)
if status!='COMPLETED' or report.completed_outbound!=args.initial+args.inbound or collisions or pallets or early or early_lifts or restorage or ownership or energy:raise SystemExit(1)
