"""Run a real, low-load 100x100 scenario and independently check safety.

This is a smoke test, not proof that high-density 100x100 workloads meet any
throughput or frame-rate target. Use system timeout to bound wall-clock time.
"""
from pathlib import Path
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
from gridfleet.workload import Inbound,Outbound,Workload

started=perf_counter();rows=cols=100
cells=[['A' if r in (0,rows-1) or c in (0,cols-1) or r%5==0 or c%5==0 else 'S' for c in range(cols)] for r in range(rows)]
cells[0][0]='I';cells[0][-1]='O';cells[-1][0]='C'
warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':rows,'cols':cols,'cellSizeMeters':1,'grid':[''.join(row) for row in cells],
 'facilities':[{'id':'in','row':0,'col':0,'type':'INBOUND'},{'id':'out','row':0,'col':cols-1,'type':'OUTBOUND'},
               {'id':'charge','row':rows-1,'col':0,'type':'CHARGING'}]})
work=Workload((Inbound('new',0,'in'),),(Outbound('initial-a',0,'out'),Outbound('initial-b',300,'out'),Outbound('new',500,'out')),('initial-a','initial-b'))
world=initialize(Scenario.create(warehouse,work,ScenarioConfig(robot_count=4,seed=1)));fleet=FleetMixedConcurrentDispatcher(world)
print(json.dumps({'phase':'initialized','wallSeconds':perf_counter()-started,'optimizedInitial':len(world.layout.stocks),'robots':4}),flush=True)
minimum={r:m.battery.remaining_wh for r,m in world.clock.meters.items()}
def record(clock,at,runner):
 for r,m in clock.meters.items():minimum[r]=min(minimum[r],m.battery.remaining_wh)
fleet.runner.add_after_batch(record);status=fleet.run();world.flow.validate();report=cargo_report(world.flow)
histories={r:Trajectory(tuple(s for p in fleet.paths[r] for s in p.segments),fleet.initial_positions[r],0) for r in fleet.robots}
collisions=sum(analytic_collision(histories[r],histories[o],.475,.475) for i,r in enumerate(fleet.robots) for o in fleet.robots[i+1:])
loaded=[(cid,r,pickup,end) for cid,r,_,_,pickup,end in fleet.inbound_intervals+fleet.task_intervals]
loaded.extend((cid,r,at,end) for at,r,cid,end in fleet.crossdock_conversions)
pallets=sum(independent_loaded_pallet_collision(histories[r],p.cell,max(start,p.start),min(end,p.end))
 for cid,r,start,end in loaded for p in world.inventory_timeline.intervals if p.cargo_id!=cid)
early=sum(c.departed_time is not None and c.departed_time<c.release_time for c in world.flow.records.values())
energy=sum(minimum[r]<m.config.energy_reserve*m.battery.capacity_wh for r,m in world.clock.meters.items())
result={'phase':'finished','status':status,'reason':fleet.runner.engine.failure,'logicalSeconds':world.flow.time,'wallSeconds':perf_counter()-started,
 'plannedOutbound':report.planned_outbound,'completedOutbound':report.completed_outbound,'failedOutbound':report.failed_outbound,
 'unfinishedOutbound':report.unfinished_outbound,'robotCollisions':collisions,'palletConflicts':pallets,'earlyDepartures':early,'energyViolationsAtEventBoundaries':energy}
print(json.dumps(result),flush=True)
if status!='COMPLETED' or report.completed_outbound!=3 or collisions or pallets or early or energy:raise SystemExit(1)
