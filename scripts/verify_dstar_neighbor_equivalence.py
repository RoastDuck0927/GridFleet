from time import monotonic
from unittest.mock import patch
import json,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tests'))
from gridfleet.dstar import DStarLite,_grid_neighbors
from gridfleet.config import ScenarioConfig
from gridfleet.fleet_mixed_concurrent import FleetMixedConcurrentDispatcher
from gridfleet.initialize import initialize
from gridfleet.scenario import Scenario
from gridfleet.workload import Inbound,Outbound,Workload
from test_fleet_mixed import MAP
def original(self,cell):
 r,c=cell
 for n in ((r-1,c),(r,c-1),(r,c+1),(r+1,c)):
  if 0<=n[0]<self.rows and 0<=n[1]<self.cols:yield n
work=Workload((Inbound('a',0,'in1'),Inbound('b',0,'in2')),(Outbound('i',0,'out1'),Outbound('j',0,'out2'),Outbound('k',0,'out1'),Outbound('l',0,'out2'),Outbound('a',90,'out1'),Outbound('b',90,'out2')),('i','j','k','l'))
for robots,seed in ((4,1),(6,3),(8,6)):
 outcomes=[];times=[]
 for method in (original,DStarLite._neighbors):
  world=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=robots,seed=seed)));start=monotonic()
  with patch.object(DStarLite,'_neighbors',method):
   fleet=FleetMixedConcurrentDispatcher(world);status=fleet.run()
  times.append(monotonic()-start)
  outcomes.append((status,fleet.assignments,fleet.inbound_assignments,fleet.crossdock_assignments,fleet.repositions,fleet.paths,tuple((e.time,e.kind,e.entity,e.version) for e in fleet.runner.engine.processed),tuple((r,m.battery.remaining_wh) for r,m in sorted(world.clock.meters.items())),tuple(world.inventory_timeline.intervals)))
 assert outcomes[0]==outcomes[1],(robots,seed)
 print(json.dumps({'robots':robots,'seed':seed,'equivalent':True,'baselineSeconds':times[0],'cachedSeconds':times[1],'cache':str(_grid_neighbors.cache_info())}),flush=True)
