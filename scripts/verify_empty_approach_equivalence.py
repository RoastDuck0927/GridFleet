"""Compare real mixed-fleet dispatch with and without empty-approach pruning."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tests"))
import json
from unittest.mock import patch
from gridfleet.config import ScenarioConfig
from gridfleet.fleet_mixed_concurrent import FleetMixedConcurrentDispatcher
from gridfleet.initialize import initialize
from gridfleet.scenario import Scenario
from gridfleet.workload import Inbound,Outbound,Workload
from test_fleet_mixed import MAP

class Original(FleetMixedConcurrentDispatcher):
    def _filter_outbound_robots(self,flow,ready,outbound_robots,components,at):
        all_storage={(r,c) for r,row in enumerate(flow.map.grid) for c,k in enumerate(row) if k=='S'}
        robots={robot for entries in outbound_robots.values() for robot in entries}
        return outbound_robots,{robot:all_storage for robot in robots}
work=Workload((Inbound('a',0,'in1'),Inbound('b',0,'in2')),
    (Outbound('i',0,'out1'),Outbound('j',0,'out2'),Outbound('k',0,'out1'),Outbound('l',0,'out2'),
    Outbound('a',90,'out1'),Outbound('b',90,'out2')),('i','j','k','l'))
counts=[0,0]
for robots in (4,6,8):
    for seed in range(1,9):
        outcomes=[]
        for index,cls in enumerate((Original,FleetMixedConcurrentDispatcher)):
            world=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=robots,seed=seed)))
            fleet=cls(world)
            with patch.object(fleet,'_offer',wraps=fleet._offer) as calls:
                status=fleet.run();counts[index]+=calls.call_count
            outcomes.append((status,fleet.assignments,fleet.inbound_assignments,fleet.crossdock_assignments,
                fleet.repositions,fleet.paths,tuple((e.time,e.kind,e.entity,e.version) for e in fleet.runner.engine.processed),
                tuple((r,m.battery.remaining_wh) for r,m in sorted(world.clock.meters.items())),tuple(world.inventory_timeline.intervals)))
        assert outcomes[0]==outcomes[1],(robots,seed)
        print(json.dumps({'robots':robots,'seed':seed,'status':outcomes[0][0]}),flush=True)
print(json.dumps({'cases':24,'original_offers':counts[0],'filtered_offers':counts[1]}))
