"""Build the development preview from an actual small mixed-fleet run."""
import argparse
import json
import os
import tempfile
from pathlib import Path
from gridfleet.config import ScenarioConfig
from gridfleet.fleet_mixed_concurrent import FleetMixedConcurrentDispatcher
from gridfleet.initialize import initialize
from gridfleet.map import WarehouseMap
from gridfleet.metrics import cargo_report
from gridfleet.scenario import Scenario
from gridfleet.workload import Inbound,Outbound,Workload

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument("--output",type=Path,default=Path(__file__).resolve().parents[1]/"preview"/"data.json")
parser.add_argument("--robots",type=int,default=4)
parser.add_argument("--seed",type=int,default=1)
args=parser.parse_args();output=args.output

m=WarehouseMap.from_dict({"schemaVersion":1,"rows":8,"cols":12,"cellSizeMeters":1,
  "grid":["IAAAAAAAAAAO","ASSSSSSSSSSA","AAAAAAAAAAAA","ASSSSSSSSSSA","AAAAAAAAAAAA","ASSSSSSSSSSA","AAAAAAAAAAAA","IAAAACAAAAAO"],
  "facilities":[{"id":"in1","row":0,"col":0,"type":"INBOUND"},{"id":"in2","row":7,"col":0,"type":"INBOUND"},
                {"id":"out1","row":0,"col":11,"type":"OUTBOUND"},{"id":"out2","row":7,"col":11,"type":"OUTBOUND"},
                {"id":"ch","row":7,"col":5,"type":"CHARGING"}]})
inbound=tuple(Inbound(chr(97+i),20*i,"in1" if i%2==0 else "in2") for i in range(4))
outbound=tuple(Outbound(chr(105+i),40*i,"out1" if i%2==0 else "out2") for i in range(4))+tuple(
    Outbound(chr(97+i),120+20*i,"out1" if i%2==0 else "out2") for i in range(4))
work=Workload(inbound,outbound,("i","j","k","l"))
scenario=Scenario.create(m,work,ScenarioConfig(robot_count=args.robots,seed=args.seed))
world=initialize(scenario)
fleet=FleetMixedConcurrentDispatcher(world);ownership=[];port_events=[]
def record_ownership(clock,at,runner):
    current=tuple(sorted(clock.flow.carriers.items()))
    if not ownership or ownership[-1][1]!=current:ownership.append((at,current))
    ports=tuple(sorted((port,cid) for port,cid in {**clock.flow.inbound_active,**clock.flow.outbound_active}.items() if cid is not None))
    if not port_events or port_events[-1][1]!=ports:port_events.append((at,ports))
fleet.runner.add_after_batch(record_ownership)
status=fleet.run();world.flow.validate();report=cargo_report(world.flow)
if status!="COMPLETED":
    import sys
    print("仿真未完成："+str(fleet.runner.engine.failure),file=sys.stderr)
    raise SystemExit(1)
duration=world.flow.time;step=.5;frames=[];owner_index=0;owners={};port_index=0;ports={}
for tick in range(int(duration/step)+2):
    at=min(tick*step,duration);robots=[]
    while owner_index<len(ownership) and ownership[owner_index][0]<=at:
        owners=dict(ownership[owner_index][1]);owner_index+=1
    while port_index<len(port_events) and port_events[port_index][0]<=at:
        ports=dict(port_events[port_index][1]);port_index+=1
    for robot in fleet.robots:
        point=fleet.initial_positions[robot]
        for path in fleet.paths[robot]:
            if path.start_time<=at:point=path.position_at(at)
        robots.append({"id":robot,"row":point[0],"col":point[1],"cargo":owners.get(robot)})
    pallets=[{"id":p.cargo_id,"row":p.cell[0],"col":p.cell[1]} for p in world.inventory_timeline.intervals if p.start<=at<p.end]
    frames.append({"time":at,"robots":robots,"pallets":pallets,
                   "ports":[{"port":port,"id":cid} for port,cid in sorted(ports.items())]})
events=[]
for c in world.flow.records.values():
    if c.arrival_time is not None:events.append({"time":c.arrival_time,"text":c.cargo_id+" 到达入库口"})
    if c.stored_at is not None:events.append({"time":c.stored_at,"text":c.cargo_id+" 完成入库"})
    if c.departed_time is not None:events.append({"time":c.departed_time,"text":c.cargo_id+" 完成出库"})
events.sort(key=lambda e:(e["time"],e["text"]))
data={"map":m.to_dict(),"scenarioHash":scenario.content_hash,"status":status,"duration":duration,"sampleSeconds":step,"frames":frames,"events":events,
      "planned":report.planned_outbound,"completed":report.completed_outbound,"failed":report.failed_outbound,"unfinished":report.unfinished_outbound,
      "robots":len(fleet.robots),"initial":len(world.layout.stocks),"inbound":len(work.inbound),"seed":args.seed}
encoded=json.dumps(data,ensure_ascii=False,separators=(",",":"),allow_nan=False)
with tempfile.NamedTemporaryFile(mode="w",encoding="utf-8",dir=output.parent,prefix=".preview-",delete=False) as stream:
    temporary=Path(stream.name)
    try:stream.write(encoded);stream.flush();os.fsync(stream.fileno())
    except Exception:temporary.unlink(missing_ok=True);raise
try:os.replace(temporary,output)
finally:temporary.unlink(missing_ok=True)
print(json.dumps({"output":str(output),"status":status,"frames":len(frames),"duration":duration,"completed":report.completed_outbound},ensure_ascii=False))
