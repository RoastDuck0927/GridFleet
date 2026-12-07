import ast,json,subprocess,sys,textwrap
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tests'))
from gridfleet import flow as flow_module
from gridfleet.config import ScenarioConfig
from gridfleet.fleet_mixed_concurrent import FleetMixedConcurrentDispatcher
from gridfleet.initialize import initialize
from gridfleet.scenario import Scenario
from gridfleet.workload import Inbound,Outbound,Workload
from test_fleet_mixed import MAP
text=subprocess.check_output(['git','show','d765a88:backend/gridfleet/flow.py'],text=True,cwd=ROOT)
tree=ast.parse(text);cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='CargoFlow');fn=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='validate')
source=textwrap.dedent(''.join(text.splitlines(keepends=True)[fn.lineno-1:fn.end_lineno]));ns=dict(flow_module.__dict__);exec(source,ns);baseline=ns['validate']
work=Workload((Inbound('a',0,'in1'),Inbound('b',0,'in2')),(Outbound('i',0,'out1'),Outbound('j',0,'out2'),Outbound('k',0,'out1'),Outbound('l',0,'out2'),Outbound('a',90,'out1'),Outbound('b',90,'out2')),('i','j','k','l'))
w=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=4,seed=1)));fleet=FleetMixedConcurrentDispatcher(w)
fields=('pending_robot','pending_until','pending_plan_version','pending_inbound_robot','pending_inbound_until','pending_inbound_version','claimed_inbound_robot','claimed_inbound_version','claimed_outbound_robot','claimed_outbound_version','pending_outbound_robot','pending_outbound_until','pending_outbound_version','pending_delivery_until','pending_delivery_version','pending_drop_until','pending_drop_version')
counts={'batches':0,'cases':0}
def result(method,flow):
 try:method(flow);return ('ok',)
 except Exception as e:return(type(e).__name__,str(e))
def compare(clock,at,runner):
 flow=clock.flow;counts['batches']+=1
 assert result(baseline,flow)==result(type(flow).validate,flow)
 for record in flow.records.values():
  for field in fields:
   before=getattr(record,field)
   if before is not None:continue
   setattr(record,field,'R-TEST' if field.endswith('_robot') else 1)
   try:
    a=result(baseline,flow);b=result(type(flow).validate,flow);assert a==b,(at,record.cargo_id,field,a,b)
    counts['cases']+=1
   finally:setattr(record,field,before)
fleet.runner.add_after_batch(compare);status=fleet.run();w.flow.validate()
print(json.dumps({'status':status,**counts}),flush=True)

# A repeatable microbenchmark on real generated orders; shared-machine timing is
# diagnostic and does not imply an end-to-end speed or throughput guarantee.
from time import perf_counter
from gridfleet.map import default_map
from gridfleet.workload import generate_workload
from gridfleet.storage import validate_temporal
warehouse=default_map()
generated=generate_workload(warehouse,seed=42,inbound_count=1000,initial_storage_rate=0)
flow=flow_module.CargoFlow(warehouse,generated,(),validate_temporal(warehouse,()))
timings={}
for name,method in (("baseline",baseline),("current",type(flow).validate)):
    started=perf_counter()
    for _ in range(1000):method(flow)
    timings[name]=perf_counter()-started
print(json.dumps({"generatedCargo":len(flow.records),"iterations":1000,"seconds":timings}),flush=True)
