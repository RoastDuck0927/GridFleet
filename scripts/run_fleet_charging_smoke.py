#!/usr/bin/env python3
"""Record a real two-robot run with repeated charging and released outbound work."""
from dataclasses import asdict
from pathlib import Path
import argparse,json,platform,subprocess,time
from gridfleet.config import ScenarioConfig
from gridfleet.fleet_initial_concurrent import FleetInitialConcurrentDispatcher
from gridfleet.initialize import initialize
from gridfleet.map import WarehouseMap
from gridfleet.metrics import cargo_report
from gridfleet.scenario import Scenario
from gridfleet.workload import Outbound,Workload


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--output',required=True,type=Path);args=parser.parse_args()
    head=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip()
    dirty=bool(subprocess.check_output(['git','status','--porcelain'],text=True).strip())
    warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,
        'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','IAACAAO'],
        'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},
                      {'id':'in2','row':4,'col':0,'type':'INBOUND'},
                      {'id':'out1','row':0,'col':6,'type':'OUTBOUND'},
                      {'id':'out2','row':4,'col':6,'type':'OUTBOUND'},
                      {'id':'ch','row':4,'col':3,'type':'CHARGING'}]})
    work=Workload((),(Outbound('a',300000,'out1'),Outbound('b',300000,'out2')),('a','b'))
    scenario=Scenario.create(warehouse,work,ScenarioConfig(robot_count=2,seed=1))
    start=time.perf_counter();world=initialize(scenario);dispatcher=FleetInitialConcurrentDispatcher(world)
    status=dispatcher.run();elapsed=time.perf_counter()-start
    report=cargo_report(world.flow);world.flow.validate()
    if status!='COMPLETED' or report.unfinished_outbound:raise RuntimeError('scenario did not reach terminal completion')
    head_end=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip()
    dirty_end=bool(subprocess.check_output(['git','status','--porcelain'],text=True).strip())
    data={'scope':'two initial-stock tasks after repeated fleet charging; no blocker recovery',
          'scenario_hash':scenario.content_hash,'git_revision':head,'git_revision_end':head_end,
          'git_dirty_before':dirty,'git_dirty_after':dirty_end,'clean_source_snapshot':not dirty and not dirty_end and head==head_end,
          'input':{'map':warehouse.to_dict(),'workload':asdict(work),'config':asdict(scenario.config)},
          'environment':{'platform':platform.platform(),'python':platform.python_version()},
          'execution':{'status':status,'logical_seconds':world.flow.time,'wall_seconds':elapsed},
          'initial_layout':{'stocks':[asdict(x) for x in world.layout.stocks],'score':world.layout.score,
                            'candidates':world.layout.explored_candidates,'evidence':[asdict(x) for x in world.layout.evidence]},
          'robot_starts':dispatcher.initial_positions,'robot_paths':{r:[asdict(t) for t in sorted(dispatcher.charge_runner.paths.get(r,[])+paths,key=lambda t:t.start_time)] for r,paths in dispatcher.paths.items()},
          'charging_sessions':dispatcher.charge_runner.sessions,
          'assignments':dispatcher.assignments,'task_intervals':dispatcher.task_intervals,
          'protected_charger_paths':{r:{'cells':sorted(entry[0]),'budget_wh':entry[1]} for r,entry in dispatcher.protected.items()},
          'events':dispatcher.workload_events.events,'report':asdict(report),
          'cargo':[asdict(x) for x in sorted(world.flow.records.values(),key=lambda x:x.cargo_id)],
          'inventory_history':[asdict(x) for x in world.inventory_timeline.intervals],
          'final_energy_wh':{r:m.battery.remaining_wh for r,m in world.meters.items()}}
    args.output.parent.mkdir(parents=True,exist_ok=True);args.output.write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    print(json.dumps({'output':str(args.output),'status':status,'completed':report.completed_outbound,'planned':report.planned_outbound,
                      'logical_seconds':world.flow.time,'wall_seconds':elapsed}))
if __name__=='__main__':main()
