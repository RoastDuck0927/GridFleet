#!/usr/bin/env python3
"""Run a fixed, small, real single-robot integration scenario.

This is evidence for an incremental core, not a benchmark of the default
fleet, a comparison experiment, or an M4 acceptance claim.
"""
from dataclasses import asdict
from pathlib import Path
import argparse
import json
import platform
import resource
import subprocess
import time

from gridfleet.config import ScenarioConfig
from gridfleet.initialize import initialize
from gridfleet.map import WarehouseMap
from gridfleet.metrics import cargo_report
from gridfleet.scenario import Scenario
from gridfleet.serial_mixed_dispatch import SerialMixedDispatcher
from gridfleet.workload import Inbound,Outbound,Workload


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    git_revision=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip()
    git_dirty=bool(subprocess.check_output(['git','status','--porcelain'],text=True).strip())
    warehouse=WarehouseMap.from_dict({'schemaVersion':1,'rows':3,'cols':6,'cellSizeMeters':1,
        'grid':['IAXXXX','CASSSO','XXXXXX'],
        'facilities':[{'id':'in','row':0,'col':0,'type':'INBOUND'},
                      {'id':'charge','row':1,'col':0,'type':'CHARGING'},
                      {'id':'out','row':1,'col':5,'type':'OUTBOUND'}]})
    work=Workload((Inbound('a',0,'in'),Inbound('b',1,'in'),Inbound('c',2,'in')),
         (Outbound('initial',10,'out'),Outbound('a',30,'out'),Outbound('b',1,'out'),Outbound('c',50,'out')),('initial',))
    scenario=Scenario.create(warehouse,work,ScenarioConfig(robot_count=1,seed=42))
    started=time.perf_counter();world=initialize(scenario);dispatcher=SerialMixedDispatcher(world)
    status=dispatcher.run();elapsed=time.perf_counter()-started
    world.flow.validate();report=cargo_report(world.flow)
    if status!='COMPLETED' or report.unfinished_outbound or report.planned_outbound!=len(work.outbound):
        raise RuntimeError('scenario did not reach a consistent terminal state')
    git_revision_end=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip()
    git_dirty_after=bool(subprocess.check_output(['git','status','--porcelain'],text=True).strip())
    result={'scope':'fixed single-robot mixed smoke scenario; not full fleet acceptance',
            'scenario_hash':scenario.content_hash,'git_revision':git_revision,'git_revision_end':git_revision_end,
            'git_dirty_before':git_dirty,'git_dirty_after':git_dirty_after,
            'clean_source_snapshot':not git_dirty and not git_dirty_after and git_revision==git_revision_end,
            'input':{'map':warehouse.to_dict(),'workload':asdict(work),'config':asdict(scenario.config)},
            'environment':{'platform':platform.platform(),'python':platform.python_version()},
            'execution':{'status':status,'logical_seconds':world.flow.time,'wall_seconds':elapsed,
                         'peak_rss_platform_units':resource.getrusage(resource.RUSAGE_SELF).ru_maxrss},
            'initial_layout':{'stocks':[asdict(x) for x in world.layout.stocks],'score':world.layout.score,
                'candidates':world.layout.explored_candidates,'evidence':[asdict(x) for x in world.layout.evidence]},
            'robot_start':world.robot_positions,'report':asdict(report),
            'cargo':[asdict(item) for item in sorted(world.flow.records.values(),key=lambda x:x.cargo_id)],
            'inventory_history':[asdict(x) for x in world.inventory_timeline.intervals],
            'events':dispatcher.workload_events.events,'assignments':dispatcher.assignments,
            'charging_sessions':dispatcher.charge_sessions}
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    print(json.dumps({'output':str(args.output),'status':status,'planned':report.planned_outbound,
                      'completed':report.completed_outbound,'failed':report.failed_outbound,
                      'logical_seconds':world.flow.time,'wall_seconds':elapsed},ensure_ascii=False))

if __name__=='__main__':main()
