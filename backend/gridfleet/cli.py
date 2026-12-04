"""CLI for validated inputs and real single-scenario headless simulation."""
import argparse
from dataclasses import asdict
import json
import os
from pathlib import Path
import sys
import tempfile

from gridfleet import __version__


def _write_json_atomic(path: Path, data: dict) -> None:
    encoded=json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+'\n'
    temporary=None
    try:
        with tempfile.NamedTemporaryFile(mode='w',encoding='utf-8',dir=path.parent,prefix='.gridfleet-',delete=False) as file:
            temporary=Path(file.name)
            file.write(encoded);file.flush();os.fsync(file.fileno())
        os.replace(temporary,path)
        temporary=None
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def _write_bytes_atomic(path: Path, data: bytes) -> None:
    temporary=None
    try:
        with tempfile.NamedTemporaryFile(mode='wb',dir=path.parent,prefix='.gridfleet-',delete=False) as file:
            temporary=Path(file.name)
            file.write(data);file.flush();os.fsync(file.fileno())
        os.replace(temporary,path);temporary=None
    finally:
        if temporary is not None:temporary.unlink(missing_ok=True)


def main() -> int:
    parser=argparse.ArgumentParser(prog='gridfleet',description='GridFleet warehouse simulation')
    parser.add_argument('--version',action='version',version=f'%(prog)s {__version__}')
    commands=parser.add_subparsers(dest='command')
    validate_map=commands.add_parser('map-validate',help='validate a map JSON file')
    validate_map.add_argument('map',type=Path)
    make_map=commands.add_parser('map-default',help='write the default 30x50 map JSON')
    make_map.add_argument('output',type=Path)
    template=commands.add_parser('workload-template',help='write an empty XLSX template')
    template.add_argument('output',type=Path)
    validate_workload=commands.add_parser('workload-validate',help='validate a workload XLSX against a map')
    validate_workload.add_argument('map',type=Path);validate_workload.add_argument('workbook',type=Path)
    generate=commands.add_parser('workload-generate',help='generate a reproducible workload XLSX')
    generate.add_argument('map',type=Path);generate.add_argument('output',type=Path)
    generate.add_argument('--seed',type=int,default=42);generate.add_argument('--initial-count',type=int,default=0)
    generate.add_argument('--inbound-count',type=int,required=True)
    generate.add_argument('--interval',type=float,default=30);generate.add_argument('--storage-duration',type=float,default=300)
    init=commands.add_parser('initialize',help='optimize initial inventory and place robots; does not run simulation')
    init.add_argument('map',type=Path);init.add_argument('workbook',type=Path);init.add_argument('output',type=Path)
    init.add_argument('--seed',type=int,default=42);init.add_argument('--robots',type=int,default=30)
    init.add_argument('--progress',action='store_true')
    simulate=commands.add_parser('simulate',help='run one real headless scenario and write a JSON report')
    simulate.add_argument('map',type=Path);simulate.add_argument('workbook',type=Path);simulate.add_argument('output',type=Path)
    simulate.add_argument('--seed',type=int,default=42);simulate.add_argument('--robots',type=int,default=30)
    simulate.add_argument('--assignment',choices=('hungarian','nearest'),default='hungarian')
    simulate.add_argument('--preempt-min-wait',type=float,default=300.0)
    simulate.add_argument('--preempt-min-gain',type=int,default=500)
    simulate.add_argument('--preempt-cooldown',type=float,default=30.0)
    simulate.add_argument('--recovery-fallback-attempts',type=int,default=80)
    simulate.add_argument('--progress',action='store_true')
    simulate.add_argument('--journal',type=Path,help='write an optional checked event and trajectory journal')
    simulate.add_argument('--archive',type=Path,help='store the run and complete event journal in an archive')
    archive_list=commands.add_parser('archive-list',help='list archived runs')
    archive_list.add_argument('archive',type=Path)
    archive_report=commands.add_parser('archive-report',help='read an archived report')
    archive_report.add_argument('archive',type=Path);archive_report.add_argument('run_id')
    archive_export=commands.add_parser('archive-export',help='export verified archived data')
    archive_export.add_argument('archive',type=Path);archive_export.add_argument('run_id');archive_export.add_argument('output',type=Path)
    archive_export.add_argument('--format',choices=('json','csv','xlsx','png'),required=True)
    archive_export.add_argument('--language',choices=('zh','en'),default='zh')
    archive_replay=commands.add_parser('archive-replay',help='replay an archived run')
    archive_replay.add_argument('archive',type=Path);archive_replay.add_argument('run_id');archive_replay.add_argument('--time',type=float,required=True)
    serve=commands.add_parser('serve',help='serve the local simulation API on loopback')
    serve.add_argument('--archive',type=Path,required=True);serve.add_argument('--port',type=int,default=8766)
    replay=commands.add_parser('replay',help='reconstruct recorded state at a logical time')
    replay.add_argument('journal',type=Path);replay.add_argument('--time',type=float,required=True)
    args=parser.parse_args()
    if args.command is None:
        parser.print_help();return 0
    from gridfleet.map import WarehouseMap, default_map
    from gridfleet.workload import generate_workload, load_workload, save_template
    try:
        if args.command=='serve':
            if not 1<=args.port<=65535:raise ValueError('invalid port')
            import uvicorn
            from gridfleet.api import create_app
            uvicorn.run(create_app(args.archive),host='127.0.0.1',port=args.port)
        elif args.command in ('archive-list','archive-report','archive-replay','archive-export'):
            from gridfleet.run_archive import RunArchive
            archive=RunArchive(args.archive)
            if args.command=='archive-list':value=archive.list()
            else:
                archived_report,envelope=archive.load(args.run_id)
                if args.command=='archive-report':value=archived_report
                elif args.command=='archive-export':
                    if args.output.resolve().is_relative_to(args.archive.resolve()):
                        raise ValueError('export output must be outside archive directory')
                    from gridfleet.exports import export_run
                    content,_,_=export_run(archived_report,envelope,args.format,language=args.language)
                    _write_bytes_atomic(args.output,content)
                    value={'runId':args.run_id,'path':str(args.output),'format':args.format}
                else:
                    from gridfleet.journal import open_journal
                    value=open_journal(envelope).seek(args.time)
            print(json.dumps(value,ensure_ascii=False,allow_nan=False))
        elif args.command=='replay':
            from gridfleet.journal import open_journal
            envelope=json.loads(args.journal.read_text(encoding='utf-8'))
            print(json.dumps(open_journal(envelope).seek(args.time),ensure_ascii=False,allow_nan=False))
        elif args.command=='map-default':
            args.output.write_text(default_map().to_json()+'\n',encoding='utf-8')
        elif args.command=='workload-template':save_template(args.output)
        else:
            m=WarehouseMap.from_json(args.map.read_text(encoding='utf-8'))
            if args.command=='map-validate':print(f'Valid map: {m.rows}x{m.cols}, {len(m.facilities)} facilities')
            elif args.command=='workload-validate':
                w=load_workload(args.workbook,m)
                print(f'Valid workload: {len(w.initial)} initial, {len(w.inbound)} inbound, {len(w.outbound)} outbound')
            elif args.command=='simulate':
                from gridfleet.config import ScenarioConfig
                from gridfleet.headless import run_headless
                from gridfleet.scenario import Scenario
                inputs=(args.map.resolve(),args.workbook.resolve())
                if args.output.resolve() in inputs:
                    raise ValueError('output must differ from input files')
                if args.journal is not None and args.journal.resolve() in (*inputs,args.output.resolve()):
                    raise ValueError('journal must differ from input and report files')
                if args.archive is not None:
                    archive_root=args.archive.resolve()
                    destinations=(args.output,) if args.journal is None else (args.output,args.journal)
                    if any(path.resolve().is_relative_to(archive_root) for path in destinations):
                        raise ValueError("report and journal must be outside the archive directory")
                    if archive_root.joinpath("runs.sqlite3") in inputs:
                        raise ValueError("archive database must differ from input files")
                workload=load_workload(args.workbook,m)
                config=ScenarioConfig(seed=args.seed,robot_count=args.robots,assignment=args.assignment,
                    preempt_min_wait=args.preempt_min_wait,preempt_min_gain=args.preempt_min_gain,
                    preempt_cooldown=args.preempt_cooldown,recovery_fallback_attempts=args.recovery_fallback_attempts)
                scenario=Scenario.create(m,workload,config)
                def report(p):
                    print(json.dumps(asdict(p),ensure_ascii=False),file=sys.stderr,flush=True)
                result=run_headless(scenario,progress=report if args.progress else None,record_journal=args.journal is not None or args.archive is not None)
                if args.journal is not None or args.archive is not None:
                    journal=result.pop("journal")
                if args.archive is not None:
                    from gridfleet.run_archive import RunArchive
                    run_id=RunArchive(args.archive).store(result,journal)
                    result["archive"]={"directory":str(args.archive),"runId":run_id}
                if args.journal is not None:
                    _write_json_atomic(args.journal,journal)
                    result["journal"]={"path":str(args.journal),"sha256":journal["sha256"],"runId":journal["payload"]["runId"]}
                _write_json_atomic(args.output,result)
                state=result['status']['status']
                print(f"{state}: {args.output}")
                if state!='COMPLETED':return 2
            elif args.command=='initialize':
                from gridfleet.config import ScenarioConfig
                from gridfleet.initialize import initialize
                from gridfleet.scenario import Scenario
                workload=load_workload(args.workbook,m)
                scenario=Scenario.create(m,workload,ScenarioConfig(seed=args.seed,robot_count=args.robots))
                def report(p):
                    print(json.dumps(asdict(p),ensure_ascii=False),file=sys.stderr,flush=True)
                result=initialize(scenario,progress=report if args.progress else None)
                data={'schemaVersion':1,'scenarioHash':scenario.content_hash,'seed':args.seed,
                      'initialCargoCount':len(result.layout.stocks),'score':result.layout.score,
                      'scoreBreakdown':dict(result.layout.score_breakdown),'examinedCandidates':result.layout.explored_candidates,
                      'inventory':[asdict(item) for item in result.layout.stocks],
                      'evidence':[asdict(item) for item in result.layout.evidence],
                      'robots':[{'id':rid,'cell':cell,'energyWh':result.batteries[rid].remaining_wh}
                                for rid,cell in sorted(result.robot_positions.items())]}
                _write_json_atomic(args.output,data)
            else:
                w=generate_workload(m,seed=args.seed,initial_count=args.initial_count,inbound_count=args.inbound_count,
                                    interval_seconds=args.interval,storage_seconds=args.storage_duration)
                save_template(args.output,w)
        return 0
    except (ValueError,OSError) as exc:
        print(str(exc),file=sys.stderr);return 1

if __name__=='__main__':raise SystemExit(main())
