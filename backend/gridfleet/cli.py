"""CLI for implemented input operations; simulation is not yet exposed."""
import argparse
from pathlib import Path
import sys

from gridfleet import __version__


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
    args=parser.parse_args()
    if args.command is None:
        parser.print_help();return 0
    from gridfleet.map import WarehouseMap, default_map
    from gridfleet.workload import generate_workload, load_workload, save_template
    try:
        if args.command=='map-default':
            args.output.write_text(default_map().to_json()+'\n',encoding='utf-8')
        elif args.command=='workload-template':save_template(args.output)
        else:
            m=WarehouseMap.from_json(args.map.read_text(encoding='utf-8'))
            if args.command=='map-validate':print(f'Valid map: {m.rows}x{m.cols}, {len(m.facilities)} facilities')
            elif args.command=='workload-validate':
                w=load_workload(args.workbook,m)
                print(f'Valid workload: {len(w.initial)} initial, {len(w.inbound)} inbound, {len(w.outbound)} outbound')
            else:
                w=generate_workload(m,seed=args.seed,initial_count=args.initial_count,inbound_count=args.inbound_count,
                                    interval_seconds=args.interval,storage_seconds=args.storage_duration)
                save_template(args.output,w)
        return 0
    except (ValueError,OSError) as exc:
        print(str(exc),file=sys.stderr);return 1

if __name__=='__main__':raise SystemExit(main())
