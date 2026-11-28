#!/usr/bin/env python3
"""Independently verify serialized initial-layout removal path evidence."""
import argparse
import json
from math import isfinite
from pathlib import Path
import sys


def verify(data):
    grid=data['map']['grid'];rows=data['map']['rows'];cols=data['map']['cols']
    if type(rows) is not int or type(cols) is not int or rows<=0 or cols<=0 or not isinstance(grid,list) or len(grid)!=rows or any(not isinstance(row,str) or len(row)!=cols or set(row)-set('SAIOCX') for row in grid):raise ValueError('invalid map dimensions or cells')
    fs=data['map']['facilities'];facilities={f['id']:(f['row'],f['col'],f['type']) for f in fs}
    if len(fs)!=len(facilities):raise ValueError('duplicate facility ID')
    inventory=data['inventory'];stock={x['cargo_id']:x for x in inventory}
    if type(data['cargoCount']) is not int or len(stock)!=len(inventory) or len(stock)!=data['cargoCount']:raise ValueError('duplicate or missing cargo')
    for cargo in inventory:
        release=cargo['release_time'];cell=cargo['cell']
        if not isinstance(cargo['cargo_id'],str) or not cargo['cargo_id'] or isinstance(release,bool) or not isinstance(release,(int,float)) or not isfinite(release) or release<0 or not isinstance(cell,(list,tuple)) or len(cell)!=2 or any(type(x) is not int for x in cell):raise ValueError('invalid cargo data')
    cells=[tuple(x['cell']) for x in inventory]
    if len(set(cells))!=len(cells):raise ValueError('duplicate storage cell')
    for r,c in cells:
        if not (0<=r<rows and 0<=c<cols) or grid[r][c]!='S':raise ValueError('cargo outside storage')
    for name in ('searchEvidence','revalidationEvidence'):
        remaining=dict(stock);occupied=set(cells);last=-1
        for event in data[name]:
            cargo=remaining.pop(event['cargo_id'],None)
            if cargo is None:raise ValueError(f'{name}: unknown or duplicate cargo')
            cell=tuple(cargo['cell']);occupied.remove(cell)
            release=event['release_time']
            if isinstance(release,bool) or not isinstance(release,(int,float)) or not isfinite(release) or release!=cargo['release_time'] or release<last:
                raise ValueError(f'{name}: release order violation')
            last=event['release_time']
            outlet=facilities.get(cargo['outbound_port'])
            path=[tuple(x) for x in event['path']]
            if not outlet or outlet[2]!='OUTBOUND' or not (0<=outlet[0]<rows and 0<=outlet[1]<cols) or grid[outlet[0]][outlet[1]]!='O' or not path or any(len(pos)!=2 or any(type(v) is not int for v in pos) for pos in path) or path[0]!=cell or path[-1]!=outlet[:2]:
                raise ValueError(f'{name}: wrong endpoints')
            if any(abs(a[0]-b[0])+abs(a[1]-b[1])!=1 for a,b in zip(path,path[1:])):
                raise ValueError(f'{name}: non-adjacent path')
            for index,(r,c) in enumerate(path):
                if not (0<=r<rows and 0<=c<cols) or (r,c) in occupied:
                    raise ValueError(f'{name}: path leaves map or crosses inventory')
                if index<len(path)-1 and grid[r][c] not in 'SA':
                    raise ValueError(f'{name}: path crosses restricted facility or obstacle')
        if remaining:raise ValueError(f'{name}: missing cargo evidence')
    return len(stock)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('artifact',type=Path);args=p.parse_args()
    try:
        count=verify(json.loads(args.artifact.read_text(encoding='utf-8')))
        print(f'Valid: {count} cargo, two complete removal evidence sequences')
        return 0
    except (OSError,ValueError,KeyError,TypeError,IndexError,json.JSONDecodeError) as exc:
        print(f'Invalid: {exc}',file=sys.stderr);return 1

if __name__=='__main__':raise SystemExit(main())
