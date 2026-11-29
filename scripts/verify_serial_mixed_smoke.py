#!/usr/bin/env python3
"""Independently check a recorded serial smoke artifact's basic invariants.

This does not prove continuous collision freedom, optimality, or fleet safety.
"""
from pathlib import Path
import argparse
import json


def require(condition,message):
    if not condition:raise ValueError(message)


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('artifact',type=Path)
    data=json.loads(parser.parse_args().artifact.read_text(encoding='utf-8'))
    work=data['input']['workload'];grid=data['input']['map']['grid'];cargo=data['cargo'];report=data['report']
    ids={item['cargo_id'] for item in work['outbound']};records={item['cargo_id']:item for item in cargo}
    require(len(records)==len(cargo) and set(records)==ids,'cargo IDs or original plan count differ')
    releases={item['cargo_id']:item['release_time'] for item in work['outbound']}
    for cid,item in records.items():
        require(item['state'] in ('DEPARTED','REJECTED'),'order not terminal')
        if item['state']=='DEPARTED':
            require(item['outbound_started']>=releases[cid],'early outbound')
            require(item['departed_time']>=item['outbound_started']+data['input']['config']['outbound_processing_time'],'early port departure')
    completed=sum(x['state']=='DEPARTED' for x in cargo);failed=sum(x['state']=='REJECTED' for x in cargo)
    require((report['planned_outbound'],report['completed_outbound'],report['failed_outbound'],report['unfinished_outbound'])==(len(ids),completed,failed,0),'report denominator or terminal totals differ')
    history=data['inventory_history'];require(len({x['cargo_id'] for x in history})==len(history),'cargo stored more than once')
    for index,item in enumerate(history):
        r,c=item['cell'];require(grid[r][c]=='S','inventory outside storage')
        require(item['start']<=item['end'] and item['end']>=releases[item['cargo_id']],'inventory cleared before release')
        for other in history[index+1:]:
            if item['cell']==other['cell']:
                require(item['end']<=other['start'] or other['end']<=item['start'],'overlapping pallet occupancy')
    layout=data['initial_layout'];require(len(layout['stocks'])==len(work['initial'])==len(layout['evidence']),'initial layout evidence missing')
    occupied={tuple(x['cell']):x['cargo_id'] for x in layout['stocks']}
    require(len(occupied)==len(layout['stocks']) and set(occupied.values())==set(work['initial']),'initial allocation mismatch')
    facilities={item['id']:(item['row'],item['col']) for item in data['input']['map']['facilities']}
    ports={item['cargo_id']:item['outbound_port'] for item in work['outbound']}
    previous=-1
    for step in layout['evidence']:
        cid=step['cargo_id'];path=[tuple(p) for p in step['path']]
        source=next(cell for cell,owner in occupied.items() if owner==cid)
        require(path and path[0]==source and path[-1]==facilities[ports[cid]],'invalid initial evidence endpoints')
        require(step['release_time']==releases[cid] and step['release_time']>=previous,'invalid initial release order')
        previous=step['release_time']
        require(all(abs(a[0]-b[0])+abs(a[1]-b[1])==1 for a,b in zip(path,path[1:])),'nonadjacent initial evidence')
        require(all(0<=r<len(grid) and 0<=c<len(grid[r]) and grid[r][c]!='X' and (grid[r][c] not in 'IOC' or (r,c)==path[-1]) and ((r,c) not in occupied or (r,c)==source) for r,c in path),'initial evidence blocked')
        del occupied[source]
    arrivals=[x['cargo_id'] for x in work['inbound']]
    admissions=[x[2] for x in data['events'] if x[1]=='ADMIT']
    require(admissions==arrivals,'single-port FIFO order differs')
    print(json.dumps({'verified':True,'cargo':len(ids),'completed':completed,'failed':failed,'scope':'recorded invariants only'}))

if __name__=='__main__':main()
