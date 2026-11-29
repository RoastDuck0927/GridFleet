#!/usr/bin/env python3
"""Independently check charging records in the finite fleet smoke artifact.

Run verify_fleet_initial_smoke.py too for trajectory and cargo invariants.
"""
import argparse,json,math
from pathlib import Path


def require(condition,message):
    if not condition:raise ValueError(message)


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('artifact',type=Path);args=parser.parse_args()
    data=json.loads(args.artifact.read_text(encoding='utf-8'));cfg=data['input']['config'];sessions=data['charging_sessions']
    require(len(sessions)>=3,'expected repeated real charging sessions')
    counts={r:0 for r in data['robot_starts']}
    for robot,station,start,end,before,after in sessions:
        require(robot in counts and end>=start>=0 and 0<=before<=after<=cfg['battery_capacity_wh'],'invalid charging session')
        require(math.isclose(after-before,cfg['charging_power']*(end-start)/3600,abs_tol=1e-6),'charging energy differs from elapsed time')
        require(math.isclose(after,cfg['charge_target']*cfg['battery_capacity_wh'],abs_tol=1e-6),'target not reached')
        counts[robot]+=1
    require(max(counts.values())>=2,'no robot charged twice')
    for i,a in enumerate(sessions):
        for b in sessions[i+1:]:
            if a[1]==b[1]:require(a[3]<=b[2] or b[3]<=a[2],'charging station used by two robots at once')
    require(data['execution']['status']=='COMPLETED','simulation not completed')
    require(data['clean_source_snapshot'],'source snapshot is not clean')
    print(json.dumps({'sessions':len(sessions),'per_robot':counts,'charging_energy_checked':True}))

if __name__=='__main__':main()
