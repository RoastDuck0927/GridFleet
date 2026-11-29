#!/usr/bin/env python3
"""Independently verify recorded fleet smoke paths and terminal invariants.

Uses piecewise-quadratic continuous AABB intersection, not the reservation
implementation. This only verifies the finite recorded small scenario.
"""
from pathlib import Path
import argparse,json,math


def require(condition,message):
    if not condition:raise ValueError(message)


def roots(a,b,c):
    if abs(a)<1e-12:return [] if abs(b)<1e-12 else [-c/b]
    disc=b*b-4*a*c
    if disc<0:return []
    d=math.sqrt(max(0,disc));return [(-b-d)/(2*a),(-b+d)/(2*a)]


def phase_state(segments,initial,t):
    pos=list(initial);velocity=[0.,0.];accel=[0.,0.]
    for seg in segments:
        start=seg['start_time'];p=seg['profile'];ta=p['acceleration_time'];tc=p['cruise_time'];td=p['deceleration_time'];end=start+ta+tc+td
        if t<=start:break
        if t>=end:pos=list(seg['end']);continue
        dt=t-start;axis=0 if seg['start'][0]!=seg['end'][0] else 1
        direction=1 if seg['end'][axis]>seg['start'][axis] else -1
        if dt<ta:
            dist=.5*p['acceleration']*dt*dt;speed=p['acceleration']*dt;a=p['acceleration']
        elif dt<ta+tc:
            dist=.5*p['acceleration']*ta*ta+p['peak_speed']*(dt-ta);speed=p['peak_speed'];a=0
        else:
            remaining=end-t;dist=p['distance']-.5*p['deceleration']*remaining*remaining;speed=p['deceleration']*remaining;a=-p['deceleration']
        pos=list(seg['start']);pos[axis]+=direction*dist;velocity[axis]=direction*speed;accel[axis]=direction*a
        break
    return pos,velocity,accel


def continuous_collision(a,b,start_a,start_b,limits,horizon,begin=0.):
    if horizon<=begin:return False
    cuts={begin,horizon}
    for segment in a+b:
        p=segment['profile'];start=segment['start_time'];ta=p['acceleration_time'];tc=p['cruise_time'];td=p['deceleration_time']
        cuts.update((start,start+ta,start+ta+tc,start+ta+tc+td))
    cuts=sorted(x for x in cuts if begin<=x<=horizon)
    for left,right in zip(cuts,cuts[1:]):
        mid=(left+right)/2;pa,va,aa=phase_state(a,start_a,mid);pb,vb,ab=phase_state(b,start_b,mid)
        polynomials=[(.5*(aa[i]-ab[i]),va[i]-vb[i],pa[i]-pb[i]) for i in range(2)]
        candidates=[left-mid,right-mid]
        for axis,(x,y,z) in enumerate(polynomials):
            for bound in (-limits[axis],limits[axis]):
                candidates.extend(t for t in roots(x,y,z-bound) if left-mid<=t<=right-mid)
        candidates.sort();checks=candidates+[(x+y)/2 for x,y in zip(candidates,candidates[1:])]
        if any(all(abs(x*t*t+y*t+z)<=limits[axis]+1e-9 for axis,(x,y,z) in enumerate(polynomials)) for t in checks):return True
    return False


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('artifact',type=Path);args=parser.parse_args()
    data=json.loads(args.artifact.read_text(encoding='utf-8'));cfg=data['input']['config'];work=data['input']['workload']
    starts=data['robot_starts'];paths=data['robot_paths'];robots=sorted(starts)
    require(len(robots)>=2 and set(paths)==set(robots),'robot identities mismatch')
    trajectories={}
    for robot in robots:
        previous=starts[robot];last=0.;segments=[]
        for path in paths[robot]:
            require(path['initial']==previous and path['start_time']>=last-1e-9,'trajectory discontinuity')
            for segment in path['segments']:
                require(segment['start']==previous and segment['start_time']>=last-1e-9,'segment continuity/time invalid')
                p=segment['profile'];duration=p['acceleration_time']+p['cruise_time']+p['deceleration_time']
                require(duration>0 and p['distance']>0 and (segment['start'][0]==segment['end'][0] or segment['start'][1]==segment['end'][1]),'invalid motion segment')
                require(p['acceleration']>0 and p['deceleration']>0 and p['peak_speed']>0 and p['peak_speed']<=cfg['max_speed']+1e-9,'invalid speed profile')
                require(abs(p['acceleration']-cfg['acceleration'])<1e-9 and abs(p['deceleration']-cfg['deceleration'])<1e-9,'profile parameters differ from scenario')
                require(abs(p['acceleration_time']*p['acceleration']-p['peak_speed'])<1e-8 and abs(p['deceleration_time']*p['deceleration']-p['peak_speed'])<1e-8,'profile speed discontinuity')
                integrated=.5*p['peak_speed']*(p['acceleration_time']+p['deceleration_time'])+p['peak_speed']*p['cruise_time']
                require(abs(integrated-p['distance'])<1e-8 and p['cruise_time']>=0,'profile distance mismatch')
                require(abs(abs(segment['end'][0]-segment['start'][0])+abs(segment['end'][1]-segment['start'][1])-p['distance'])<1e-8,'motion distance mismatch')
                last=segment['start_time']+duration;previous=segment['end'];segments.append(segment)
            last=max(last,path['start_time'])
        trajectories[robot]=segments
    limits=(2*(max(cfg['robot_length'],cfg['pallet_length'])/2+cfg['safety_margin']),
            2*(max(cfg['robot_width'],cfg['pallet_width'])/2+cfg['safety_margin']))
    for index,robot in enumerate(robots):
        for other in robots[index+1:]:
            require(not continuous_collision(trajectories[robot],trajectories[other],starts[robot],starts[other],limits,data['execution']['logical_seconds']),'continuous vehicle envelopes collide')
    records={x['cargo_id']:x for x in data['cargo']};releases={x['cargo_id']:x['release_time'] for x in work['outbound']}
    require(set(records)==set(releases) and len(data['cargo'])==len(records),'cargo conservation mismatch')
    require(all(x['state']=='DEPARTED' and x['outbound_started']>=releases[cid] and x['departed_time']>=x['outbound_started']+cfg['outbound_processing_time'] for cid,x in records.items()),'invalid outbound completion')
    history=data['inventory_history'];require(len({x['cargo_id'] for x in history})==len(history),'initial cargo moved')
    original={x['cargo_id']:x['cell'] for x in data['initial_layout']['stocks']}
    require({x['cargo_id']:x['cell'] for x in history}==original,'initial storage changed')
    require(all(x['end']>=releases[x['cargo_id']] for x in history),'stock cleared before release')
    if 'task_intervals' in data:
        def end_time(segment):
            p=segment['profile']
            return segment['start_time']+p['acceleration_time']+p['cruise_time']+p['deceleration_time']
        require(any(a['start_time']<end_time(b) and b['start_time']<end_time(a) for i,r in enumerate(robots) for other in robots[i+1:] for a in trajectories[r] for b in trajectories[other]),'no actual concurrent movement')
        for cid,robot,assigned,arrival,pickup,end in data['task_intervals']:
            require(robot in trajectories and cid in records and assigned<=arrival<=pickup<=end,'invalid task interval')
            for pallet in history:
                if pallet['cargo_id']==cid:continue
                begin=max(pickup,pallet['start']);finish=min(end,pallet['end'])
                center=[pallet['cell'][0]+.5,pallet['cell'][1]+.5]
                require(not continuous_collision(trajectories[robot],[],starts[robot],center,limits,finish,begin),'loaded robot intersects another stored pallet')
    require(all(v>=cfg['energy_reserve']*cfg['battery_capacity_wh'] for v in data['final_energy_wh'].values()),'energy below reserve')
    require(data['report']['planned_outbound']==len(records)==data['report']['completed_outbound'],'report count mismatch')
    print(json.dumps({'verified':True,'robots':len(robots),'cargo':len(records),'continuous_collision':False,'scope':'recorded finite scenario only'}))
if __name__=='__main__':main()
