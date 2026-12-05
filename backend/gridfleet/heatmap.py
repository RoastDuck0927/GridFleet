"""Integrate actual recorded robot center positions over event time intervals."""
from math import ceil,floor,isfinite


def robot_center_heatmap(replay):
    """Return center-cell vehicle seconds for the recorded run, not predictions.

    Each event snapshot supplies the trajectory actually committed for the
    following interval; crossings use the recorded analytic motion profile.
    Multiple robots add their time. A stopped robot contributes to its cell.
    """
    warehouse=replay.payload['map'];rows=warehouse['rows'];cols=warehouse['cols'];size=warehouse['cellSizeMeters']
    totals={};snapshots=replay.snapshots
    for previous,current in zip(snapshots,snapshots[1:]):
        begin=previous['time'];end=current['time']
        if end<=begin:continue
        if set(previous['robots'])!=set(current['robots']):raise ValueError('robot set changed within journal')
        for record in previous['robots'].values():
            trajectory=replay.trajectories[record['trajectory']];cuts={begin,end}
            for segment in trajectory.segments:
                if begin<segment.start_time<end:cuts.add(segment.start_time)
                if begin<segment.end_time<end:cuts.add(segment.end_time)
                axis=0 if segment.start[0]!=segment.end[0] else 1
                a=segment.start[axis];b=segment.end[axis];low,high=sorted((a,b))
                for index in range(floor(low/size)+1,ceil(high/size)):
                    boundary=index*size;distance=abs(boundary-a)
                    if not 0<distance<segment.profile.distance:continue
                    at=segment.start_time+segment.profile.time_at_distance(distance)
                    if begin<at<end:cuts.add(at)
            points=sorted(cuts)
            for a,b in zip(points,points[1:]):
                position=trajectory.position_at(a+(b-a)/2);cell=(floor(position[0]/size),floor(position[1]/size))
                if not (0<=cell[0]<rows and 0<=cell[1]<cols):raise ValueError('recorded trajectory leaves map')
                totals[cell]=totals.get(cell,0.0)+(b-a)
    if any(not isfinite(value) or value<0 for value in totals.values()):raise ValueError('invalid heatmap duration')
    return {'schemaVersion':1,'metric':'robot_center_seconds','duration':replay.duration,
            'robotSeconds':sum(totals.values()),'maxSeconds':max(totals.values(),default=None),
            'cells':[{'cell':list(cell),'seconds':value} for cell,value in sorted(totals.items())]}
