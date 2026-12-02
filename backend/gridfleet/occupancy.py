"""Conservative continuous-time cell coverage for axis-aligned trajectories.

This generates occupancy intervals, not a traffic manager. Callers must check
against static obstacles, inventory, facilities, and other reservations.
"""
from dataclasses import dataclass
from math import floor, inf, isfinite
from gridfleet.motion import MotionProfile, StraightSegment, Trajectory

@dataclass(frozen=True)
class CellInterval:
    cell: tuple[int,int]
    start: float
    end: float


def coverage(trajectory: Trajectory, rows: int, cols: int, *, cell_size: float,
             half_row: float, half_col: float, time_buffer: float) -> tuple[CellInterval,...]:
    if not isinstance(trajectory,Trajectory):raise ValueError('invalid trajectory')
    if isinstance(trajectory.start_time,bool) or not isinstance(trajectory.start_time,(int,float)) or not isfinite(trajectory.start_time) or trajectory.start_time<0:
        raise ValueError('invalid trajectory start time')
    if type(rows) is not int or type(cols) is not int or rows<=0 or cols<=0:
        raise ValueError('invalid grid dimensions')
    values=(cell_size,half_row,half_col,time_buffer)
    if any(isinstance(v,bool) or not isinstance(v,(int,float)) or not isfinite(v) for v in values):
        raise ValueError('coverage parameters must be finite')
    if cell_size<=0 or half_row<=0 or half_col<=0 or time_buffer<=0:
        raise ValueError('dimensions and time buffer must be positive')
    # Expand, never shrink, the envelope at floating-point boundaries.
    epsilon=max(1e-12,abs(cell_size)*1e-12)
    half_row+=epsilon;half_col+=epsilon
    extents=(half_row,half_col); bounds=(rows*cell_size,cols*cell_size)
    if not isinstance(trajectory.segments,tuple) or any(not isinstance(s,StraightSegment) for s in trajectory.segments):
        raise ValueError('invalid trajectory segments')
    points=[trajectory.initial]+[s.end for s in trajectory.segments]
    for point in points:
        if not isinstance(point,tuple) or len(point)!=2 or any(isinstance(v,bool) or not isinstance(v,(int,float)) or not isfinite(v) for v in point):
            raise ValueError('invalid trajectory point')
        if any(point[i]-extents[i]<0 or point[i]+extents[i]>bounds[i] for i in range(2)):
            raise ValueError('body envelope leaves the grid')
    intervals=[]
    def candidates(a,b,extent,limit):
        # Include a full extra cell on each side for floating-point boundary
        # rounding; the original exact geometric tests still filter candidates.
        lo=(min(a,b)-extent)/cell_size;hi=(max(a,b)+extent)/cell_size
        if not isfinite(lo) or not isfinite(hi):return range(limit)
        return range(max(0,floor(lo)-1),min(limit,floor(hi)+2))
    def add(cell,begin,end):
        intervals.append(CellInterval(cell,max(0.0,begin-time_buffer),end+time_buffer if end!=inf else inf))
    def stationary(pos,begin,end):
        if end<=begin:return
        for r in candidates(pos[0],pos[0],half_row,rows):
            for c in candidates(pos[1],pos[1],half_col,cols):
                if (pos[0]+half_row>=r*cell_size and pos[0]-half_row<=(r+1)*cell_size and
                    pos[1]+half_col>=c*cell_size and pos[1]-half_col<=(c+1)*cell_size):
                    add((r,c),begin,end)
    last=trajectory.initial; last_time=0.0
    for segment in trajectory.segments:
        if not isinstance(segment,StraightSegment) or not isinstance(segment.profile,MotionProfile) or isinstance(segment.start_time,bool) or not isinstance(segment.start_time,(int,float)) or not isfinite(segment.start_time):
            raise ValueError('invalid trajectory segment')
        expected=MotionProfile.build(segment.profile.distance,segment.profile.acceleration,segment.profile.deceleration,segment.profile.max_speed)
        if segment.profile!=expected:
            raise ValueError('invalid motion profile')
        if segment.start_time<max(last_time,trajectory.start_time) or segment.start!=last:
            raise ValueError('discontinuous trajectory')
        stationary(last,last_time,segment.start_time)
        a,b=segment.start,segment.end
        moving=[i for i in range(2) if a[i]!=b[i]]
        if len(moving)!=1: raise ValueError('trajectory segment must move on one axis')
        axis=moving[0]; other=1-axis
        if abs(abs(b[axis]-a[axis])-segment.profile.distance)>1e-8:
            raise ValueError('segment length does not match profile')
        sign=1 if b[axis]>a[axis] else -1
        for r in candidates(a[0],b[0],half_row,rows):
            for c in candidates(a[1],b[1],half_col,cols):
                indices=(r,c)
                other_low=indices[other]*cell_size; other_high=other_low+cell_size
                if a[other]+extents[other]<other_low or a[other]-extents[other]>other_high:
                    continue
                low=indices[axis]*cell_size-extents[axis]
                high=(indices[axis]+1)*cell_size+extents[axis]
                if sign>0: enter,leave=low-a[axis],high-a[axis]
                else: enter,leave=a[axis]-high,a[axis]-low
                enter=max(0.0,enter); leave=min(segment.profile.distance,leave)
                if enter>leave:continue
                add((r,c), segment.start_time+segment.profile.time_at_distance(enter),
                    segment.start_time+segment.profile.time_at_distance(leave))
        last=segment.end;last_time=segment.end_time
    stationary(last,last_time,inf)
    # Merge overlapping buffered intervals on each resource.
    merged=[]
    for item in sorted(intervals,key=lambda x:(x.cell,x.start,x.end)):
        if merged and merged[-1].cell==item.cell and item.start<=merged[-1].end:
            previous=merged[-1]
            merged[-1]=CellInterval(item.cell,previous.start,max(previous.end,item.end))
        else:merged.append(item)
    return tuple(merged)
