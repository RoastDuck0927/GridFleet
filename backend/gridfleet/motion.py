"""Continuous straight-line rest-to-rest motion profiles in SI units."""
from dataclasses import dataclass
from math import isfinite, sqrt


def _number(value, name):
    if isinstance(value,bool) or not isinstance(value,(int,float)) or not isfinite(value):
        raise ValueError(f'{name} must be finite')
    return float(value)

@dataclass(frozen=True)
class MotionProfile:
    distance: float
    acceleration: float
    deceleration: float
    max_speed: float
    peak_speed: float
    acceleration_time: float
    cruise_time: float
    deceleration_time: float

    @classmethod
    def build(cls, distance, acceleration, deceleration, max_speed):
        d=_number(distance,'distance'); a=_number(acceleration,'acceleration')
        b=_number(deceleration,'deceleration'); v=_number(max_speed,'max_speed')
        if d<0 or min(a,b,v)<=0: raise ValueError('distance must be nonnegative and parameters positive')
        if d==0: return cls(d,a,b,v,0,0,0,0)
        peak=min(v,sqrt(2*d/(1/a+1/b)))
        ta=peak/a; td=peak/b
        cruise=max(0.0,(d-peak*peak/(2*a)-peak*peak/(2*b))/peak)
        return cls(d,a,b,v,peak,ta,cruise,td)

    @property
    def duration(self): return self.acceleration_time+self.cruise_time+self.deceleration_time

    def position_at(self, time):
        t=_number(time,'time')
        if t<=0: return 0.0
        if t>=self.duration: return self.distance
        ta=self.acceleration_time; tc=self.cruise_time
        if t<ta: return .5*self.acceleration*t*t
        da=.5*self.acceleration*ta*ta
        if t<ta+tc: return da+self.peak_speed*(t-ta)
        remaining=self.duration-t
        return self.distance-.5*self.deceleration*remaining*remaining

    def velocity_at(self,time):
        t=_number(time,'time')
        if t<=0 or t>=self.duration: return 0.0
        if t<self.acceleration_time: return self.acceleration*t
        if t<self.acceleration_time+self.cruise_time: return self.peak_speed
        return self.deceleration*(self.duration-t)

    def time_at_distance(self, distance):
        x=_number(distance,'distance')
        if not 0<=x<=self.distance: raise ValueError('distance outside profile')
        if x==0:return 0.0
        if x==self.distance:return self.duration
        da=.5*self.acceleration*self.acceleration_time**2
        end_cruise=da+self.peak_speed*self.cruise_time
        if x<=da:return sqrt(2*x/self.acceleration)
        if x<=end_cruise:return self.acceleration_time+(x-da)/self.peak_speed
        return self.duration-sqrt(2*(self.distance-x)/self.deceleration)


def braking_distance(speed, deceleration):
    speed=_number(speed,'speed'); deceleration=_number(deceleration,'deceleration')
    if speed<0 or deceleration<=0: raise ValueError('invalid braking parameters')
    return speed*speed/(2*deceleration)

@dataclass(frozen=True)
class StraightSegment:
    start: tuple[float, float]
    end: tuple[float, float]
    start_time: float
    profile: MotionProfile

    @property
    def end_time(self): return self.start_time+self.profile.duration

    def position_at(self, time):
        if self.profile.distance == 0: return self.start
        ratio=self.profile.position_at(time-self.start_time)/self.profile.distance
        return tuple(a+(b-a)*ratio for a,b in zip(self.start,self.end))

@dataclass(frozen=True)
class Trajectory:
    segments: tuple[StraightSegment, ...]
    initial: tuple[float, float]
    start_time: float

    @property
    def end_time(self): return self.segments[-1].end_time if self.segments else self.start_time

    def position_at(self,time):
        t=_number(time,'time'); last=self.initial
        for segment in self.segments:
            if t<segment.start_time:return last
            if t<=segment.end_time:return segment.position_at(t)
            last=segment.end
        return last

    def velocity_at(self,time):
        t=_number(time,'time')
        for segment in self.segments:
            if segment.start_time <= t <= segment.end_time:
                return segment.profile.velocity_at(t-segment.start_time)
        return 0.0


def build_trajectory(path, *, cell_size, acceleration, deceleration, max_speed,
                     direction_change_time=1.0, start_time=0.0):
    size=_number(cell_size,'cell_size'); turn=_number(direction_change_time,'direction_change_time')
    now=_number(start_time,'start_time')
    if size<=0 or turn<0 or now<0:raise ValueError('invalid trajectory parameters')
    cells=tuple(path)
    if not cells: raise ValueError('path is empty')
    for cell in cells:
        if not isinstance(cell,tuple) or len(cell)!=2 or any(type(x) is not int for x in cell):
            raise ValueError('path cells must be integer coordinate pairs')
    steps=[]
    for a,b in zip(cells,cells[1:]):
        delta=(b[0]-a[0],b[1]-a[1])
        if abs(delta[0])+abs(delta[1])!=1:raise ValueError('path must consist of adjacent four-way moves')
        steps.append(delta)
    initial=((cells[0][0]+.5)*size,(cells[0][1]+.5)*size)
    if not steps:
        # Validate kinematic parameters even for a stationary trajectory.
        MotionProfile.build(0,acceleration,deceleration,max_speed)
        return Trajectory((),initial,now)
    groups=[]; first=0
    for index in range(1,len(steps)+1):
        if index==len(steps) or steps[index]!=steps[first]:
            groups.append((cells[first],cells[index],index-first)); first=index
    segments=[]
    for i,(a,b,length) in enumerate(groups):
        if i: now+=turn
        profile=MotionProfile.build(length*size,acceleration,deceleration,max_speed)
        start=((a[0]+.5)*size,(a[1]+.5)*size)
        end=((b[0]+.5)*size,(b[1]+.5)*size)
        segments.append(StraightSegment(start,end,now,profile)); now+=profile.duration
    return Trajectory(tuple(segments),initial,start_time)


def validate_kinematics(trajectory: Trajectory, config) -> None:
    """Reject noncanonical profiles, discontinuities and early direction changes."""
    from gridfleet.config import ScenarioConfig
    if not isinstance(trajectory,Trajectory) or not isinstance(config,ScenarioConfig):raise ValueError('invalid trajectory or configuration')
    start=_number(trajectory.start_time,'trajectory start')
    if start<0 or not isinstance(trajectory.segments,tuple):raise ValueError('invalid trajectory start or segments')
    previous=None;last=trajectory.initial
    for segment in trajectory.segments:
        if not isinstance(segment,StraightSegment) or not isinstance(segment.profile,MotionProfile):raise ValueError('invalid motion segment')
        begin=_number(segment.start_time,'segment start')
        if segment.start!=last or begin<start or (previous is not None and begin<previous.end_time):
            raise ValueError('discontinuous motion trajectory')
        profile=MotionProfile.build(segment.profile.distance,config.acceleration,config.deceleration,config.max_speed)
        if profile!=segment.profile:raise ValueError('trajectory kinematics do not match robot configuration')
        delta=(segment.end[0]-segment.start[0],segment.end[1]-segment.start[1])
        if (delta[0]==0)==(delta[1]==0) or abs(abs(delta[0])+abs(delta[1])-profile.distance)>1e-8:
            raise ValueError('invalid straight segment geometry')
        if previous is not None:
            old=(previous.end[0]-previous.start[0],previous.end[1]-previous.start[1])
            old_direction=(0 if old[0]==0 else (1 if old[0]>0 else -1),0 if old[1]==0 else (1 if old[1]>0 else -1))
            new_direction=(0 if delta[0]==0 else (1 if delta[0]>0 else -1),0 if delta[1]==0 else (1 if delta[1]>0 else -1))
            if old_direction!=new_direction and begin<previous.end_time+config.direction_change_time:
                raise ValueError('direction change time is insufficient')
        previous=segment;last=segment.end
