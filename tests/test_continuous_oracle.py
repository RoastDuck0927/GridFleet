"""Independent piecewise-quadratic AABB collision oracle for small tests.

It does not reuse the occupancy generator or reservation table internals.
"""
import math
import unittest
from gridfleet.motion import build_trajectory
from gridfleet.reservations import ReservationTable, ReservationConflict


def boundaries(t):
    values=[0.0,t.end_time]
    for s in t.segments:
        values.extend((s.start_time,s.start_time+s.profile.acceleration_time,
                       s.start_time+s.profile.acceleration_time+s.profile.cruise_time,s.end_time))
    return values


def local_polynomial(t, midpoint):
    """Return p, velocity, acceleration vectors at midpoint of a motion phase."""
    pos=t.position_at(midpoint); velocity=[0.,0.]; acceleration=[0.,0.]
    for s in t.segments:
        if s.start_time < midpoint < s.end_time:
            axis=0 if s.start[0] != s.end[0] else 1
            sign=1 if s.end[axis]>s.start[axis] else -1
            local=midpoint-s.start_time
            speed=s.profile.velocity_at(local)
            if local<s.profile.acceleration_time: accel=s.profile.acceleration
            elif local<s.profile.acceleration_time+s.profile.cruise_time: accel=0
            else: accel=-s.profile.deceleration
            velocity[axis]=sign*speed; acceleration[axis]=sign*accel
            break
    return pos,velocity,acceleration


def roots(a,b,c):
    if abs(a)<1e-12:
        return [] if abs(b)<1e-12 else [-c/b]
    disc=b*b-4*a*c
    if disc<0:return []
    r=math.sqrt(max(0,disc))
    return [(-b-r)/(2*a),(-b+r)/(2*a)]


def analytic_collision(a,b,half_a,half_b):
    finish=max(a.end_time,b.end_time)+1
    cuts=sorted(set(x for x in boundaries(a)+boundaries(b)+[0.,finish] if 0<=x<=finish))
    limit=half_a+half_b
    for start,end in zip(cuts,cuts[1:]):
        mid=(start+end)/2
        pa,va,aa=local_polynomial(a,mid);pb,vb,ab=local_polynomial(b,mid)
        coefficients=[(.5*(aa[i]-ab[i]),va[i]-vb[i],pa[i]-pb[i]) for i in range(2)]
        candidates=[start-mid,end-mid]
        for x,y,z in coefficients:
            for bound in (-limit,limit):
                candidates.extend(root for root in roots(x,y,z-bound) if start-mid <= root <= end-mid)
        candidates=sorted(candidates)
        checks=candidates+[(left+right)/2 for left,right in zip(candidates,candidates[1:])]
        for dt in checks:
            if all(abs(x*dt*dt+y*dt+z)<=limit+1e-9 for x,y,z in coefficients): return True
    return False


def trajectory(path,start=0):
    return build_trajectory(path,cell_size=1,acceleration=.5,deceleration=1,max_speed=2,start_time=start)

class AnalyticOracleTests(unittest.TestCase):
    def test_oracle_detects_crossing_between_samples(self):
        a=trajectory([(2,0),(2,1),(2,2),(2,3),(2,4)])
        b=trajectory([(0,2),(1,2),(2,2),(3,2),(4,2)])
        self.assertTrue(analytic_collision(a,b,.4,.4))
        table=ReservationTable(5,5,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01)
        table.commit('a',a)
        with self.assertRaises(ReservationConflict):table.commit('b',b)

    def test_every_accepted_plan_passes_independent_continuous_oracle(self):
        a=trajectory([(2,0),(2,1),(2,2),(2,3),(2,4)])
        for delay in (0,1,2,3,4,5,6,8,12):
            b=trajectory([(0,2),(1,2),(2,2),(3,2),(4,2)],delay)
            table=ReservationTable(5,5,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01)
            table.commit('a',a)
            try: table.commit('b',b)
            except ReservationConflict: continue
            self.assertFalse(analytic_collision(a,b,.4,.4),delay)

class RandomAnalyticOracleTests(unittest.TestCase):
    def test_fixed_seed_varied_routes(self):
        import random
        rng=random.Random(29)
        def path(start,end):
            result=[start];r,c=start
            # Move along one axis then the other, randomly choose order.
            axes=[0,1]
            if rng.randrange(2):axes.reverse()
            for axis in axes:
                while (r,c)[axis]!=end[axis]:
                    if axis==0:r+=1 if end[0]>r else -1
                    else:c+=1 if end[1]>c else -1
                    result.append((r,c))
            return result
        accepted=0
        for _ in range(200):
            cells=[(rng.randrange(5),rng.randrange(5)) for _ in range(4)]
            a=trajectory(path(cells[0],cells[1]),rng.randrange(4))
            b=trajectory(path(cells[2],cells[3]),rng.randrange(15))
            table=ReservationTable(5,5,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01)
            table.commit('a',a)
            try:table.commit('b',b)
            except ReservationConflict:continue
            accepted+=1
            self.assertFalse(analytic_collision(a,b,.4,.4),(cells,a,b))
        self.assertGreater(accepted,0)
