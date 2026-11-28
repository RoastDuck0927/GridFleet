import unittest
from gridfleet.motion import build_trajectory
from gridfleet.reservations import ReservationConflict, ReservationTable

def traj(path,start=0):
    return build_trajectory(path,cell_size=1,acceleration=1,deceleration=1,max_speed=1,start_time=start)

class ReservationTests(unittest.TestCase):
    def setUp(self): self.table=ReservationTable(3,4,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01)
    def test_head_on_and_stationary_conflicts_are_atomic(self):
        first=self.table.commit('a',traj([(1,0),(1,1),(1,2)]))
        with self.assertRaises(ReservationConflict): self.table.commit('b',traj([(1,2),(1,1),(1,0)]))
        self.assertIsNone(self.table.get('b')); self.assertEqual(self.table.get('a'),first)
        with self.assertRaises(ReservationConflict): self.table.commit('c',traj([(1,2)],start=100))
    def test_replace_only_at_stop_and_conflict_preserves_plan(self):
        old=traj([(1,0),(1,1)])
        initial=self.table.commit('a',old)
        with self.assertRaises(ValueError):
            self.table.replace_at_stop('a',traj([(1,0),(1,1)],start=.5),.5)
        self.assertEqual(self.table.get('a'),initial)
        self.table.commit('b',traj([(1,2)]))
        future=traj([(1,1),(1,2)],start=old.end_time)
        with self.assertRaises(ReservationConflict): self.table.replace_at_stop('a',future,old.end_time)
        self.assertEqual(self.table.get('a'),initial)
    def test_safe_replacement_increments_version_and_retains_history(self):
        old=traj([(1,0),(1,1)]); prior=self.table.commit('a',old)
        new=traj([(1,1),(1,2)],start=old.end_time)
        result=self.table.replace_at_stop('a',new,old.end_time)
        self.assertEqual(result.version,2)
        self.assertTrue(any(x.cell==(1,0) and x.start==0 for x in result.intervals))
        self.assertEqual(prior.version,1)

class ReservationMonotonicTests(unittest.TestCase):
    def test_replacement_cannot_rewrite_committed_history(self):
        table=ReservationTable(3,4,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01)
        old=traj([(1,0),(1,1)]); table.commit('a',old)
        new=traj([(1,1),(1,2)],start=old.end_time)
        current=table.replace_at_stop('a',new,old.end_time)
        with self.assertRaises(ValueError): table.replace_at_stop('a',traj([(1,1)],start=0),0)
        self.assertEqual(table.get('a'),current)

class EnvelopeTests(unittest.TestCase):
    def test_larger_loaded_envelope_is_checked(self):
        table=ReservationTable(4,4,cell_size=1,half_row=.3,half_col=.3,time_buffer=.01)
        table.commit('a',traj([(1,1)]))
        # Conservative cell coverage admits the small envelope on the adjacent
        # cell but rejects the loaded envelope touching the first cell.
        with self.assertRaises(ReservationConflict):
            table.commit('b',traj([(1,2)]),half_row=.3,half_col=.51)

class IndependentGeometryTests(unittest.TestCase):
    def test_accepted_crossing_routes_have_no_sampled_aabb_overlap(self):
        table=ReservationTable(5,5,cell_size=1,half_row=.4,half_col=.4,time_buffer=.02)
        a=traj([(2,0),(2,1),(2,2),(2,3),(2,4)])
        table.commit('a',a)
        # Second robot waits long enough at a disjoint cell before crossing.
        b=traj([(0,2),(1,2),(2,2),(3,2),(4,2)],start=a.end_time+2)
        table.commit('b',b)
        end=int((b.end_time+1)*50)
        for n in range(end+1):
            t=n/50; pa=a.position_at(t); pb=b.position_at(t)
            overlap=abs(pa[0]-pb[0])<=.8 and abs(pa[1]-pb[1])<=.8
            self.assertFalse(overlap,(t,pa,pb))
    def test_crossing_and_following_conflicts(self):
        table=ReservationTable(5,5,cell_size=1,half_row=.4,half_col=.4,time_buffer=.02)
        table.commit('a',traj([(2,0),(2,1),(2,2),(2,3),(2,4)]))
        with self.assertRaises(ReservationConflict): table.commit('cross',traj([(0,2),(1,2),(2,2),(3,2),(4,2)]))
        with self.assertRaises(ReservationConflict): table.commit('follow',traj([(2,0),(2,1),(2,2)],start=1))
