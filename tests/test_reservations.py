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

class ProposalTests(unittest.TestCase):
    def test_stale_version_is_rejected_without_mutation(self):
        table=ReservationTable(3,4,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01)
        old=traj([(1,0)]);table.commit('a',old)
        first=table.propose_at_stop('a',traj([(1,0),(1,1)],start=0),0)
        stale=table.propose_at_stop('a',traj([(1,0),(2,0)],start=0),0)
        committed=table.commit_proposal(first)
        with self.assertRaises(ReservationConflict):table.commit_proposal(stale)
        self.assertEqual(table.get('a'),committed)
    def test_commit_rechecks_new_static_occupancy(self):
        table=ReservationTable(3,4,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01)
        old=table.commit('a',traj([(1,0)]))
        candidate=table.propose_at_stop('a',traj([(1,0),(1,1)],start=0),0)
        with self.assertRaises(ReservationConflict):table.commit_proposal(candidate,blocked_cells={(1,1)})
        self.assertEqual(table.get('a'),old)

class ProposalIntegrityTests(unittest.TestCase):
    def test_forged_or_replayed_proposal_rejected(self):
        from dataclasses import replace
        table=ReservationTable(3,4,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01)
        table.commit('a',traj([(1,0)]))
        candidate=table.propose_at_stop('a',traj([(1,0),(1,1)],start=0),0)
        forged=replace(candidate,intervals=())
        with self.assertRaises(ValueError):table.commit_proposal(forged)
        table.commit_proposal(candidate)
        with self.assertRaises(ValueError):table.commit_proposal(candidate)

class ConcurrentProposalTests(unittest.TestCase):
    def test_second_proposal_rechecks_other_robots(self):
        table=ReservationTable(3,4,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01)
        table.commit('a',traj([(1,0)]));b_old=table.commit('b',traj([(1,2)]))
        a=table.propose_at_stop('a',traj([(1,0),(1,1)],start=0),0)
        b=table.propose_at_stop('b',traj([(1,2),(1,1)],start=0),0)
        table.commit_proposal(a)
        with self.assertRaises(ReservationConflict):table.commit_proposal(b)
        self.assertEqual(table.get('b'),b_old)

class ReservationClockTests(unittest.TestCase):
    def test_clock_prevents_past_plan_or_stale_prepared_commit(self):
        table=ReservationTable(3,4,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01)
        old=table.commit('a',traj([(1,0)]))
        proposal=table.propose_at_stop('a',traj([(1,0),(1,1)],start=1),1)
        table.advance_to(2)
        with self.assertRaises(ReservationConflict):table.commit_proposal(proposal)
        with self.assertRaises(ValueError):table.propose_at_stop('a',traj([(1,0)],start=1),1)
        with self.assertRaises(ValueError):table.advance_to(1)
        with self.assertRaises(ValueError):table.commit('b',traj([(2,0)]))
        self.assertEqual(table.get('a'),old)

class AtomicOperationTests(unittest.TestCase):
    def test_locked_operation_cannot_be_interrupted(self):
        table=ReservationTable(3,4,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01)
        table.commit('a',traj([(1,0)]))
        operation=table.replace_at_stop('a',traj([(1,0)],start=0),0,locked_until=2)
        with self.assertRaises(ValueError):table.replace_at_stop('a',traj([(1,0)],start=1),1)
        self.assertEqual(table.get('a'),operation)
        result=table.replace_at_stop('a',traj([(1,0),(1,1)],start=2),2)
        self.assertEqual(result.version,3)

class MinimumFootprintTests(unittest.TestCase):
    def test_smaller_than_robot_envelope_is_rejected(self):
        table=ReservationTable(3,4,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01)
        with self.assertRaises(ValueError):table.commit('a',traj([(1,1)]),half_row=.1,half_col=.4)
        self.assertIsNone(table.get('a'))

class StaticInventoryTests(unittest.TestCase):
    def test_loaded_path_rejects_stock_but_empty_path_can_pass_under(self):
        table=ReservationTable(3,4,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01)
        path=traj([(1,0),(1,1),(1,2)])
        with self.assertRaises(ReservationConflict):table.commit('loaded',path,blocked_cells={(1,1)})
        self.assertIsNone(table.get('loaded'))
        # Empty robots can pass beneath stationary pallets; the physical map
        # still supplies obstacles and facilities independently.
        self.assertIsNotNone(table.commit('empty',path,blocked_cells=set()))

class StructuredReservationConflictTests(unittest.TestCase):
    def test_moving_holder_reports_real_cell_and_finite_release(self):
        table=ReservationTable(3,4,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01)
        holder=table.commit('holder',traj([(1,0),(1,1),(1,2)]))
        with self.assertRaises(ReservationConflict) as caught:table.commit('waiter',traj([(1,1)]))
        conflict=caught.exception
        self.assertEqual(conflict.holder,'holder');self.assertEqual(conflict.cell,(1,1))
        self.assertIsNotNone(conflict.expected_release)
        self.assertTrue(any(x.cell==(1,1) and x.end==conflict.expected_release for x in holder.intervals))
        self.assertIsNone(table.get('waiter'))
    def test_stationary_holder_has_no_predicted_release(self):
        table=ReservationTable(3,4,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01)
        table.commit('holder',traj([(1,1)]))
        with self.assertRaises(ReservationConflict) as caught:table.commit('waiter',traj([(1,1)]))
        self.assertEqual((caught.exception.holder,caught.exception.cell,caught.exception.expected_release),('holder',(1,1),None))
    def test_static_block_has_no_fabricated_vehicle_holder(self):
        table=ReservationTable(3,4,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01)
        with self.assertRaises(ReservationConflict) as caught:table.commit('waiter',traj([(1,1)]),blocked_cells={(1,1)})
        self.assertEqual((caught.exception.holder,caught.exception.cell,caught.exception.expected_release),(None,(1,1),None))
