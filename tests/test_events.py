import unittest
from gridfleet.events import EventEngine

class EventTests(unittest.TestCase):
    def test_order_same_time_cascade_pause_step_and_stale(self):
        seen=[]; advances=[]
        def handler(e,engine):
            seen.append(e.kind)
            if e.kind=='first':engine.schedule(2,2,'cascade')
        eng=EventEngine(handler,advance=lambda a,b:advances.append((a,b)))
        eng.set_version('r',2)
        eng.schedule(2,3,'later');eng.schedule(2,1,'first')
        eng.schedule(2,0,'stale',entity='r',version=1)
        eng.schedule(9,1,'future');eng.start();eng.pause()
        self.assertEqual(eng.step(),3); self.assertEqual(seen,['first','cascade','later'])
        self.assertEqual(eng.status,'PAUSED');self.assertEqual(eng.time,2)
        self.assertEqual(eng.next_time,9);self.assertEqual(advances,[(0,2)])
        eng.resume();eng.step();self.assertEqual(eng.time,9);self.assertIsNone(eng.next_time)
        self.assertEqual(eng.step(),0)
    def test_reject_past_and_bounded_same_time_loop(self):
        def handler(e,eng):eng.schedule(eng.time,1,'again')
        eng=EventEngine(handler,max_same_time=3);eng.schedule(1,1,'again');eng.start()
        with self.assertRaises(RuntimeError):eng.step()
        self.assertEqual(eng.status,'FAILED');self.assertIn('limit',eng.failure)
        with self.assertRaises(ValueError):eng.schedule(0,1,'past')
    def test_versions_never_move_backwards(self):
        eng=EventEngine(lambda e,x:None);eng.set_version('r',2)
        with self.assertRaises(ValueError):eng.set_version('r',1)

class TerminationTests(unittest.TestCase):
    def test_future_events_prevent_stall_or_completion(self):
        eng=EventEngine(lambda e,x:None);eng.schedule(100,0,'future');eng.start()
        with self.assertRaises(ValueError):eng.stall('waiting')
        with self.assertRaises(ValueError):eng.finish(all_terminal=True)
        eng.step()
        with self.assertRaises(ValueError):eng.finish(all_terminal=False)
        eng.finish(all_terminal=True);self.assertEqual(eng.status,'COMPLETED')
    def test_stall_needs_real_reason(self):
        eng=EventEngine(lambda e,x:None);eng.start()
        with self.assertRaises(ValueError):eng.stall('')
        eng.stall('no recovery route');self.assertEqual(eng.status,'STALLED')

class BatchDispatchTests(unittest.TestCase):
    def test_dispatch_only_after_all_same_time_events_and_repeat_if_needed(self):
        seen=[]
        def handle(e,engine):seen.append(e.kind)
        def dispatch(at,engine):
            seen.append('dispatch')
            if seen.count('dispatch')==1:engine.schedule(at,0,'created')
        eng=EventEngine(handle,after_batch=dispatch)
        eng.schedule(2,1,'arrival');eng.schedule(2,0,'release');eng.start();eng.step()
        self.assertEqual(seen,['release','arrival','dispatch','created','dispatch'])
    def test_zero_time_dispatch_loop_is_bounded(self):
        def dispatch(at,engine):engine.schedule(at,0,'again')
        eng=EventEngine(lambda e,x:None,after_batch=dispatch,max_same_time=3)
        eng.schedule(1,0,'first');eng.start()
        with self.assertRaises(RuntimeError):eng.step()
        self.assertEqual(eng.status,'FAILED')

class ReservationVersionIntegrationTests(unittest.TestCase):
    def test_replaced_trajectory_invalidates_old_completion_event(self):
        from gridfleet.motion import build_trajectory
        from gridfleet.reservations import ReservationTable
        def traj(path):return build_trajectory(path,cell_size=1,acceleration=1,deceleration=1,max_speed=1)
        table=ReservationTable(3,4,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01)
        old=table.commit('r',traj([(1,0)]));seen=[]
        eng=EventEngine(lambda e,x:seen.append(e.kind),advance=lambda a,b:table.advance_to(b))
        eng.set_version('r',old.version);eng.schedule(1,0,'old',entity='r',version=old.version)
        new=table.replace_at_stop('r',traj([(1,0),(1,1)]),0)
        eng.set_version('r',new.version);eng.schedule(new.trajectory.end_time,0,'new',entity='r',version=new.version)
        eng.start()
        while eng.next_time is not None:eng.step()
        self.assertEqual(seen,['new']);self.assertEqual(eng.time,new.trajectory.end_time)

class StaleFutureTests(unittest.TestCase):
    def test_stale_future_does_not_advance_clock_or_prevent_completion(self):
        eng=EventEngine(lambda e,x:None);eng.set_version('r',2)
        eng.schedule(100,0,'obsolete',entity='r',version=1);eng.start()
        self.assertIsNone(eng.next_time);self.assertEqual(eng.step(),0)
        self.assertEqual(eng.time,0)
        eng.finish(all_terminal=True);self.assertEqual(eng.status,'COMPLETED')

class TerminalImmutabilityTests(unittest.TestCase):
    def test_cannot_enqueue_after_stop_or_completion(self):
        eng=EventEngine(lambda e,x:None);eng.start();eng.stop()
        with self.assertRaises(ValueError):eng.schedule(1,0,'event')
        done=EventEngine(lambda e,x:None);done.start();done.finish(all_terminal=True)
        with self.assertRaises(ValueError):done.schedule(1,0,'event')
