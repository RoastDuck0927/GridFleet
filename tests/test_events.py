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
        self.assertEqual(eng.step(),4); self.assertEqual(seen,['first','cascade','later'])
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
