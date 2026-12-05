"""Analytic center-cell dwell time uses real recorded trajectories."""
from collections import Counter
from bisect import bisect_right
from math import floor
from types import SimpleNamespace
import unittest
from gridfleet.heatmap import robot_center_heatmap
from gridfleet.motion import build_trajectory
from gridfleet.journal import open_journal
import test_journal

class HeatmapTests(unittest.TestCase):
    def test_crossings_and_stationary_time_exactly(self):
        trajectory=build_trajectory(((1,1),(1,2),(1,3)),cell_size=1,acceleration=.5,deceleration=.5,max_speed=2,start_time=2)
        segment=trajectory.segments[0];first=2+segment.profile.time_at_distance(.5);second=2+segment.profile.time_at_distance(1.5);end=trajectory.end_time+3
        replay=SimpleNamespace(payload={'map':{'rows':5,'cols':5,'cellSizeMeters':1}},duration=end,
            trajectories={'plan':trajectory},snapshots=[{'time':0,'robots':{'r':{'trajectory':'plan'}}},{'time':end,'robots':{'r':{'trajectory':'plan'}}}])
        result=robot_center_heatmap(replay);cells={tuple(item['cell']):item['seconds'] for item in result['cells']}
        self.assertAlmostEqual(cells[(1,1)],first);self.assertAlmostEqual(cells[(1,2)],second-first)
        self.assertAlmostEqual(cells[(1,3)],end-second);self.assertAlmostEqual(result['robotSeconds'],end)

    def test_real_journal_matches_independent_time_sampling(self):
        envelope,_,_=test_journal.JournalTests().run_recorded(1.0);replay=open_journal(envelope);result=robot_center_heatmap(replay)
        robots=len(replay.snapshots[0]['robots']);self.assertAlmostEqual(result['robotSeconds'],robots*replay.duration,places=8)
        samples=24000;dt=replay.duration/samples;counts=Counter();size=replay.payload['map']['cellSizeMeters']
        for i in range(samples):
            at=(i+.5)*dt;snapshot=replay.snapshots[bisect_right(replay.times,at)-1]
            for record in snapshot['robots'].values():
                position=replay.trajectories[record['trajectory']].position_at(at);counts[(floor(position[0]/size),floor(position[1]/size))]+=1
        actual={tuple(item['cell']):item['seconds'] for item in result['cells']}
        for cell in set(actual)|set(counts):self.assertAlmostEqual(actual.get(cell,0),counts[cell]*dt,delta=.2)
