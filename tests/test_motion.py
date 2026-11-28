import unittest
from gridfleet.motion import MotionProfile, braking_distance

class MotionTests(unittest.TestCase):
    def test_symmetric_reference_durations(self):
        for d,expected in [(1,2.8284271247461903),(8,8),(12,10)]:
            p=MotionProfile.build(d,.5,.5,2)
            self.assertAlmostEqual(p.duration,expected)
            self.assertAlmostEqual(p.position_at(p.duration),d)
            self.assertEqual(p.velocity_at(p.duration),0)
            for i in range(101):
                x=d*i/100
                self.assertAlmostEqual(p.position_at(p.time_at_distance(x)),x,places=10)
    def test_asymmetric_continuity(self):
        p=MotionProfile.build(14,.5,1,2)
        for t in (p.acceleration_time,p.acceleration_time+p.cruise_time):
            self.assertAlmostEqual(p.position_at(t-1e-7),p.position_at(t+1e-7),places=5)
            self.assertAlmostEqual(p.velocity_at(t-1e-7),p.velocity_at(t+1e-7),places=5)
        self.assertAlmostEqual(p.position_at(p.duration),14)
        for i in range(101):
            x=14*i/100
            self.assertAlmostEqual(p.position_at(p.time_at_distance(x)),x,places=10)
    def test_zero_and_braking(self):
        p=MotionProfile.build(0,.5,1,2);self.assertEqual(p.duration,0);self.assertEqual(p.time_at_distance(0),0)
        self.assertEqual(braking_distance(2,.5),4)
        with self.assertRaises(ValueError): MotionProfile.build(1,0,1,2)
        with self.assertRaises(ValueError): p.time_at_distance(1)

class TrajectoryTests(unittest.TestCase):
    def test_merge_straights_and_stop_at_turn(self):
        from gridfleet.motion import build_trajectory
        t=build_trajectory([(0,0),(0,1),(0,2),(1,2)],cell_size=1,acceleration=.5,
                           deceleration=.5,max_speed=2,direction_change_time=1,start_time=5)
        self.assertEqual(len(t.segments),2)
        first,second=t.segments
        self.assertEqual(first.end,second.start)
        self.assertAlmostEqual(second.start_time-first.end_time,1)
        self.assertEqual(t.position_at((first.end_time+second.start_time)/2),first.end)
        self.assertEqual(t.velocity_at((first.end_time+second.start_time)/2),0)
        self.assertEqual(t.position_at(t.end_time),(1.5,2.5))
    def test_reject_diagonal_and_invalid_kinematics(self):
        from gridfleet.motion import build_trajectory
        with self.assertRaises(ValueError):
            build_trajectory([(0,0),(1,1)],cell_size=1,acceleration=1,deceleration=1,max_speed=1)
        with self.assertRaises(ValueError):
            build_trajectory([(0,0)],cell_size=1,acceleration=0,deceleration=1,max_speed=1)

class KinematicsValidationTests(unittest.TestCase):
    def test_missing_turn_delay_is_rejected(self):
        from dataclasses import replace
        from gridfleet.config import ScenarioConfig
        from gridfleet.motion import Trajectory,build_trajectory,validate_kinematics
        valid=build_trajectory([(1,1),(1,2),(2,2)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2,direction_change_time=1)
        first,second=valid.segments
        invalid=Trajectory((first,replace(second,start_time=first.end_time)),valid.initial,0)
        with self.assertRaisesRegex(ValueError,'direction change'):validate_kinematics(invalid,ScenarioConfig())
        validate_kinematics(valid,ScenarioConfig())
