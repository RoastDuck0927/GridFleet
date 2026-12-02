import math
import unittest
from gridfleet.motion import build_trajectory
from gridfleet.occupancy import coverage

class CoverageTests(unittest.TestCase):
    def test_covers_independent_dense_geometry_and_persistent_stop(self):
        trajectory=build_trajectory([(1,1),(1,2),(1,3),(2,3)],cell_size=1,
                   acceleration=.5,deceleration=.5,max_speed=2,start_time=2,direction_change_time=1)
        reservations=coverage(trajectory,4,5,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01)
        by_cell={}
        for item in reservations:by_cell.setdefault(item.cell,[]).append((item.start,item.end))
        for i in range(int((trajectory.end_time+2)*100)+1):
            t=i/100; r,c=trajectory.position_at(t)
            for row in range(4):
                for col in range(5):
                    overlaps=(r+.4>=row and r-.4<=row+1 and c+.4>=col and c-.4<=col+1)
                    if overlaps:
                        self.assertTrue(any(a<=t<b for a,b in by_cell.get((row,col),[])),(t,row,col))
        self.assertTrue(any(math.isinf(b) for a,b in by_cell[(2,3)]))
    def test_boundary_and_stationary(self):
        t=build_trajectory([(0,0)],cell_size=1,acceleration=1,deceleration=1,max_speed=1)
        intervals=coverage(t,2,2,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01)
        self.assertEqual(len(intervals),1); self.assertTrue(math.isinf(intervals[0].end))
        with self.assertRaises(ValueError): coverage(t,2,2,cell_size=1,half_row=.6,half_col=.4,time_buffer=.01)

class MalformedTrajectoryTests(unittest.TestCase):
    def test_rejects_forged_motion_profile_and_early_segment(self):
        from dataclasses import replace
        from gridfleet.motion import Trajectory
        valid=build_trajectory([(1,1),(1,2)],cell_size=1,acceleration=1,deceleration=1,max_speed=1)
        segment=valid.segments[0]
        forged=replace(segment.profile,peak_speed=100)
        invalid=Trajectory((replace(segment,profile=forged),),valid.initial,0)
        with self.assertRaises(ValueError):coverage(invalid,3,4,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01)
        early=Trajectory(valid.segments,valid.initial,10)
        with self.assertRaises(ValueError):coverage(early,3,4,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01)

class SpatialToleranceTests(unittest.TestCase):
    def test_near_tangent_is_covered_conservatively(self):
        t=build_trajectory([(1,1)],cell_size=1,acceleration=1,deceleration=1,max_speed=1)
        intervals=coverage(t,3,4,cell_size=1,half_row=.4,half_col=.5-5e-13,time_buffer=.01)
        cells={item.cell for item in intervals}
        self.assertIn((1,0),cells);self.assertIn((1,2),cells)

class BoundedScanBoundaryTests(unittest.TestCase):
    def test_stationary_corner_tangency_includes_all_adjacent_cells(self):
        trajectory=build_trajectory([(2,2)],cell_size=1,acceleration=1,deceleration=1,max_speed=1)
        intervals=coverage(trajectory,6,6,cell_size=1,half_row=.5-1e-12,half_col=.5-1e-12,time_buffer=.01)
        self.assertEqual({item.cell for item in intervals},{(r,c) for r in (1,2,3) for c in (1,2,3)})
        self.assertTrue(all(math.isinf(item.end) for item in intervals))

    def test_long_move_covers_tangent_rows_and_both_ends(self):
        trajectory=build_trajectory([(2,c) for c in range(2,9)],cell_size=1,acceleration=.5,deceleration=.5,max_speed=2)
        intervals=coverage(trajectory,6,12,cell_size=1,half_row=.5-1e-12,half_col=.4,time_buffer=.01)
        cells={item.cell for item in intervals}
        self.assertTrue({(r,c) for r in (1,2,3) for c in range(2,9)} <= cells)
        self.assertTrue(any(item.cell==(2,8) and math.isinf(item.end) for item in intervals))
