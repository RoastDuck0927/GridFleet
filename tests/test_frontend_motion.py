"""Browser interpolation must match actual Python trajectory positions."""
from dataclasses import asdict
import json
from pathlib import Path
import random
import shutil
import subprocess
import unittest
from gridfleet.motion import build_trajectory

@unittest.skipUnless(shutil.which('node'),'Node.js required for frontend interpolation test')
class FrontendMotionTests(unittest.TestCase):
    def test_browser_positions_match_real_engine_at_many_times(self):
        trajectory=build_trajectory(((0,0),(0,1),(0,2),(1,2),(2,2)),cell_size=1,
            acceleration=.5,deceleration=.5,max_speed=2,direction_change_time=1,start_time=3)
        rng=random.Random(801)
        times=[0,3,trajectory.end_time,trajectory.end_time+1]+[rng.uniform(0,trajectory.end_time+1) for _ in range(100)]
        script=Path(__file__).resolve().parents[1]/'frontend/tests/motion_oracle.mjs'
        result=subprocess.run(['node',str(script)],input=json.dumps({'trajectory':asdict(trajectory),'times':times}),
                              capture_output=True,text=True,timeout=15,check=True)
        for at,actual in zip(times,json.loads(result.stdout)):
            expected=trajectory.position_at(at)
            for x,y in zip(actual,expected):self.assertAlmostEqual(x,y,places=10)
