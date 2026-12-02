"""Preview frames must be sampled from the real simulation and inventory."""
from contextlib import redirect_stdout
from io import StringIO
import json
from pathlib import Path
import runpy
import sys
import tempfile
import unittest
from unittest.mock import patch
from gridfleet.motion import Trajectory
from test_continuous_oracle import analytic_collision
from test_fleet_motion import independent_loaded_pallet_collision

class PreviewTraceTests(unittest.TestCase):
    def test_real_frames_match_engine_and_independent_safety_checks(self):
        script=Path(__file__).resolve().parents[1]/"scripts"/"build_preview.py"
        with tempfile.TemporaryDirectory() as directory:
            output=Path(directory)/"trace.json"
            with patch.object(sys,"argv",[str(script),"--output",str(output)]),redirect_stdout(StringIO()):
                run=runpy.run_path(str(script))
            data=json.loads(output.read_text());fleet=run["fleet"];world=run["world"]
            self.assertEqual((data["status"],data["planned"],data["completed"],data["failed"],data["unfinished"]),("COMPLETED",8,8,0,0))
            self.assertEqual(data["duration"],world.flow.time)
            self.assertTrue(any(item["cargo"] for frame in data["frames"] for item in frame["robots"]))
            owner_index=0;owners={};port_index=0;ports={}
            for frame in data["frames"]:
                while owner_index<len(run["ownership"]) and run["ownership"][owner_index][0]<=frame["time"]:
                    owners=dict(run["ownership"][owner_index][1]);owner_index+=1
                while port_index<len(run["port_events"]) and run["port_events"][port_index][0]<=frame["time"]:
                    ports=dict(run["port_events"][port_index][1]);port_index+=1
                self.assertEqual({p["port"]:p["id"] for p in frame["ports"]},ports)
                held=[item["cargo"] for item in frame["robots"] if item["cargo"] is not None]
                self.assertEqual(len(held),len(set(held)))
                self.assertFalse(set(held)&{p["id"] for p in frame["pallets"]})
                locations=held+[p["id"] for p in frame["pallets"]]+[p["id"] for p in frame["ports"]]
                self.assertEqual(len(locations),len(set(locations)))
                for item in frame["robots"]:self.assertEqual(item["cargo"],owners.get(item["id"]))
            for index in (0,1,101,301,len(data["frames"])-1):
                frame=data["frames"][index];at=frame["time"]
                for item in frame["robots"]:
                    robot=item["id"];point=fleet.initial_positions[robot]
                    for path in fleet.paths[robot]:
                        if path.start_time<=at:point=path.position_at(at)
                    self.assertEqual((item["row"],item["col"]),point)
                    owners={}
                    for event_time,snapshot in run["ownership"]:
                        if event_time<=at:owners=dict(snapshot)
                    self.assertEqual(item["cargo"],owners.get(robot))
                expected={(p.cargo_id,*p.cell) for p in world.inventory_timeline.intervals if p.start<=at<p.end}
                self.assertEqual({(p["id"],p["row"],p["col"]) for p in frame["pallets"]},expected)
                held=[item["cargo"] for item in frame["robots"] if item["cargo"] is not None]
                self.assertEqual(len(held),len(set(held)))
                self.assertFalse(set(held)&{p["id"] for p in frame["pallets"]})
            histories={r:Trajectory(tuple(s for p in fleet.paths[r] for s in p.segments),fleet.initial_positions[r],0) for r in fleet.robots}
            for i,r in enumerate(fleet.robots):
                for other in fleet.robots[i+1:]:self.assertFalse(analytic_collision(histories[r],histories[other],.475,.475))
            loaded=[(cid,r,pickup,end) for cid,r,_,_,pickup,end in fleet.inbound_intervals+fleet.task_intervals]
            loaded.extend((cid,r,at,end) for at,r,cid,end in fleet.crossdock_conversions)
            for cid,r,start,end in loaded:
                for pallet in world.inventory_timeline.intervals:
                    if pallet.cargo_id!=cid:
                        self.assertFalse(independent_loaded_pallet_collision(histories[r],pallet.cell,max(start,pallet.start),min(end,pallet.end)))
            self.assertTrue(all(c.departed_time>=c.release_time for c in world.flow.records.values()))
            self.assertTrue(all(m.battery.remaining_wh>=m.config.energy_reserve*m.battery.capacity_wh for m in world.clock.meters.values()))
