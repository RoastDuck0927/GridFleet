"""Real fleet recovery on a larger map; no synthetic motion."""
import unittest
from gridfleet.config import ScenarioConfig
from gridfleet.fleet_mixed_concurrent import FleetMixedConcurrentDispatcher
from gridfleet.initialize import initialize
from gridfleet.map import WarehouseMap
from gridfleet.motion import Trajectory
from gridfleet.scenario import Scenario
from gridfleet.workload import Inbound,Outbound,Workload
from test_continuous_oracle import analytic_collision
from test_fleet_motion import independent_loaded_pallet_collision

class MediumFleetRecoveryTests(unittest.TestCase):
    def test_twelve_car_mixed_run_clears_aged_outbound_exit(self):
        warehouse=WarehouseMap.from_dict({"schemaVersion":1,"rows":8,"cols":12,"cellSizeMeters":1,
            "grid":["IAAAAAAAAAAO","ASSSSSSSSSSA","AAAAAAAAAAAA","ASSSSSSSSSSA","AAAAAAAAAAAA","ASSSSSSSSSSA","AAAAAAAAAAAA","IAAAACAAAAAO"],
            "facilities":[{"id":"in1","row":0,"col":0,"type":"INBOUND"},{"id":"in2","row":7,"col":0,"type":"INBOUND"},
                {"id":"out1","row":0,"col":11,"type":"OUTBOUND"},{"id":"out2","row":7,"col":11,"type":"OUTBOUND"},
                {"id":"ch","row":7,"col":5,"type":"CHARGING"}]})
        incoming=tuple(Inbound(chr(97+i),20*i,"in1" if i%2==0 else "in2") for i in range(4))
        outgoing=tuple(Outbound(chr(105+i),40*i,"out1" if i%2==0 else "out2") for i in range(4))+tuple(
            Outbound(chr(97+i),120+20*i,"out1" if i%2==0 else "out2") for i in range(4))
        initial=initialize(Scenario.create(warehouse,Workload(incoming,outgoing,("i","j","k","l")),ScenarioConfig(robot_count=12,seed=1)))
        fleet=FleetMixedConcurrentDispatcher(initial);self.assertEqual(fleet.run(),"COMPLETED")
        self.assertTrue(any(start==(0,11) for _,_,start,_ in fleet.repositions))
        histories={r:Trajectory(tuple(s for path in fleet.paths[r] for s in path.segments),fleet.initial_positions[r],0) for r in fleet.robots}
        for i,r in enumerate(fleet.robots):
            for other in fleet.robots[i+1:]:self.assertFalse(analytic_collision(histories[r],histories[other],.475,.475))
        loaded=[(cid,r,pickup,end) for cid,r,_,_,pickup,end in fleet.inbound_intervals+fleet.task_intervals]
        loaded.extend((cid,r,at,end) for at,r,cid,end in fleet.crossdock_conversions)
        for cid,r,start,end in loaded:
            for pallet in initial.inventory_timeline.intervals:
                if pallet.cargo_id!=cid:self.assertFalse(independent_loaded_pallet_collision(histories[r],pallet.cell,max(start,pallet.start),min(end,pallet.end)))
        self.assertTrue(all(c.state=="DEPARTED" and c.departed_time>=c.release_time for c in initial.flow.records.values()))
        self.assertTrue(all(m.battery.remaining_wh>=m.config.energy_reserve*m.battery.capacity_wh for m in initial.clock.meters.values()))
        initial.flow.validate()
