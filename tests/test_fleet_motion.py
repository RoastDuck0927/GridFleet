import unittest
from gridfleet.config import ScenarioConfig
from gridfleet.energy import Battery,EnergyMeter
from gridfleet.flow import CargoFlow
from gridfleet.inventory_time import InventoryTimeline
from gridfleet.map import WarehouseMap
from gridfleet.motion import build_trajectory
from gridfleet.motion_execution import FleetMotionExecution
from gridfleet.reservations import ReservationTable
from gridfleet.storage import validate_temporal
from gridfleet.workload import Workload
from gridfleet.world_clock import WorldClock

MAP=WarehouseMap.from_dict({'schemaVersion':1,'rows':4,'cols':6,'cellSizeMeters':1,
    'grid':['IAAAAA','AASAAO','CAAAAA','XXXXXX'],
    'facilities':[{'id':'in','row':0,'col':0,'type':'INBOUND'},
                  {'id':'out','row':1,'col':5,'type':'OUTBOUND'},
                  {'id':'charge','row':2,'col':0,'type':'CHARGING'}]})

class FleetMotionTests(unittest.TestCase):
    def prepare(self,short_second=False):
        flow=CargoFlow(MAP,Workload((),(),()),(),validate_temporal(MAP,()))
        table=ReservationTable(4,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        def build(path):return build_trajectory(path,cell_size=1,acceleration=.5,deceleration=.5,max_speed=2)
        table.commit('r1',build([(0,1)]));table.commit('r2',build([(2,1)]))
        p1=table.replace_at_stop('r1',build([(0,1),(0,2),(0,3),(0,4)]),0)
        p2=table.replace_at_stop('r2',build([(2,1),(2,2)] if short_second else [(2,1),(2,2),(2,3),(2,4)]),0)
        meters={r:EnergyMeter(Battery(500,500),ScenarioConfig(),robot_id=r) for r in ('r1','r2')}
        return WorldClock(flow,table,meters,InventoryTimeline(MAP)),p1,p2
    def test_two_robots_execute_at_same_logical_time(self):
        clock,p1,p2=self.prepare();execution=FleetMotionExecution(clock,['r1','r2'],minimums={'r1':25,'r2':25})
        end=execution.run()
        self.assertEqual(end,p1.trajectory.end_time);self.assertEqual(end,p2.trajectory.end_time)
        self.assertEqual(p1.trajectory.position_at(end),(0.5,4.5));self.assertEqual(p2.trajectory.position_at(end),(2.5,4.5))
        self.assertTrue(all(m.battery.remaining_wh<500 for m in clock.meters.values()))
        self.assertEqual(execution.engine.status,'COMPLETED')
    def test_shorter_route_finishes_while_other_robot_continues(self):
        clock,p1,p2=self.prepare(short_second=True)
        end=FleetMotionExecution(clock,['r1','r2'],minimums={'r1':25,'r2':25}).run()
        self.assertGreater(p1.trajectory.end_time,p2.trajectory.end_time)
        self.assertEqual(end,p1.trajectory.end_time);self.assertEqual(clock.meters['r2'].state,'IDLE')
    def test_one_unsafe_energy_floor_blocks_both(self):
        clock,p1,p2=self.prepare();execution=FleetMotionExecution(clock,['r1','r2'],minimums={'r1':25,'r2':500})
        with self.assertRaises(ValueError):execution.run()
        self.assertEqual(clock.flow.time,0);self.assertEqual(clock.meters['r1'].battery.remaining_wh,500)
        self.assertEqual(clock.meters['r2'].battery.remaining_wh,500)
