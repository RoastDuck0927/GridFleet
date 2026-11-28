"""Small real cross-dock core integration, not a complete simulation runner."""
import unittest
from gridfleet.config import ScenarioConfig
from gridfleet.dstar import for_task
from gridfleet.energy import Battery, energy_for, trajectory_energy
from gridfleet.events import EventEngine
from gridfleet.flow import CargoFlow
from gridfleet.motion import build_trajectory
from gridfleet.reservations import ReservationTable
from gridfleet.storage import validate_temporal
from gridfleet.workload import Inbound,Outbound,Workload
from test_storage import MAP

class CoreIntegrationTests(unittest.TestCase):
    def test_released_crossdock_with_real_paths_reservations_and_energy(self):
        config=ScenarioConfig();workload=Workload((Inbound('cargo',0,'in'),),(Outbound('cargo',0,'out'),),())
        flow=CargoFlow(MAP,workload,(),validate_temporal(MAP,()))
        table=ReservationTable(3,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        robot='r'; battery=Battery(500,500)
        def build(path,at):
            return build_trajectory(path,cell_size=1,acceleration=config.acceleration,deceleration=config.deceleration,
                                    max_speed=config.max_speed,direction_change_time=config.direction_change_time,start_time=at)
        old=build([(1,1)],0); table.commit(robot,old)
        empty_path=for_task(MAP,(1,1),(0,0),loaded=False,inventory=set(),allowed_facilities=frozenset({'in'})).path()
        loaded_path=for_task(MAP,(0,0),(1,5),loaded=True,inventory=set(),allowed_facilities=frozenset({'in','out'})).path()
        charger_path=for_task(MAP,(1,5),(1,0),loaded=False,inventory=set(),allowed_facilities=frozenset({'out','charge'})).path()
        self.assertIsNotNone(empty_path);self.assertIsNotNone(loaded_path);self.assertIsNotNone(charger_path)
        empty=build(empty_path,0);loaded=build(loaded_path,empty.end_time+config.lift_time);charger=build(charger_path,0)
        empty_wh=trajectory_energy(empty,move_power_w=config.empty_power,idle_power_w=config.idle_power)
        loaded_wh=trajectory_energy(loaded,move_power_w=config.loaded_power,idle_power_w=config.idle_power)
        charge_route_wh=trajectory_energy(charger,move_power_w=config.empty_power,idle_power_w=config.idle_power)
        operations_wh=energy_for(config.lift_drop_power,config.lift_time+config.drop_time)
        self.assertTrue(battery.can_accept(empty_wh+loaded_wh+operations_wh,charge_route_wh,0,config.energy_reserve,charger_reachable=True))
        table.replace_at_stop(robot,empty,0)
        flow.arrive('cargo',0);flow.admit('in',0)
        outcomes=[]
        def handler(event,engine):
            nonlocal battery
            if event.kind=='empty_arrived':
                battery=battery.consume(empty_wh)
                engine.schedule(event.time+config.lift_time,0,'lift_complete')
            elif event.kind=='lift_complete':
                battery=battery.consume(energy_for(config.lift_drop_power,config.lift_time))
                table.replace_at_stop(robot,loaded,event.time,half_row=.475,half_col=.475)
                flow.lift_inbound('cargo',robot,event.time,cross_dock=True)
                engine.schedule(loaded.end_time,0,'loaded_arrived')
            elif event.kind=='loaded_arrived':
                battery=battery.consume(loaded_wh)
                engine.schedule(event.time+config.drop_time,0,'drop_complete')
            elif event.kind=='drop_complete':
                battery=battery.consume(energy_for(config.lift_drop_power,config.drop_time))
                flow.deliver('cargo',event.time)
                engine.schedule(event.time+flow.processing_time,0,'depart')
            elif event.kind=='depart':flow.depart('cargo',event.time)
            flow.validate();outcomes.append(event.kind)
        engine=EventEngine(handler,advance=lambda before,after:table.advance_to(after));engine.schedule(empty.end_time,0,'empty_arrived');engine.start()
        while engine.next_time is not None:engine.step()
        self.assertEqual(outcomes,['empty_arrived','lift_complete','loaded_arrived','drop_complete','depart'])
        self.assertEqual(flow.records['cargo'].state,'DEPARTED')
        engine.finish(all_terminal=all(item.state in ('DEPARTED','REJECTED') for item in flow.records.values()))
        self.assertEqual(engine.status,'COMPLETED')
        self.assertGreaterEqual(flow.records['cargo'].departed_time,flow.records['cargo'].release_time)
        self.assertGreaterEqual(battery.remaining_wh,charge_route_wh+config.energy_reserve*battery.capacity_wh)
        self.assertEqual(table.get(robot).version,3)
