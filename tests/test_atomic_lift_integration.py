import unittest
from gridfleet.config import ScenarioConfig
from gridfleet.dstar import for_task
from gridfleet.energy import Battery,energy_for,trajectory_energy
from gridfleet.events import EventEngine
from gridfleet.flow import CargoFlow
from gridfleet.metrics import cargo_report
from gridfleet.motion import Trajectory,build_trajectory
from gridfleet.reservations import ReservationTable
from gridfleet.storage import validate_temporal
from gridfleet.workload import Inbound,Outbound,Workload
from test_storage import MAP

class AtomicLiftIntegrationTests(unittest.TestCase):
    def test_released_reserved_cargo_is_converted_without_early_lift(self):
        w=Workload((Inbound('a',0,'in'),),(Outbound('a',10,'out'),),())
        flow=CargoFlow(MAP,w,(),validate_temporal(MAP,()));conf=ScenarioConfig();battery=Battery(500,500)
        flow.arrive('a',0);flow.admit('in',0);storage=flow.reserve('a',0)
        table=ReservationTable(3,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        def build(path,start):
            return build_trajectory(path,cell_size=1,acceleration=conf.acceleration,deceleration=conf.deceleration,
                  max_speed=conf.max_speed,direction_change_time=conf.direction_change_time,start_time=start)
        table.commit('r',build([(0,0)],0))
        loaded_path=for_task(MAP,(0,0),(1,5),loaded=True,inventory=set(),allowed_facilities=frozenset({'in','out'})).path()
        charging_path=for_task(MAP,(1,5),(1,0),loaded=False,inventory=set(),allowed_facilities=frozenset({'out','charge'})).path()
        self.assertIsNotNone(loaded_path);self.assertIsNotNone(charging_path)
        move=build(loaded_path,12);trajectory=Trajectory(move.segments,move.initial,10)
        charge_move=build(charging_path,0)
        charge_wh=trajectory_energy(charge_move,move_power_w=conf.empty_power,idle_power_w=conf.idle_power)
        loaded_wh=trajectory_energy(move,move_power_w=conf.loaded_power,idle_power_w=conf.idle_power)
        seen=[]
        def handle(e,eng):
            nonlocal battery
            if e.kind=='release':
                battery=battery.consume(energy_for(conf.idle_power,eng.time))
                plan=flow.begin_reserved_crossdock_lift('a','r',eng.time,trajectory=trajectory,table=table,battery=battery,
                    config=conf,to_charger_wh=charge_wh,waiting_wh=0,charger_reachable=True)
                self.assertEqual(plan.locked_until,12);self.assertNotIn(storage.cell,flow.reservations)
                self.assertEqual(flow.records['a'].state,'AT_INBOUND')
                eng.schedule(12,0,'lift_done')
            elif e.kind=='lift_done':
                battery=battery.consume(energy_for(conf.lift_drop_power,conf.lift_time))
                flow.complete_reserved_crossdock_lift('a',eng.time,table=table)
                eng.schedule(move.end_time,0,'move_done')
            elif e.kind=='move_done':
                battery=battery.consume(loaded_wh);eng.schedule(eng.time+conf.drop_time,0,'drop_done')
            elif e.kind=='drop_done':
                battery=battery.consume(energy_for(conf.lift_drop_power,conf.drop_time));flow.deliver('a',eng.time)
                eng.schedule(eng.time+flow.processing_time,0,'depart')
            elif e.kind=='depart':flow.depart('a',eng.time)
            seen.append(e.kind)
        engine=EventEngine(handle,advance=lambda before,after:table.advance_to(after))
        engine.schedule(10,0,'release');engine.start()
        while engine.next_time is not None:engine.step()
        self.assertEqual(seen,['release','lift_done','move_done','drop_done','depart'])
        self.assertEqual(flow.records['a'].state,'DEPARTED')
        self.assertEqual(cargo_report(flow).completed_crossdock,1)
        self.assertTrue(battery.can_accept(0,charge_wh,0,conf.energy_reserve,charger_reachable=True))
