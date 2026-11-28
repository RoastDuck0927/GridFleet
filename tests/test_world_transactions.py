import unittest
from gridfleet.config import ScenarioConfig
from gridfleet.dstar import for_task
from gridfleet.energy import Battery,EnergyMeter,trajectory_energy
from gridfleet.flow import CargoFlow
from gridfleet.inventory_time import InventoryTimeline,PalletInterval
from gridfleet.motion import Trajectory,build_trajectory
from gridfleet.reservations import ReservationTable
from gridfleet.storage import Stock,validate_temporal
from gridfleet.workload import Outbound,Workload
from gridfleet.world_clock import WorldClock
from gridfleet.world_transactions import WorldTransactions
from test_storage import MAP

class OutboundLiftTransactionTests(unittest.TestCase):
    def prepare(self,energy=500):
        conf=ScenarioConfig();stock=(Stock('a',(1,4),0,'out'),)
        flow=CargoFlow(MAP,Workload((),(Outbound('a',0,'out'),),('a',)),stock,validate_temporal(MAP,stock))
        timeline=InventoryTimeline(MAP);timeline.add(PalletInterval('a',(1,4),0))
        table=ReservationTable(3,6,cell_size=1,half_row=.4,half_col=.4,time_buffer=.01,warehouse_map=MAP)
        def build(path,start):return build_trajectory(path,cell_size=1,acceleration=.5,deceleration=.5,max_speed=2,start_time=start)
        table.commit('r',build([(1,4)],0))
        move=build([(1,4),(1,5)],2);future=Trajectory(move.segments,move.initial,0)
        plan=table.replace_at_stop('r',future,0,half_row=.475,half_col=.475,locked_until=2)
        meter=EnergyMeter(Battery(500,energy),conf,robot_id='r');meter.transition('LIFT',0)
        clock=WorldClock(flow,table,{'r':meter},timeline);clock.advance(0,2,minimums={'r':0})
        route=for_task(MAP,(1,5),(1,0),loaded=False,inventory=set(),allowed_facilities=frozenset({'out','charge'})).path()
        charge=build(route,0);charge_wh=trajectory_energy(charge,move_power_w=conf.empty_power,idle_power_w=conf.idle_power)
        return clock,plan,move,charge_wh
    def test_pickup_atomically_closes_stationary_stock_and_preserves_carrier(self):
        clock,plan,move,charge=self.prepare();tx=WorldTransactions(clock)
        tx.complete_outbound_lift('a','r',2,expected_version=plan.version,to_charger_wh=charge,waiting_wh=0,charger_reachable=True)
        self.assertEqual(clock.flow.inventory,{})
        self.assertEqual(clock.flow.carriers['r'],'a')
        self.assertEqual(clock.inventory.intervals[0].end,2)
        clock.meters['r'].transition('LOADED_MOVE',2)
        clock.advance(2,move.end_time,minimums={'r':25+charge})
        self.assertEqual(clock.flow.records['a'].state,'CARRIED_OUTBOUND')
    def test_unsafe_budget_or_stale_version_keeps_stock(self):
        clock,plan,move,charge=self.prepare(energy=25.05);tx=WorldTransactions(clock)
        with self.assertRaises(ValueError):
            tx.complete_outbound_lift('a','r',2,expected_version=plan.version,to_charger_wh=charge,waiting_wh=0,charger_reachable=True)
        self.assertEqual(clock.flow.inventory,{(1,4):'a'});self.assertEqual(clock.inventory.intervals[0].end,float('inf'))
        with self.assertRaises(ValueError):
            tx.complete_outbound_lift('a','r',2,expected_version=plan.version+1,to_charger_wh=charge,waiting_wh=0,charger_reachable=True)
        self.assertEqual(clock.flow.inventory,{(1,4):'a'})

class OutboundTransactionRollbackTests(unittest.TestCase):
    def test_unexpected_commit_error_restores_cargo_and_inventory(self):
        from unittest.mock import patch
        from gridfleet.inventory_time import InventoryTimeline
        clock,plan,move,charge=OutboundLiftTransactionTests().prepare();tx=WorldTransactions(clock)
        original=InventoryTimeline.close_on_pickup;calls=[]
        def fail_second(instance,cargo,at):
            calls.append(1)
            if len(calls)==2:raise RuntimeError('injected failure')
            return original(instance,cargo,at)
        with patch.object(InventoryTimeline,'close_on_pickup',new=fail_second):
            with self.assertRaises(RuntimeError):
                tx.complete_outbound_lift('a','r',2,expected_version=plan.version,to_charger_wh=charge,waiting_wh=0,charger_reachable=True)
        self.assertEqual(clock.flow.inventory,{(1,4):'a'})
        self.assertEqual(clock.flow.carriers,{})
        self.assertEqual(clock.inventory.intervals[0].end,float('inf'))
        clock.flow.validate();clock._check_inventory(2)
