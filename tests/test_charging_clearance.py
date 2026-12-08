import unittest
from gridfleet.charging_clearance import verified_granted_approaches
from gridfleet.config import ScenarioConfig
from gridfleet.initialize import initialize
from gridfleet.fleet_mixed_concurrent import FleetMixedConcurrentDispatcher
from gridfleet.scenario import Scenario
from gridfleet.workload import Inbound,Outbound,Workload
from test_fleet_mixed import MAP

class VerifiedGrantedApproachTests(unittest.TestCase):
    def test_requires_live_matching_grant_and_real_future_finish(self):
        work=Workload((Inbound('a',0,'in1'),),(Outbound('i',0,'out1'),Outbound('a',6000,'out2')),('i',))
        world=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=2,seed=1,initial_soc=.19)))
        fleet=FleetMixedConcurrentDispatcher(world);engine=fleet.runner.engine;engine.start();engine.step()
        station,robot=next(iter(world.flow.charging_grants.items()));plan=world.clock.table.get(robot)
        checked=verified_granted_approaches(world.clock,fleet.runner,fleet.charge_runner.coordinator.stations,engine.time)
        self.assertEqual(checked,{robot:(station,plan.trajectory.end_time)})
        finish=next(e for e in engine._queue if e.kind=='FINISH' and e.entity==robot)
        engine._queue.remove(finish)
        self.assertEqual(verified_granted_approaches(world.clock,fleet.runner,fleet.charge_runner.coordinator.stations,engine.time),{})
        engine._queue.append(finish)
        old=world.flow.charging_grant_versions[station];world.flow.charging_grant_versions[station]=old+1
        self.assertEqual(verified_granted_approaches(world.clock,fleet.runner,fleet.charge_runner.coordinator.stations,engine.time),{})
        world.flow.charging_grant_versions[station]=old
        member=fleet.runner.members.pop(robot)
        self.assertEqual(verified_granted_approaches(world.clock,fleet.runner,fleet.charge_runner.coordinator.stations,engine.time),{})
        fleet.runner.members[robot]=member

class TemporaryChargingBlockerTests(unittest.TestCase):
    def test_forecast_requires_live_grant_and_sufficient_waiting_energy(self):
        from unittest.mock import patch
        from gridfleet.energy import Battery
        work=Workload((Inbound('a',0,'in1'),Inbound('b',0,'in2')),
            (Outbound('i',0,'out1'),Outbound('j',0,'out2'),Outbound('k',0,'out1'),
             Outbound('l',0,'out2'),Outbound('a',90,'out1'),Outbound('b',90,'out2')),
            ('i','j','k','l'))
        world=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=6,seed=1,initial_soc=.2)))
        fleet=FleetMixedConcurrentDispatcher(world);engine=fleet.runner.engine;seen=[]
        def inspect(clock,runner,stations,at):
            result=verified_granted_approaches(clock,runner,stations,at)
            if result:seen.append(at)
            return result
        engine.start()
        with patch('gridfleet.charging_clearance.verified_granted_approaches',side_effect=inspect):
            while not seen and engine.status=='RUNNING' and engine.next_time is not None:
                engine.step()
        self.assertTrue(seen,'real scenario must reach a temporarily stopped, granted approach')
        queue=fleet.charge_runner.queue;at=engine.time;base=fleet.charge_runner.floors
        floors=queue.waiting_minimums(at,base)
        waiting=next(r for r in queue.queues['ch'] if floors[r]>base[r])
        with patch('gridfleet.charging_clearance.verified_granted_approaches',return_value={}):
            with self.assertRaisesRegex(ValueError,'waiting robot has no safe path'):
                queue.waiting_minimums(at,base)
        meter=world.clock.meters[waiting];original=meter.battery
        try:
            meter.battery=Battery(original.capacity_wh,floors[waiting]-.01)
            with self.assertRaisesRegex(ValueError,'waiting robot cannot safely reach charger'):
                queue.waiting_minimums(at,base)
        finally:meter.battery=original

class CongestedChargingExitTests(unittest.TestCase):
    def test_six_low_battery_vehicles_clear_queued_station(self):
        from test_continuous_oracle import analytic_collision
        from scripts.safety_oracle import executed_fleet_histories
        work=Workload((Inbound('a',0,'in1'),Inbound('b',0,'in2')),
            (Outbound('i',0,'out1'),Outbound('j',0,'out2'),Outbound('k',0,'out1'),
             Outbound('l',0,'out2'),Outbound('a',90,'out1'),Outbound('b',90,'out2')),
            ('i','j','k','l'))
        world=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=6,seed=1,initial_soc=.2)))
        fleet=FleetMixedConcurrentDispatcher(world);minimum={r:m.battery.remaining_wh for r,m in world.clock.meters.items()}
        def observe(clock,at,runner):
            for r,meter in clock.meters.items():minimum[r]=min(minimum[r],meter.battery.remaining_wh)
        fleet.runner.add_after_batch(observe)
        self.assertEqual(fleet.run(),'COMPLETED')
        self.assertEqual(len(fleet.charge_runner.sessions),6)
        self.assertTrue(all(minimum[r]>=m.config.energy_reserve*m.battery.capacity_wh for r,m in world.clock.meters.items()))
        paths=executed_fleet_histories(fleet)
        for i,robot in enumerate(fleet.robots):
            for other in fleet.robots[i+1:]:
                self.assertFalse(analytic_collision(paths[robot],paths[other],.475,.475),(robot,other))
        self.assertTrue(all(item.state=='DEPARTED' and item.departed_time>=item.release_time for item in world.flow.records.values()))
        world.flow.validate()
