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
