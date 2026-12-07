"""Partial ownership and operation records must always be rejected."""
import unittest
from gridfleet.config import ScenarioConfig
from gridfleet.initialize import initialize
from gridfleet.scenario import Scenario
from gridfleet.workload import Inbound,Outbound,Workload
from test_fleet_mixed import MAP

class FlowValidationFastpathTests(unittest.TestCase):
    def test_each_partial_operation_field_is_rejected(self):
        groups=(
            ("pending_robot","pending_until","pending_plan_version"),
            ("pending_inbound_robot","pending_inbound_until","pending_inbound_version"),
            ("claimed_inbound_robot","claimed_inbound_version"),
            ("claimed_outbound_robot","claimed_outbound_version"),
            ("pending_outbound_robot","pending_outbound_until","pending_outbound_version"),
            ("pending_delivery_until","pending_delivery_version"),
            ("pending_drop_until","pending_drop_version"),
        )
        for fields in groups:
            for field in fields:
                with self.subTest(field=field):
                    work=Workload((Inbound("a",10,"in1"),),(Outbound("a",20,"out1"),),())
                    world=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=1,seed=1)))
                    record=world.flow.records["a"]
                    setattr(record,field,"R-0001" if field.endswith("robot") else 1)
                    with self.assertRaises(ValueError):world.flow.validate()

    def test_partially_populated_operations_on_valid_cargo_states_are_rejected(self):
        work=Workload((Inbound("a",0,"in1"),),(Outbound("a",20,"out1"),),())
        world=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=1,seed=1)))
        flow=world.flow;flow.arrive("a",0);flow.admit("in1",0);record=flow.records["a"]
        record.pending_robot="R-0001";record.pending_until=1
        with self.assertRaisesRegex(ValueError,"invalid pending cross-dock lift"):flow.validate()
        record.pending_robot=None;record.pending_until=None;flow.reserve("a",0)
        record.pending_inbound_robot="R-0001";record.pending_inbound_until=1
        with self.assertRaisesRegex(ValueError,"invalid pending inbound lift"):flow.validate()
        record.pending_inbound_robot=None;record.pending_inbound_until=None;flow.validate()
        work=Workload((),(Outbound("i",0,"out1"),),("i",))
        stored=initialize(Scenario.create(MAP,work,ScenarioConfig(robot_count=1,seed=1))).flow
        stored.records["i"].claimed_outbound_robot="R-0001"
        with self.assertRaisesRegex(ValueError,"invalid outbound cargo claim"):stored.validate()
