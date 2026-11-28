import unittest
from gridfleet.locations import CargoLocation, LocationKind as K, validate_ledger
from gridfleet.world import WorldState
from gridfleet.map import WarehouseMap
from test_m1 import MAP

class LedgerTests(unittest.TestCase):
    def setUp(self): self.map = WarehouseMap.from_dict(MAP)

    def test_complete_ledger_and_reservation(self):
        world = WorldState(self.map, {'a','b','c'}, inventory={(1,1):'a'},
                           carriers={'R1':'b'}, reservations={(1,2):'b'})
        locations = {'a':CargoLocation(K.STORED, (1,1)), 'b':CargoLocation(K.CARRIED,'R1'),
                     'c':CargoLocation(K.EXTERNAL_QUEUE,'IN-01')}
        validate_ledger(world, locations)
        del locations['a']
        with self.assertRaises(ValueError): validate_ledger(world, locations)

    def test_conflicts_and_port_exclusivity(self):
        world = WorldState(self.map, {'a','b'}, inventory={(1,1):'a'})
        with self.assertRaises(ValueError):
            validate_ledger(world, {'a':CargoLocation(K.DEPARTED), 'b':CargoLocation(K.REJECTED)})
        world.inventory.clear()
        with self.assertRaises(ValueError):
            validate_ledger(world, {'a':CargoLocation(K.OUTBOUND,'OUT-01'), 'b':CargoLocation(K.OUTBOUND,'OUT-01')})
        with self.assertRaises(ValueError):
            validate_ledger(world, {'a':CargoLocation(K.INBOUND,'OUT-01'), 'b':CargoLocation(K.REJECTED)})

if __name__ == '__main__': unittest.main()
