import unittest
from gridfleet.energy import Battery, energy_for

class EnergyTests(unittest.TestCase):
    def test_power_and_charge_time(self):
        b=Battery(500,100)
        self.assertAlmostEqual(b.charge_time_to(.9,500),2520)
        self.assertEqual(b.charge(500,2520).remaining_wh,450)
        self.assertEqual(energy_for(150,3600),150)
    def test_budget_and_bounds(self):
        b=Battery(500,100)
        self.assertTrue(b.can_accept(40,20,15,.05,charger_reachable=True))
        self.assertFalse(b.can_accept(40,20,15.01,.05,charger_reachable=True))
        self.assertFalse(b.can_accept(0,0,0,.05,charger_reachable=False))
        with self.assertRaises(ValueError): b.consume(101)
        with self.assertRaises(ValueError): b.charge(500,3000)
        with self.assertRaises(ValueError): Battery(500,-.001)
        with self.assertRaises(ValueError): energy_for(-1,1)

class EnergyOverflowTests(unittest.TestCase):
    def test_overflow_is_not_reported_as_valid_energy(self):
        with self.assertRaises(ValueError): energy_for(1e308,1e308)

class ChargingStationTests(unittest.TestCase):
    def test_exclusive_empty_and_safe_early_exit(self):
        from gridfleet.energy import ChargingStation
        s=ChargingStation('C',500)
        with self.assertRaises(ValueError): s.enter('r',loaded=True)
        s.enter('r',loaded=False)
        with self.assertRaises(ValueError): s.enter('other',loaded=False)
        b=Battery(500,50)
        with self.assertRaises(ValueError):
            s.leave('r',b,task_wh=20,to_charger_wh=10,waiting_wh=1,reserve_fraction=.05,charger_reachable=True)
        b=s.charge('r',b,360)
        self.assertAlmostEqual(b.remaining_wh,100)
        s.leave('r',b,task_wh=20,to_charger_wh=10,waiting_wh=1,reserve_fraction=.05,charger_reachable=True)
        s.enter('other',loaded=False)
        with self.assertRaises(ValueError): s.charge('r',b,1)
