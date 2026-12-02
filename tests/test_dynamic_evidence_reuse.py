"""Verify dynamic allocation proof by independent replay of all pallet paths."""
import unittest
from unittest.mock import patch
from gridfleet import storage
from gridfleet.storage import InitialCargo,Stock,allocate_storage,validate_temporal
from test_fleet_mixed import MAP

class DynamicEvidenceReuseTests(unittest.TestCase):
    def test_real_evidence_for_early_equal_and_late_new_release(self):
        projected=(Stock("a",(1,1),10,"out1"),Stock("b",(3,5),20,"out2"))
        self.assertTrue(validate_temporal(MAP,projected).valid)
        for release in (0,10,15,20,30):
            with self.subTest(release=release):
                cargo=InitialCargo("new",release,"out1")
                result=allocate_storage(MAP,cargo,"in1",projected)
                self.assertIsNotNone(result.cell)
                stocks=projected+(Stock("new",result.cell,release,"out1"),)
                self.assertTrue(validate_temporal(MAP,stocks).valid)
                occupied={s.cell for s in stocks};by_id={s.cargo_id:s for s in stocks}
                self.assertEqual([x.release_time for x in result.evidence],sorted(s.release_time for s in stocks))
                for removal in result.evidence:
                    stock=by_id.pop(removal.cargo_id);occupied.remove(stock.cell)
                    facility=next(f for f in MAP.facilities if f.id==stock.outbound_port)
                    self.assertEqual(removal.path[0],stock.cell)
                    self.assertEqual(removal.path[-1],(facility.row,facility.col))
                    self.assertTrue(all(c not in occupied for c in removal.path))
                    self.assertTrue(all(abs(a[0]-b[0])+abs(a[1]-b[1])==1 for a,b in zip(removal.path,removal.path[1:])))
                self.assertFalse(by_id)

    def test_early_cargo_reuses_existing_proof_without_second_search(self):
        projected=(Stock("a",(1,1),10,"out1"),Stock("b",(3,5),20,"out2"))
        original=storage._validate_temporal
        with patch.object(storage,"_validate_temporal",wraps=original) as checks:
            result=allocate_storage(MAP,InitialCargo("new",0,"out1"),"in1",projected)
        self.assertIsNotNone(result.cell);self.assertEqual(checks.call_count,1)
        self.assertEqual(result.evidence[0].cargo_id,"new")

    def test_blocked_prior_evidence_falls_back_to_full_search(self):
        projected=(Stock("a",(1,1),10,"out1"),Stock("b",(1,2),20,"out2"))
        original=storage._validate_temporal
        with patch.object(storage,"_validate_temporal",wraps=original) as checks:
            result=allocate_storage(MAP,InitialCargo("new",30,"out1"),"in1",projected)
        self.assertEqual(result.cell,(1,5));self.assertEqual(checks.call_count,2)
        self.assertTrue(validate_temporal(MAP,projected+(Stock("new",result.cell,30,"out1"),)).valid)
