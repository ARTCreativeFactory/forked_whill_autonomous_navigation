from pathlib import Path
import sys
import unittest
import math

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot_system_monitor.bridge_budget import BridgeLimits, OdomHistory, OdomSample, age_reasons
from robot_system_monitor.safety_policy import GateAssessment, SafetyPolicy


class BudgetTests(unittest.TestCase):
    def setUp(self):
        self.limits = BridgeLimits(2.0, 0.15, 0.20, 0.10, 0.10)
        self.h = OdomHistory(self.limits)

    def add(self, t, x=0.0, yaw=0.0, sigma=0.01):
        return self.h.add(OdomSample(round(t*1e9), t, (x,0.,0.),
            (0.,0.,math.sin(yaw/2),math.cos(yaw/2)), sigma, sigma))

    def check(self, anchor=1.0, now=1.2):
        return self.h.check(round(anchor*1e9), round(now*1e9), now)

    def test_covered_small_motion(self):
        self.add(1.0); self.add(1.1, 0.03); self.add(1.2, 0.06)
        self.assertEqual(self.check(), [])

    def test_round_trip_distance(self):
        self.add(1.0); self.add(1.1, 0.1); self.add(1.2, 0.0)
        self.assertIn('distance', ' '.join(self.check()))

    def test_round_trip_rotation(self):
        self.add(1.0); self.add(1.1, yaw=0.15); self.add(1.2)
        self.assertIn('rotation', ' '.join(self.check()))

    def test_gap_and_reorder(self):
        self.add(1.0); self.add(1.3)
        self.assertTrue(self.check(now=1.3))
        self.add(1.1)
        self.assertTrue(self.check(now=1.3))

    def test_covariance(self):
        self.add(1.0); self.add(1.1, sigma=0.2); self.add(1.2)
        self.assertIn('covariance', ' '.join(self.check()))

    def test_stale_and_missing_history(self):
        self.assertTrue(self.check())
        self.add(1.0); self.add(1.1)
        self.assertTrue(self.check(now=1.4))

    def test_time_budget_and_clock_regression(self):
        self.assertFalse(age_reasons(1_000_000_000, 10., 0.1, 2_600_000_000, 11.5, self.limits))
        self.assertTrue(age_reasons(1_000_000_000, 10., 0.1, 3_100_000_000, 12., self.limits))
        self.assertTrue(age_reasons(1_000_000_000, 10., 0.1, 900_000_000, 10., self.limits))
        self.assertTrue(age_reasons(1_000_000_000, 10., 0.1, 1_500_000_000, 12., self.limits))

    def test_invalid_limits(self):
        with self.assertRaises(ValueError):
            BridgeLimits(2., 0., 0.1, 0.1, 0.1)

    def test_warning_does_not_latch_but_critical_fault_does(self):
        class Gate:
            result = GateAssessment(())
            def assess(self): return self.result
        loc, obstacle = Gate(), Gate()
        p = SafetyPolicy([loc, obstacle])
        self.assertEqual(p.evaluate().state, 'normal')
        loc.result = GateAssessment((), ('stale NDT',))
        d = p.evaluate()
        self.assertEqual((d.state, d.permitted, d.fault_generation), ('degraded', True, 0))
        obstacle.result = GateAssessment(('obstacle stale',))
        d = p.evaluate()
        self.assertEqual((d.state, d.permitted, d.fault_generation), ('unsafe', False, 1))


if __name__ == '__main__': unittest.main()
