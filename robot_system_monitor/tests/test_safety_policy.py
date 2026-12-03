from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot_system_monitor.abnormality_detection import SafetyPolicy


class FakeGate:
    def __init__(self):
        self.reasons = []

    def failure_reasons(self):
        return self.reasons


class SafetyPolicyTests(unittest.TestCase):
    def test_startup_and_recovery(self):
        gate = FakeGate()
        gate.reasons = ['not received']
        policy = SafetyPolicy([gate])
        decision = policy.evaluate()
        self.assertFalse(decision.permitted)
        self.assertEqual(decision.fault_generation, 1)
        self.assertEqual(policy.evaluate().fault_generation, 1)
        gate.reasons = []
        decision = policy.evaluate()
        self.assertTrue(decision.permitted)
        self.assertEqual(decision.fault_generation, 1)
        gate.reasons = ['stale']
        self.assertEqual(policy.evaluate().fault_generation, 2)

    def test_multiple_failures(self):
        a, b = FakeGate(), FakeGate()
        a.reasons, b.reasons = ['localization stale'], ['obstacle stale']
        result = SafetyPolicy([a, b]).evaluate()
        self.assertFalse(result.permitted)
        self.assertEqual(result.reasons, ('localization stale', 'obstacle stale'))

    def test_empty_policy_rejected(self):
        with self.assertRaises(ValueError):
            SafetyPolicy([])

    def test_observation_warning_is_not_a_safety_gate(self):
        safety, observation = FakeGate(), FakeGate()
        policy = SafetyPolicy([safety])
        observation.reasons = ['NDT warning']
        self.assertTrue(policy.evaluate().permitted)
        self.assertEqual(policy.evaluate().fault_generation, 0)


if __name__ == '__main__':
    unittest.main()
