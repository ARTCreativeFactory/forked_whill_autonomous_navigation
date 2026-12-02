"""Safety heartbeat unit tests: simulated time, no robot or ROS executor."""
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot_system_monitor.safety_client import SafetyClient, STATUS
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue


class FakeNode:
    def __init__(self):
        self.ns = 10_000_000_000

    def create_subscription(self, *args):
        return None

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=self.ns))


class SafetyClientTests(unittest.TestCase):
    def setUp(self):
        self.node = FakeNode()
        self.clock = patch('robot_system_monitor.safety_client.time.monotonic', return_value=100.0).start()
        self.addCleanup(patch.stopall)
        self.client = SafetyClient(self.node, mode='ekf', require_ekf_3d=True)

    def status(self, seq=1, generation=1, epoch='a', healthy=True, stamp=None, mode='ekf', state=None):
        stamp = self.node.ns if stamp is None else stamp
        status = DiagnosticStatus(name=STATUS,
            level=DiagnosticStatus.OK if healthy else DiagnosticStatus.ERROR,
            message='ok' if healthy else 'obstacle stale', values=[KeyValue(key=k, value=str(v)) for k, v in {
                'epoch': epoch, 'fault_generation': generation, 'sequence': seq,
                'localization_mode': mode, 'ekf_3d': 'true',
                'safety_state': state or ('normal' if healthy else 'unsafe')}.items()])
        msg = DiagnosticArray(status=[status])
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
        self.client.callback(msg)

    def test_degraded_continues_only_after_normal_arm(self):
        self.status(state='degraded')
        self.assertTrue(self.client.healthy())
        with self.assertRaises(RuntimeError):
            self.client.acknowledge()
        self.status(seq=2); self.client.acknowledge()
        self.status(seq=3, state='degraded')
        self.assertTrue(self.client.healthy())
        self.assertFalse(self.client.normal())
        self.assertFalse(self.client.latched)
        with self.assertRaises(RuntimeError):
            self.client.acknowledge()
        self.status(seq=4)
        self.assertTrue(self.client.normal())

    def test_inconsistent_state_rejected(self):
        self.status(state='unsafe')
        self.assertFalse(self.client.healthy())

    def test_startup_fail_closed(self):
        self.assertFalse(self.client.healthy())
        with self.assertRaises(RuntimeError):
            self.client.acknowledge()
        self.status()
        self.assertTrue(self.client.healthy())

    def test_fault_does_not_clear_on_recovery(self):
        self.status(); self.client.acknowledge()
        self.status(seq=2, generation=2, healthy=False)
        self.assertFalse(self.client.healthy())
        with self.assertRaises(RuntimeError):
            self.client.acknowledge()
        self.status(seq=3, generation=2)
        self.assertFalse(self.client.healthy())
        self.client.acknowledge()
        self.assertTrue(self.client.healthy())

    def test_fault_generation_catches_missed_unhealthy_message(self):
        self.status(); self.client.acknowledge()
        self.status(seq=8, generation=2)
        self.assertTrue(self.client.latched)
        self.assertFalse(self.client.healthy())

    def test_heartbeat_gap_is_latched_even_after_recovery(self):
        self.status(); self.client.acknowledge()
        self.clock.return_value = 100.501
        self.node.ns += 501_000_000
        self.status(seq=2)
        self.assertTrue(self.client.latched)
        self.assertFalse(self.client.healthy())

    def test_source_stamp_and_mode_checked(self):
        self.status(stamp=self.node.ns-600_000_000)
        self.assertFalse(self.client.healthy())
        self.status(mode='slam')
        self.assertFalse(self.client.healthy())
        self.status(seq=2)
        self.assertTrue(self.client.healthy())

    def test_monitor_restart_is_latched(self):
        self.status(); self.client.acknowledge()
        self.status(seq=1, epoch='b')
        self.assertFalse(self.client.healthy())

    def test_duplicate_sequence_rejected(self):
        self.status(); self.client.acknowledge()
        self.status()
        self.assertFalse(self.client.healthy())


if __name__ == '__main__':
    unittest.main()
