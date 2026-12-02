import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

sys.path.insert(
    0, str(Path(__file__).resolve().parents[1] / 'scripts')
)

from action_msgs.msg import GoalStatus
from navigation_client import RouteNavigator


class NavigationClientTest(unittest.TestCase):

    def make_nav(self, status, done=True, uncertain=False):
        future = Mock()
        future.done.return_value = done
        future.result.return_value = SimpleNamespace(status=status)

        return SimpleNamespace(
            goal_uncertain=uncertain,
            goal_handle=Mock(),
            result_future=future,
        )

    def test_succeeded(self):
        nav = self.make_nav(GoalStatus.STATUS_SUCCEEDED)

        self.assertEqual(
            RouteNavigator.result_status(nav),
            GoalStatus.STATUS_SUCCEEDED,
        )

    def test_aborted(self):
        nav = self.make_nav(GoalStatus.STATUS_ABORTED)

        self.assertEqual(
            RouteNavigator.result_status(nav),
            GoalStatus.STATUS_ABORTED,
        )

    def test_incomplete_result(self):
        nav = self.make_nav(
            GoalStatus.STATUS_EXECUTING, done=False,
        )

        with self.assertRaises(RuntimeError):
            RouteNavigator.result_status(nav)

    def test_unknown_status(self):
        nav = self.make_nav(GoalStatus.STATUS_UNKNOWN)

        with self.assertRaises(RuntimeError):
            RouteNavigator.result_status(nav)

    def test_uncertain_goal_rejects_new_goal(self):
        nav = self.make_nav(
            GoalStatus.STATUS_UNKNOWN, uncertain=True,
        )
        client = Mock()

        with self.assertRaises(RuntimeError):
            RouteNavigator.send_goal(nav, client, Mock())

        client.send_goal_async.assert_not_called()

    def test_uncertain_goal_cannot_confirm_cancel(self):
        nav = self.make_nav(
            GoalStatus.STATUS_UNKNOWN, uncertain=True,
        )

        self.assertFalse(
            RouteNavigator.cancel_and_confirm(nav)
        )


if __name__ == '__main__':
    unittest.main()