from pathlib import Path
import sys
from types import SimpleNamespace
import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'robot_system_monitor'))
from route_timing import DEFAULTS, declare_route_timing, timing


class FakeNode:
    def __init__(self, overrides=None):
        self.overrides = overrides or {}

    def declare_parameter(self, name, default, descriptor):
        assert descriptor.read_only
        return SimpleNamespace(value=self.overrides.get(name, default))


def test_yaml_and_defaults_match():
    path = Path(__file__).resolve().parents[1] / 'config/waypoint_route_runner.yaml'
    assert yaml.safe_load(path.read_text())['waypoint_route_runner']['ros__parameters'] == DEFAULTS


def test_override_and_defaults():
    node = FakeNode({'stop_confirmation_timeout_sec': 6.0})
    declare_route_timing(node)
    assert timing(node, 'stop_confirmation_timeout_sec') == 6.0
    assert timing(node, 'safety_heartbeat_timeout_sec') == 0.5


@pytest.mark.parametrize('bad', [0.0, -1.0, float('nan'), float('inf'), True])
def test_invalid_threshold_rejected(bad):
    with pytest.raises(ValueError):
        declare_route_timing(FakeNode({'odom_timeout_sec': bad}))
