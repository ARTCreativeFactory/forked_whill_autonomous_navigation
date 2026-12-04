from pathlib import Path
from types import SimpleNamespace
import sys
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]

sys.path.insert(0, str(ROOT / 'nav2_waypoint_tools/scripts'))
sys.path.insert(0, str(ROOT / 'robot_system_monitor'))

from route_timing import (
    TIMING_NAMES, LIMIT_NAMES, COUNT_NAMES,
    declare_route_timing, timing, route_limit,
)


def load_params():
    runner_path = ROOT / 'nav2_waypoint_tools/config/waypoint_route_runner.yaml'
    abnormality_path = ROOT / 'robot_system_monitor/config/abnormality_params.yaml'
    runner = yaml.safe_load(
        runner_path.read_text()
    )['waypoint_route_runner']['ros__parameters']
    abnormality = yaml.safe_load(
        abnormality_path.read_text()
    )['waypoint_route_runner']['ros__parameters']
    assert not (runner.keys() & abnormality.keys())
    return {**runner, **abnormality}


class FakeNode:
    def __init__(self, overrides=None):
        self.overrides = load_params() if overrides is None else overrides

    def declare_parameter(self, name, parameter_type, descriptor):
        assert descriptor.read_only
        return SimpleNamespace(value=self.overrides.get(name))


def test_yaml_parameter_names():
    params = load_params()
    assert set(params) == set(TIMING_NAMES) | set(LIMIT_NAMES) | set(COUNT_NAMES)


def test_yaml_values():
    params = load_params()
    node = FakeNode(params)
    declare_route_timing(node)
    for name in TIMING_NAMES:
        assert timing(node, name) == params[name]
    for name in (*LIMIT_NAMES, *COUNT_NAMES):
        assert route_limit(node, name) == params[name]


@pytest.mark.parametrize('bad', [
    0.0, -1.0, float('nan'), float('inf'), True,
])
def test_invalid_timing_rejected(bad):
    params = load_params()
    params['odom_timeout_sec'] = bad
    with pytest.raises(ValueError):
        declare_route_timing(FakeNode(params))


@pytest.mark.parametrize('bad', [
    0.0, -1.0, float('nan'), float('inf'), True,
])
def test_invalid_distance_rejected(bad):
    params = load_params()
    params['progress_max_offset_m'] = bad
    with pytest.raises(ValueError):
        declare_route_timing(FakeNode(params))


def test_missing_parameter_rejected():
    params = load_params()
    params.pop('recovery_pose_tf_timeout_sec')
    with pytest.raises(ValueError):
        declare_route_timing(FakeNode(params))


@pytest.mark.parametrize('name, bad', [
    ('recovery_attempts', 0),
    ('recovery_attempts', 6),
    ('recovery_attempts', 2.5),
    ('recovery_attempts', True),
    ('max_consecutive_skips', -1),
    ('max_consecutive_skips', 31),
    ('recovery_max_offset_m', 5.1),
])
def test_invalid_recovery_parameter(name, bad):
    params = load_params()
    params[name] = bad
    with pytest.raises(ValueError):
        declare_route_timing(FakeNode(params))