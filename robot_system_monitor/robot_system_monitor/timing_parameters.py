"""Startup-only timing parameters (seconds)."""
import math

from rcl_interfaces.msg import ParameterDescriptor


def positive_seconds(value, name):
    if type(value) not in (int, float) or not math.isfinite(value) or value <= 0.0:
        raise ValueError(f'{name} must be finite and positive')
    return float(value)


def declare_seconds(node, name, default):
    value = node.declare_parameter(name, float(default), ParameterDescriptor(
        description='Startup-only time threshold in seconds; validate before changing', read_only=True)).value
    return positive_seconds(value, name)
