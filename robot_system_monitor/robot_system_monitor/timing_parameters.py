"""Startup-only timing parameters (seconds)."""
import math
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.parameter import Parameter


def positive_seconds(value, name):
    if type(value) not in (int, float) or not math.isfinite(value) or value <= 0.0:
        raise ValueError(f'{name} must be finite and positive')
    return float(value)


def declare_seconds(node, name, default):
    value = node.declare_parameter(name, float(default), ParameterDescriptor(
        description='Startup-only time threshold in seconds; validate before changing', read_only=True)).value
    return positive_seconds(value, name)


def declare_required_float(node, name, *, allow_zero=False):
    descriptor = ParameterDescriptor(
        description='Required startup-only numeric parameter',
        read_only=True,
    )
    value = node.declare_parameter(
        name, Parameter.Type.DOUBLE, descriptor,
    ).value
    if type(value) is not float or not math.isfinite(value):
        raise ValueError(f'{name} must be a finite floating-point value')
    if value < 0.0 or (not allow_zero and value == 0.0):
        raise ValueError(f'Invalid parameter value: {name}={value}')
    return value


def declare_required_bool(node, name):
    descriptor = ParameterDescriptor(
        description='Required startup-only boolean parameter',
        read_only=True,
    )
    value = node.declare_parameter(
        name, Parameter.Type.BOOL, descriptor,
    ).value
    if type(value) is not bool:
        raise ValueError(f'{name} must be boolean')
    return value


def declare_required_int(node, name, *, minimum=1, maximum=None):
    descriptor = ParameterDescriptor(
        description='Required startup-only integer parameter',
        read_only=True,
    )
    value = node.declare_parameter(
        name, Parameter.Type.INTEGER, descriptor,
    ).value
    if type(value) is not int or value < minimum:
        raise ValueError(f'Invalid integer parameter: {name}={value}')
    if maximum is not None and value > maximum:
        raise ValueError(f'Parameter exceeds maximum: {name}={value}')
    return value
