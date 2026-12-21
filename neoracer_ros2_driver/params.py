"""
Declare a node's parameters: one table of defaults, or one guarded double at a time.

`declare_params` declares every name in a table with its default, as
upstream's nodes do. The guards below declare one double parameter each: a
number, a finite number, a finite number above 0.

A double parameter declared with a float default is strictly typed: a
hand-edited ``speed_cap: 1`` arrives from the YAML as an int, and the node
stops at start over the missing ``.0``, before any check runs. The guards
here declare the parameter dynamically typed, cast the value, and replace a
value that fails the rule with the default, with an error line in the node's
log, so the node runs on. An int or a float is a number; a bool or a string,
a quoted number included, is not, and falls back to the default. The
controller, the throttle node and the display node use them.
"""

import math
from typing import Any

from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node


def declare_params(node: Node, defaults: dict[str, Any]) -> dict[str, Any]:
    """
    Declare every name in `defaults` with its default; return {name: value in effect}.

    The value is what the launch YAML set, else the default. A default's type
    fixes the parameter's type, as with declare_parameter.
    """
    declared = node.declare_parameters('', list(defaults.items()))
    return {p.name: p.value for p in declared}


def declare_float_param(node: Node, name: str, default: float) -> float:
    """
    Declare a double parameter that tolerates integer YAML values.

    A hand-edited ``steering_trim_deg: -5`` arrives from the YAML as an int,
    and a strictly-typed double parameter stops the node at start over the
    missing ``.0``. Declare dynamically typed and cast instead; fall back to
    the default, with an error line, if the value is not an int or a float.
    A bool is an int in Python and ``float(True)`` is 1.0, so a YAML
    ``max_speed_forward: true`` would read as full scale; a bool and a
    string, a quoted number included, fall back as well.
    """
    value = node.declare_parameter(name, default, ParameterDescriptor(dynamic_typing=True)).value
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        return float(value)
    node.get_logger().error(
        f"parameter '{name}' must be a number, got {value!r}; using the default {default}"
    )
    return float(default)


def declare_finite_param(node: Node, name: str, default: float) -> float:
    """
    Declare a double parameter that must be a finite number, of either sign.

    A NaN or infinite value is logged and replaced by the default: the
    steering trim is added to every steering command, and a NaN trim would
    turn each one into NaN.
    """
    value = declare_float_param(node, name, default)
    if math.isfinite(value):
        return value
    node.get_logger().error(f'{name} must be a finite number, got {value:g}; using {default:g}')
    return float(default)


def declare_positive_param(node: Node, name: str, default: float) -> float:
    """
    Declare a double parameter that must be a finite number above 0.

    A value that is not is logged and replaced by the default, as the
    odometry parameters are: the controller and the throttle node carry the
    drive commands, and a bad value must not stop them.
    """
    value = declare_float_param(node, name, default)
    if math.isfinite(value) and value > 0.0:
        return value
    node.get_logger().error(
        f'{name} must be a finite number above 0, got {value:g}; using {default:g}'
    )
    return float(default)
