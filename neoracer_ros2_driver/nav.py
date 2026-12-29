"""
Navigation math shared by the Nav2 drive bridge and the Nav2 launch.

The bridge turns Nav2's velocity command (speed v, turn rate w) into the
normalized /drive command the mux forwards:

- Speed: throttle_node scales /drive speed by max_speed_forward/backward onto
  /motor, and the controller sends /motor times max_speed_mps to the drive
  board as a speed target in m/s. The bridge inverts both, inside its own
  limits: a speed under the floor (the slowest speed measured steady on the
  floor) is a stop, and a speed over a ceiling is driven at the ceiling, one
  ceiling forward and one in reverse.
- Steering: the path curvature w / v goes through the car's steering table
  (neoracer_ros2_driver/steering.py), the reverse table when backing up.

The launch reads the footprint from config/frames.yaml and the minimum
turning radius from the steering table.
"""

from __future__ import annotations

import copy
from dataclasses import dataclass
import math
from typing import Any

from .steering import SteeringTable


@dataclass(frozen=True)
class SpeedMap:
    """The bridge's speed limits and the car's scale between /drive and m/s."""

    floor_mps: float = 0.3  # the slowest speed measured steady on the floor; under it, a stop
    ceiling_mps: float = 1.02  # the most the bridge asks for going forward
    ceiling_reverse_mps: float = 0.6  # the same in reverse, at or below forward
    max_speed_mps: float = 6.0  # controller_node max_speed_mps: /motor 1.0 asks for this
    cap_forward: float = 1.0  # throttle_node max_speed_forward
    cap_backward: float = 1.0  # throttle_node max_speed_backward

    def ceiling(self, reverse: bool) -> float:
        """Return the most the bridge asks for in this direction, m/s."""
        return self.ceiling_reverse_mps if reverse else self.ceiling_mps

    def drive_speed(self, mps: float) -> float:
        """Return the /drive speed in [-1, 1] that targets `mps`; 0 under the floor."""
        if abs(mps) < self.floor_mps or mps == 0.0:
            return 0.0
        reverse = mps < 0
        target = min(abs(mps), self.ceiling(reverse))
        motor = target / self.max_speed_mps
        cap = self.cap_backward if reverse else self.cap_forward
        return math.copysign(min(motor / cap, 1.0), mps)

    def speed_of(self, drive: float) -> float:
        """Return the m/s a /drive speed asks the board for; the inverse of drive_speed."""
        cap = self.cap_forward if drive > 0 else self.cap_backward
        motor = min(abs(drive) * cap, 1.0)
        return math.copysign(motor * self.max_speed_mps, drive)


def drive_steering(mps: float, turn_rate: float, table: SteeringTable) -> float:
    """
    Return the /drive steering for Nav2's (speed, turn rate); 0 when not moving.

    Curvature is turn rate over speed, so it keeps its meaning in reverse; the
    reverse table gives the command there.
    """
    if abs(mps) < 1e-3:
        return 0.0
    curvature = turn_rate / mps
    return max(-1.0, min(1.0, table.command_for(curvature, reverse=mps < 0)))


def min_turning_radius(table: SteeringTable) -> float:
    """Return the tightest turn the car makes in every direction (both ways, both sides), m."""
    ends = [abs(k) for reverse in (False, True) for k in table.max_curvature(reverse) if k]
    return 1.0 / min(ends) if ends else 1.0


def footprint(frames: dict[str, Any]) -> list[list[float]]:
    """Return the car's outline in base_link, meters, from frames.yaml's footprint_* keys."""
    front = float(frames['footprint_front_x_mm']) / 1000.0
    rear = float(frames['footprint_rear_x_mm']) / 1000.0
    left = float(frames['footprint_left_y_mm']) / 1000.0
    right = float(frames['footprint_right_y_mm']) / 1000.0
    return [[front, left], [front, right], [rear, right], [rear, left]]


def footprint_text(points: list[list[float]]) -> str:
    """Return a footprint as the string Nav2's costmap parameter takes."""
    return '[' + ', '.join(f'[{x:.4f}, {y:.4f}]' for x, y in points) + ']'


def nav2_params(
    base: dict[str, Any], table: SteeringTable | None, frames: dict[str, Any]
) -> dict[str, Any]:
    """
    Return Nav2's parameter tree with this car's footprint and turning radius set.

    `base` is config/nav2.yaml (with any car profile override merged on top);
    it is not changed. The costmaps live inside the controller and planner
    servers, so the values go into the tree rather than onto a node.
    """
    tree = copy.deepcopy(base)
    shape = footprint_text(footprint(frames))
    for costmap in ('local_costmap', 'global_costmap'):
        tree[costmap][costmap]['ros__parameters']['footprint'] = shape
    if table is not None:
        planner = tree['planner_server']['ros__parameters']['GridBased']
        planner['minimum_turning_radius'] = round(min_turning_radius(table), 3)
    return tree


def merge(base: dict[str, Any], top: dict[str, Any]) -> dict[str, Any]:
    """Return `base` with `top` merged in, key by key at every depth."""
    out = copy.deepcopy(base)
    for key, value in top.items():
        if isinstance(value, dict) and isinstance(out.get(key), dict):
            out[key] = merge(out[key], value)
        else:
            out[key] = copy.deepcopy(value)
    return out
