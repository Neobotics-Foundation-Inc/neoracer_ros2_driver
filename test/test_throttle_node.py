"""Unit tests for throttle math helpers and the shipped throttle caps."""

import inspect
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

from ackermann_msgs.msg import AckermannDriveStamped
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from neoracer_ros2_driver.params import declare_positive_param
from neoracer_ros2_driver.throttle_node import (
    cap_speed,
    scale_speed,
    scale_steering,
    status_mode,
    ThrottleNode,
)
import pytest
import yaml

CONFIG = Path(__file__).resolve().parent.parent / 'config'
NAN, INF = float('nan'), float('inf')
# The mapping speed the cap is meant to give, in m/s (plan D12).
MAPPING_SPEED_MPS = 0.5


def _params(name: str, node: str) -> dict:
    return yaml.safe_load((CONFIG / name).read_text())[node]['ros__parameters']


class TestScaleSpeed:
    def test_zero_passes_through(self):
        assert scale_speed(0.0, 0.5, 0.6) == 0.0

    def test_full_forward(self):
        assert scale_speed(1.0, 0.5, 0.6) == pytest.approx(0.5)

    def test_full_reverse(self):
        assert scale_speed(-1.0, 0.5, 0.6) == pytest.approx(-0.6)

    def test_half_forward(self):
        assert scale_speed(0.5, 0.5, 0.6) == pytest.approx(0.25)

    def test_clamp_above_one(self):
        assert scale_speed(2.5, 0.5, 0.6) == pytest.approx(0.5)

    def test_clamp_below_neg_one(self):
        assert scale_speed(-2.5, 0.5, 0.6) == pytest.approx(-0.6)

    def test_asymmetric_caps(self):
        # Reverse cap should apply only when speed < 0
        assert scale_speed(1.0, 0.17, 0.24) == pytest.approx(0.17)
        assert scale_speed(-1.0, 0.17, 0.24) == pytest.approx(-0.24)

    @pytest.mark.parametrize('bad', [NAN, INF, -INF])
    def test_a_speed_that_is_not_finite_stops(self, bad):
        # clamp() alone would give the forward cap for NaN and +inf.
        assert scale_speed(bad, 1.0, 1.0) == 0.0
        assert scale_speed(bad, 0.17, 0.24) == 0.0


class TestScaleSteering:
    def test_zero_passes_through(self):
        assert scale_steering(0.0, 0.625) == 0.0

    def test_full_left(self):
        assert scale_steering(1.0, 0.625) == pytest.approx(0.625)

    def test_full_right(self):
        assert scale_steering(-1.0, 0.625) == pytest.approx(-0.625)

    def test_clamp_above_one(self):
        assert scale_steering(5.0, 0.625) == pytest.approx(0.625)

    def test_clamp_below_neg_one(self):
        assert scale_steering(-5.0, 0.625) == pytest.approx(-0.625)

    @pytest.mark.parametrize('bad', [NAN, INF, -INF])
    def test_an_angle_that_is_not_finite_steers_straight(self, bad):
        assert scale_steering(bad, 0.625) == 0.0
        assert scale_steering(bad, 0.625, cap=0.3) == 0.0


class TestMappingSpeedCap:
    @pytest.mark.parametrize(
        'speed,expected',
        [(1.0, 0.083), (-0.4, -0.083), (0.05, 0.05), (0.005, 0.005), (0.0, 0.0)],
    )
    def test_clips_and_keeps_smaller_commands(self, speed, expected):
        assert cap_speed(speed, 0.083) == pytest.approx(expected)

    def test_mode_from_status(self):
        msg = DiagnosticStatus(
            values=[KeyValue(key='map', value='room'), KeyValue(key='mode', value='mapping')]
        )
        assert status_mode(msg) == 'mapping'
        assert status_mode(DiagnosticStatus()) == ''


class TestMappingSteeringCap:
    @pytest.mark.parametrize(
        'angle,expected', [(1.0, 0.5), (-1.0, -0.5), (0.3, 0.3), (-0.5, -0.5), (0.0, 0.0)]
    )
    def test_clips_large_commands_and_keeps_small_ones(self, angle, expected):
        assert scale_steering(angle, 1.0, cap=0.5) == pytest.approx(expected)

    def test_no_cap_by_default(self):
        assert scale_steering(1.0, 1.0) == 1.0


class TestCapThroughDirectionCaps:
    """The mapping cap applies on the /motor side, after the per-direction caps."""

    @staticmethod
    def _motor(speed: float, max_fwd: float, max_back: float, cap: float = 0.083) -> float:
        return cap_speed(scale_speed(speed, max_fwd, max_back), cap)

    @pytest.mark.parametrize('max_fwd', [1.0, 0.17])
    def test_full_forward_lands_on_the_cap(self, max_fwd):
        assert self._motor(1.0, max_fwd, 0.24) == pytest.approx(0.083)

    @pytest.mark.parametrize('max_back', [1.0, 0.24])
    def test_full_reverse_lands_on_the_cap(self, max_back):
        assert self._motor(-1.0, 1.0, max_back) == pytest.approx(-0.083)

    def test_a_command_under_the_cap_passes_unchanged(self):
        # 0.4 x 0.17 = 0.068 and -0.3 x 0.24 = -0.072, both inside 0.083.
        assert self._motor(0.4, 0.17, 0.24) == pytest.approx(0.068)
        assert self._motor(-0.3, 0.17, 0.24) == pytest.approx(-0.072)

    def test_the_cap_does_not_raise_a_lower_direction_cap(self):
        assert self._motor(1.0, 0.05, 0.24, cap=0.083) == pytest.approx(0.05)


class TestSpeedCap:
    def test_off_at_one(self):
        assert cap_speed(scale_speed(1.0, 1.0, 1.0), 1.0) == pytest.approx(1.0)

    @pytest.mark.parametrize('speed,expected', [(1.0, 0.167), (-1.0, -0.167), (0.1, 0.1)])
    def test_clips_without_scaling(self, speed, expected):
        assert cap_speed(scale_speed(speed, 1.0, 1.0), 0.167) == pytest.approx(expected)

    def test_a_scale_that_is_not_finite_would_drive_at_the_cap(self):
        # The reason the scales go through the guard: 0.0 * NaN is NaN, and
        # cap_speed() turns NaN into the cap, so a stop would drive at the cap.
        assert cap_speed(scale_speed(0.0, NAN, 1.0), 1.0) == 1.0
        assert scale_steering(0.0, NAN) == 1.0

    def test_lowest_cap_wins_while_mapping(self):
        assert cap_speed(cap_speed(1.0, 0.167), 0.083) == pytest.approx(0.083)
        assert cap_speed(cap_speed(1.0, 0.05), 0.083) == pytest.approx(0.05)

    def test_shipped_default_is_off(self):
        assert _params('throttle.yaml', 'throttle_node')['speed_cap'] == 1.0


class TestShippedConfig:
    def test_mapping_cap_gives_half_a_metre_per_second(self):
        cap = _params('throttle.yaml', 'throttle_node')['mapping_speed_cap']
        max_speed_mps = _params('controller.yaml', 'controller_node')['max_speed_mps']
        assert cap * max_speed_mps == pytest.approx(MAPPING_SPEED_MPS, abs=0.01)

    def test_mapping_steering_cap_ships_off(self):
        assert _params('throttle.yaml', 'throttle_node')['mapping_steering_cap'] == 1.0

    def test_no_steering_trim_in_the_driver(self):
        # Plan D11: the trim lives in the ESP32 firmware (`trim set`).
        assert 'steering_trim' not in _params('throttle.yaml', 'throttle_node')
        assert _params('controller.yaml', 'controller_node')['steering_trim_deg'] == 0.0


class TestThrottleNodeCallbacks:
    """The mapping state and the caps through the node's own callbacks."""

    @staticmethod
    def _node(
        mapping_speed_cap: float = 0.083,
        mapping_steering_cap: float = 1.0,
        speed_cap: float = 1.0,
    ):
        node = ThrottleNode.__new__(ThrottleNode)
        node._max_fwd, node._max_back, node._max_steer = 1.0, 1.0, 0.625
        node._mapping_cap, node._mapping_steer = mapping_speed_cap, mapping_steering_cap
        node._speed_cap = speed_cap
        node._mapping = False
        node._pub = mock.Mock()
        node.logger = mock.Mock()
        node.get_logger = lambda: node.logger
        return node

    @staticmethod
    def _status(node, **values) -> None:
        pairs = [KeyValue(key=k, value=v) for k, v in values.items()]
        node._status_cb(DiagnosticStatus(values=pairs))

    @staticmethod
    def _drive(node, speed: float, steering: float) -> tuple:
        msg = AckermannDriveStamped()
        msg.drive.speed, msg.drive.steering_angle = speed, steering
        node._drive_cb(msg)
        out = node._pub.publish.call_args[0][0].drive
        return out.speed, out.steering_angle

    def test_no_status_means_no_caps(self):
        node = self._node()
        assert self._drive(node, 1.0, 1.0) == pytest.approx((1.0, 0.625))
        assert self._drive(node, -1.0, -1.0) == pytest.approx((-1.0, -0.625))

    def test_mapping_caps_both_directions_and_lifts_on_off(self):
        node = self._node(mapping_steering_cap=0.3)
        self._status(node, mode='mapping')
        assert self._drive(node, 1.0, 1.0) == pytest.approx((0.083, 0.3))
        assert self._drive(node, -1.0, -1.0) == pytest.approx((-0.083, -0.3))
        self._status(node, mode='off')
        assert self._drive(node, 1.0, 1.0) == pytest.approx((1.0, 0.625))

    def test_a_status_without_a_mode_lifts_the_caps(self):
        node = self._node()
        self._status(node, mode='mapping')
        self._status(node, map='room')
        assert self._drive(node, 1.0, 0.0) == pytest.approx((1.0, 0.0))

    def test_speed_cap_clips_both_directions_and_the_lowest_cap_wins(self):
        node = self._node(speed_cap=0.167)
        assert self._drive(node, 1.0, 1.0) == pytest.approx((0.167, 0.625))
        assert self._drive(node, -1.0, 0.0) == pytest.approx((-0.167, 0.0))
        assert self._drive(node, 0.1, 0.0) == pytest.approx((0.1, 0.0))
        self._status(node, mode='mapping')
        assert self._drive(node, 1.0, 0.0) == pytest.approx((0.083, 0.0))
        self._status(node, mode='off')
        assert self._drive(node, 1.0, 0.0) == pytest.approx((0.167, 0.0))
        node = self._node(speed_cap=0.05)
        self._status(node, mode='mapping')
        assert self._drive(node, 1.0, 0.0) == pytest.approx((0.05, 0.0))

    @pytest.mark.parametrize('bad', [NAN, INF, -INF])
    def test_a_field_that_is_not_finite_reads_as_zero_on_its_own(self, bad):
        node = self._node()
        assert self._drive(node, bad, bad) == (0.0, 0.0)
        assert self._drive(node, bad, 1.0) == pytest.approx((0.0, 0.625))
        assert self._drive(node, 0.5, bad) == pytest.approx((0.5, 0.0))
        self._status(node, mode='mapping')
        assert self._drive(node, bad, bad) == (0.0, 0.0)
        assert self._drive(node, bad, 1.0) == pytest.approx((0.0, 0.625))

    def test_the_caps_line_is_logged_once_per_change(self):
        node = self._node()
        for mode in ('mapping', 'mapping', 'localization', 'off'):
            self._status(node, mode=mode)
        lines = [c.args[0] for c in node.logger.info.call_args_list]
        assert lines == [
            'Mapping caps (speed 0.083, steering 1) on',
            'Mapping caps (speed 0.083, steering 1) off',
        ]


class _ParamNode:
    """declare_parameter() and get_logger() for the parameter guard, under test control."""

    def __init__(self, value):
        self.value = value
        self.logger = mock.Mock()

    def declare_parameter(self, name, default, descriptor=None):
        return SimpleNamespace(value=self.value)

    def get_logger(self):
        return self.logger


class TestCapGuard:
    """A cap that is not a finite number above 0 is replaced by its default, with an error."""

    @pytest.mark.parametrize('bad', [-0.083, 0.0, NAN, INF])
    def test_a_bad_speed_cap_uses_the_default(self, bad):
        node = _ParamNode(bad)
        assert declare_positive_param(node, 'mapping_speed_cap', 0.083) == 0.083
        node.logger.error.assert_called_once()
        assert 'mapping_speed_cap' in node.logger.error.call_args[0][0]

    def test_a_negative_steering_cap_uses_the_default(self):
        node = _ParamNode(-0.3)
        assert declare_positive_param(node, 'mapping_steering_cap', 1.0) == 1.0
        node.logger.error.assert_called_once()

    def test_a_good_cap_is_kept_without_an_error(self):
        node = _ParamNode(0.05)
        assert declare_positive_param(node, 'mapping_speed_cap', 0.083) == 0.05
        node.logger.error.assert_not_called()

    def test_an_integer_cap_is_read_as_a_number(self):
        # A YAML `speed_cap: 1` arrives as an int; a strictly typed double
        # parameter would stop the node at start, before the guard ran.
        node = _ParamNode(1)
        value = declare_positive_param(node, 'speed_cap', 1.0)
        assert value == 1.0 and isinstance(value, float)
        node.logger.error.assert_not_called()

    @pytest.mark.parametrize('bad', [-0.167, 0.0, NAN, INF])
    def test_a_bad_speed_cap_is_off(self, bad):
        # 0 would hold the car still, a negative cap would turn a stop into
        # the cap, and a NaN cap would turn every command into NaN.
        node = _ParamNode(bad)
        assert declare_positive_param(node, 'speed_cap', 1.0) == 1.0
        assert 'speed_cap must be a finite number above 0' in node.logger.error.call_args[0][0]

    @pytest.mark.parametrize(
        'name,fallback', [('max_speed_forward', 0.17), ('max_steering', 0.625)]
    )
    def test_a_bad_scale_uses_the_fallback(self, name, fallback):
        node = _ParamNode(NAN)
        assert declare_positive_param(node, name, fallback) == fallback
        assert f'{name} must be a finite number above 0' in node.logger.error.call_args[0][0]

    def test_every_cap_and_scale_is_read_through_the_guard(self):
        source = inspect.getsource(ThrottleNode.__init__)
        names = (
            'max_speed_forward',
            'max_speed_backward',
            'max_steering',
            'mapping_speed_cap',
            'mapping_steering_cap',
            'speed_cap',
        )
        for name in names:
            assert f"declare_positive_param(self, '{name}'" in source
