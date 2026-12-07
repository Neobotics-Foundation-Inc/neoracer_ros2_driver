"""Unit tests for neoracer_ros2_driver.limits."""

from neoracer_ros2_driver.limits import clamp, drop_non_finite, finite
import pytest

NAN, INF = float('nan'), float('inf')


class TestClamp:
    def test_within(self):
        assert clamp(0.3) == 0.3

    def test_saturates(self):
        assert clamp(2.0) == 1.0
        assert clamp(-2.0) == -1.0

    def test_custom_bounds(self):
        assert clamp(5.0, 0.0, 2.5) == 2.5
        assert clamp(-1.0, 0.0, 2.5) == 0.0

    def test_a_value_that_is_not_finite_lands_on_a_bound(self):
        # The reason finite() exists: on its own the clamp turns a bad
        # command into full speed or full lock.
        assert clamp(NAN) == 1.0 and clamp(INF) == 1.0 and clamp(-INF) == -1.0


class TestFinite:
    @pytest.mark.parametrize('value', [0.0, 0.3, -1.0, 2.5, -0.0])
    def test_a_finite_value_passes_through(self, value):
        assert finite(value) == value

    @pytest.mark.parametrize('bad', [NAN, INF, -INF])
    def test_nan_and_infinity_read_as_zero(self, bad):
        assert finite(bad) == 0.0
        assert clamp(finite(bad)) == 0.0

    def test_the_fallback_is_the_callers(self):
        assert finite(NAN, 0.083) == 0.083
        assert finite(0.5, 0.083) == 0.5


class TestDropNonFinite:
    def test_nan_and_infinity_are_dropped_and_finite_numbers_stay(self):
        values = {'speed': NAN, 'kp': INF, 'kd': -INF, 'window': 8, 'look_angle': 60.0}
        assert drop_non_finite(values) == {'window': 8, 'look_angle': 60.0}

    def test_their_spelled_out_forms_are_dropped_too(self):
        # yaml reads `speed: nan` as the string 'nan', which float() turns into NaN.
        values = {'speed': 'nan', 'kp': 'inf', 'kd': '-Infinity', 'lookahead': '3.0'}
        assert drop_non_finite(values) == {'lookahead': '3.0'}

    def test_values_that_are_not_numbers_stay(self):
        values = {'camera_topic': '/camera/color', 'mode': 'dynamic', 'on': True, 'none': None}
        assert drop_non_finite(values) == values

    def test_a_nested_mapping_is_filtered_the_same_way(self):
        values = {'wall': {'speed': NAN, 'kp': 0.9}, 'car': {}, 'target_hold': INF}
        assert drop_non_finite(values) == {'wall': {'kp': 0.9}, 'car': {}}

    def test_the_mapping_given_is_not_changed(self):
        values = {'speed': NAN, 'kp': 0.9}
        drop_non_finite(values)
        assert set(values) == {'speed', 'kp'}
