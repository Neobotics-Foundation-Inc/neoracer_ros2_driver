"""Unit tests for neoracer_ros2_driver.limits."""

from neoracer_ros2_driver.limits import clamp, finite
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
