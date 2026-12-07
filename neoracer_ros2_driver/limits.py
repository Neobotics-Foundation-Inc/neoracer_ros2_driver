"""Command-range helpers shared by the drive-path nodes and the lab dashboards."""

from collections.abc import Mapping
import math
from typing import Any


def clamp(value: float, low: float = -1.0, high: float = 1.0) -> float:
    return max(low, min(high, value))


def finite(value: float, fallback: float = 0.0) -> float:
    """
    Return value, or fallback when it is NaN or infinite.

    clamp() turns NaN and +inf into its high bound and -inf into its low
    bound, so a drive command goes through here first: a bad /drive or
    /motor value then stops the car in place of driving it at full speed.
    """
    return value if math.isfinite(value) else fallback


def drop_non_finite(values: Mapping[str, Any]) -> dict[str, Any]:
    """
    Return a copy of a settings mapping without the values that read as NaN or infinity.

    A lab dashboard passes its car profile file and each posted form through
    here, so a NaN or infinite tuning value is skipped and the shipped or the
    old value stays, where the dashboard's own clamp would have turned it into
    its top (speed 1.0 or full lock). A nested mapping is copied the same way.
    A value float() cannot read, such as a topic name or a mode word, stays.
    """
    out: dict[str, Any] = {}
    for key, value in values.items():
        if isinstance(value, Mapping):
            out[key] = drop_non_finite(value)
            continue
        try:
            number = float(value)
        except (TypeError, ValueError):
            out[key] = value
            continue
        if math.isfinite(number):
            out[key] = value
    return out
