"""Command-range helpers shared by the drive-path nodes."""

import math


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
