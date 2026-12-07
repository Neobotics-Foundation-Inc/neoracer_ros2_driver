"""
Low-battery words for the dot matrix.

The battery guard (battery_guard.py) publishes these on /dotmatrix/alert as
std_msgs/String, and led_matrix_node writes a fresh one ahead of the user's
/dotmatrix/text. Upstream sends pixel frames here, a word inside a battery
outline for its 8x24 matrix and a flash pattern for its LED strip. The
NeoRacer's panel is an 8x8 text matrix that renders and scrolls each line it
receives, and the car has no LED strip, so the words go as text and nothing
else is sent.

Dot matrix, one word per WORD_SEC:

- warn (the first level): LOW, then BATT.
- floor (the stronger level): CHARGE, then NOW.

The guard only warns, so there is no countdown, no seconds and no SHUT or
DOWN.
"""

from __future__ import annotations

import math

# Seconds each word holds before the next (upstream's FRAME_SEC, 1.0 s on a
# matrix that shows a word whole). Every word here is wider than the 8x8
# panel and scrolls through it, so the hold covers the longest word's pass:
# the panel took 2 s for the four letters of BATT (measured on a car on
# 2026-12-07), so the six letters of CHARGE take 2 x 6 / 4, 3 s. Change this
# one value to retime the words.
WORD_SEC = 3.0
WARN_CYCLE = ('LOW', 'BATT')
FLOOR_CYCLE = ('CHARGE', 'NOW')
# The words of each level that shows one; ok shows nothing.
WORDS = {'warn': WARN_CYCLE, 'floor': FLOOR_CYCLE}


def dot_word(level: str, now: float, period: float = WORD_SEC) -> str | None:
    """Return the dot matrix word for `level` at `now`, or None when there is no alert."""
    cycle = WORDS.get(level)
    if cycle is None:
        return None
    return cycle[math.floor(now / period) % len(cycle)]
