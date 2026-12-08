"""
Low-battery words for the dot matrix.

The battery guard (battery_guard.py) publishes these on /dotmatrix/alert as
std_msgs/String, and led_matrix_node writes a fresh one ahead of the user's
/dotmatrix/text. Upstream sends pixel frames here, a word inside a battery
outline for its 8x24 matrix and a flash pattern for its LED strip. The
NeoRacer's panel is an 8x8 text matrix that renders and scrolls each line it
receives, and the car has no LED strip, so the words go as text and nothing
else is sent.

Dot matrix, one pass of the panel per word:

- warn (the first level): LOW, then BATT.
- floor (the stronger level): CHARGE, then NOW.

The guard only warns, so there is no countdown, no seconds and no SHUT or
DOWN.
"""

from __future__ import annotations

# The panel loops a written text with no gap, so a word that holds longer than
# one pass reads twice (LOWLOW), and a word that holds less is cut short. Each
# word therefore holds for one pass of the panel, from its letter count: the
# seconds the panel takes to scroll one letter through, and the letters' worth
# of blank panel a pass carries while the first letter enters and the last
# leaves. Upstream holds every word for FRAME_SEC, 1.0 s, on a matrix that
# shows a word whole. Measured on a car on 2026-12-07: four letters, BATT,
# took 2 s. Change these two values to retime the words.
LETTER_SEC = 0.5
PANEL_LETTERS = 2.0
WARN_CYCLE = ('LOW', 'BATT')
FLOOR_CYCLE = ('CHARGE', 'NOW')
# The words of each level that shows one; ok shows nothing.
WORDS = {'warn': WARN_CYCLE, 'floor': FLOOR_CYCLE}


def word_hold(word: str, letter_sec: float = LETTER_SEC) -> float:
    """Return the seconds `word` holds: one pass of the panel for its letters."""
    return letter_sec * (len(word) + PANEL_LETTERS)


def dot_word(level: str, elapsed: float, letter_sec: float = LETTER_SEC) -> str | None:
    """
    Return the dot matrix word for `level` at `elapsed` seconds into it, or None.

    The cycle starts at the level's first word, so a fresh level shows a whole
    word from its first letter.
    """
    cycle = WORDS.get(level)
    if cycle is None:
        return None
    holds = [word_hold(word, letter_sec) for word in cycle]
    into = elapsed % sum(holds)
    for word, hold in zip(cycle, holds, strict=True):
        if into < hold:
            return word
        into -= hold
    return cycle[-1]
