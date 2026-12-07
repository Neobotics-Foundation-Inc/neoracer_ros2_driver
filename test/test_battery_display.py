"""Unit tests for scripts/battery_display.py: the dot matrix words of each level."""

from conftest import load_script
import pytest

bd = load_script('battery_display')
bg = load_script('battery_guard')


class TestDotMatrix:
    @pytest.mark.parametrize(
        'now,text', [(0.2, 'LOW'), (1.2, 'BATT'), (2.2, 'LOW'), (3.2, 'BATT')]
    )
    def test_warn_cycles_low_then_batt(self, now, text):
        assert bd.dot_word('warn', now) == text

    @pytest.mark.parametrize(
        'now,text', [(0.2, 'CHARGE'), (1.2, 'NOW'), (2.2, 'CHARGE'), (3.2, 'NOW')]
    )
    def test_floor_cycles_charge_then_now(self, now, text):
        assert bd.dot_word('floor', now) == text

    def test_nothing_when_ok(self):
        assert bd.dot_word('ok', 0.0) is None

    @pytest.mark.parametrize('level', ['countdown', 'off', ''])
    def test_nothing_for_a_level_the_guard_never_sets(self, level):
        assert bd.dot_word(level, 0.0) is None

    def test_one_word_a_second_as_upstream(self):
        assert bd.WORD_SEC == 1.0
        # The word changes on the period's boundary and nowhere else.
        assert bd.dot_word('warn', 0.999) == 'LOW'
        assert bd.dot_word('warn', 1.0) == 'BATT'

    def test_a_longer_period_holds_each_word_longer(self):
        words = [bd.dot_word('warn', t / 10, period=2.5) for t in range(0, 50)]
        assert words == ['LOW'] * 25 + ['BATT'] * 25

    def test_words_only_no_seconds_shut_or_down(self):
        words = {w for cycle in bd.WORDS.values() for w in cycle}
        assert words == {'LOW', 'BATT', 'CHARGE', 'NOW'}
        assert all(w.isalpha() and w.isupper() for w in words)

    def test_the_levels_are_the_guards(self):
        assert set(bd.WORDS) == set(bg.LEVELS) - {'ok'}
        for level in bg.LEVELS:
            assert (bd.dot_word(level, 0.0) is None) == (level == 'ok')
