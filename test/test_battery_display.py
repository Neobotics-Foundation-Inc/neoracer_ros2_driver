"""Unit tests for scripts/battery_display.py: the dot matrix words of each level."""

from conftest import load_script
import pytest

bd = load_script('battery_display')
bg = load_script('battery_guard')


class TestDotMatrix:
    # `periods` is the time in word periods, so the cases hold when WORD_SEC changes.
    @pytest.mark.parametrize(
        'periods,text', [(0.2, 'LOW'), (1.2, 'BATT'), (2.2, 'LOW'), (3.2, 'BATT')]
    )
    def test_warn_cycles_low_then_batt(self, periods, text):
        assert bd.dot_word('warn', periods * bd.WORD_SEC) == text

    @pytest.mark.parametrize(
        'periods,text', [(0.2, 'CHARGE'), (1.2, 'NOW'), (2.2, 'CHARGE'), (3.2, 'NOW')]
    )
    def test_floor_cycles_charge_then_now(self, periods, text):
        assert bd.dot_word('floor', periods * bd.WORD_SEC) == text

    def test_nothing_when_ok(self):
        assert bd.dot_word('ok', 0.0) is None

    @pytest.mark.parametrize('level', ['countdown', 'off', ''])
    def test_nothing_for_a_level_the_guard_never_sets(self, level):
        assert bd.dot_word(level, 0.0) is None

    def test_the_period_covers_the_longest_words_pass(self):
        # The panel scrolled the four letters of BATT through in 2 s;
        # the six of CHARGE need that time scaled by the letter count.
        longest = max(len(w) for cycle in bd.WORDS.values() for w in cycle)
        assert longest == 6
        assert bd.WORD_SEC >= 2.0 * longest / 4
        assert bd.WORD_SEC == 3.0
        # The word changes on the period's boundary and nowhere else.
        assert bd.dot_word('warn', bd.WORD_SEC - 0.001) == 'LOW'
        assert bd.dot_word('warn', bd.WORD_SEC) == 'BATT'

    def test_the_period_argument_sets_the_hold(self):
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


class TestGuard:
    def test_the_guard_sends_the_word_every_half_second(self):
        # Two sends per word, so one lost message costs one word. Upstream's
        # 20 frames a second would restart the panel's scroll twenty times a word.
        assert bg.DISPLAY_SEC == 0.5
        assert bg.DISPLAY_SEC <= bd.WORD_SEC / 2
        assert bg.battery_display is bd

    def test_the_words_go_to_the_matrix_and_no_led_strip(self):
        text = bg.Path(bg.__file__).read_text()
        assert "create_publisher(String, '/dotmatrix/alert', 1)" in text
        assert 'battery_display.dot_word(level, now)' in text
        assert '/led/alert' not in text
        assert 'UInt8MultiArray' not in text
