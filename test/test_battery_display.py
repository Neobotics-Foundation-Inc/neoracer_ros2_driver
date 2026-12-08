"""Unit tests for scripts/battery_display.py: the dot matrix words of each level."""

from conftest import load_script
import pytest

bd = load_script('battery_display')
bg = load_script('battery_guard')


class TestDotMatrix:
    def test_each_word_holds_for_one_pass_of_the_panel(self):
        # BATT took 2 s on the car; a longer word holds longer, a shorter one less.
        assert bd.word_hold('BATT') >= 2.0
        assert bd.word_hold('CHARGE') > bd.word_hold('BATT') > bd.word_hold('LOW')
        assert bd.word_hold('LOW') == bd.word_hold('NOW')
        assert bd.word_hold('BATT') == bd.LETTER_SEC * (4 + bd.PANEL_LETTERS)

    def test_warn_cycles_low_then_batt_once_each(self):
        low, batt = bd.word_hold('LOW'), bd.word_hold('BATT')
        assert bd.dot_word('warn', 0.0) == 'LOW'
        assert bd.dot_word('warn', low - 0.001) == 'LOW'
        assert bd.dot_word('warn', low) == 'BATT'
        assert bd.dot_word('warn', low + batt - 0.001) == 'BATT'
        assert bd.dot_word('warn', low + batt) == 'LOW'

    def test_floor_cycles_charge_then_now_once_each(self):
        charge, now = bd.word_hold('CHARGE'), bd.word_hold('NOW')
        assert bd.dot_word('floor', 0.0) == 'CHARGE'
        assert bd.dot_word('floor', charge - 0.001) == 'CHARGE'
        assert bd.dot_word('floor', charge) == 'NOW'
        assert bd.dot_word('floor', charge + now) == 'CHARGE'

    def test_a_fresh_level_starts_at_its_first_word(self):
        # The guard passes the time since the level began, so the first word shows whole.
        assert bd.dot_word('warn', 0.0) == 'LOW'
        assert bd.dot_word('floor', 0.0) == 'CHARGE'

    def test_nothing_when_ok(self):
        assert bd.dot_word('ok', 0.0) is None

    @pytest.mark.parametrize('level', ['countdown', 'off', ''])
    def test_nothing_for_a_level_the_guard_never_sets(self, level):
        assert bd.dot_word(level, 0.0) is None

    def test_the_letter_time_argument_scales_the_holds(self):
        words = [bd.dot_word('warn', t / 10, letter_sec=1.0) for t in range(0, 90)]
        low = int(bd.word_hold('LOW', 1.0) * 10)
        assert words[:low] == ['LOW'] * low
        assert words[low] == 'BATT'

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
        assert bg.DISPLAY_SEC <= bd.word_hold('LOW') / 2
        assert bg.battery_display is bd

    def test_the_words_go_to_the_matrix_and_no_led_strip(self):
        text = bg.Path(bg.__file__).read_text()
        assert "create_publisher(String, '/dotmatrix/alert', 1)" in text
        assert 'battery_display.dot_word(level, now - self._level_since)' in text
        assert '/led/alert' not in text
        assert 'UInt8MultiArray' not in text
