"""Unit tests for scripts/battery_guard.py: levels, the sample rule, status values, the log."""

import csv
import math

from conftest import load_script
from neoracer_ros2_driver.battery import BatteryConfig
import pytest

bg = load_script('battery_guard')

CFG = BatteryConfig()
CELLS = CFG.cells
# A pack above both levels, one just under the first level and one just under
# the stronger level, read from the shipped config so a change there moves
# these with it. The board reports no current.
OK_V = CFG.warn_volts(CELLS) + 0.4
WARN_V = CFG.warn_volts(CELLS) - 0.05
FLOOR_V = CFG.floor_volts(CELLS) - 0.05
# The clear band on the 3S pack, a median inside the first level's band, one
# clear of it, and one clear of the stronger level's band but not of the first's.
BAND_V = bg.CLEAR_BAND_CELL_VOLTS * CELLS
IN_BAND_V = CFG.warn_volts(CELLS) + BAND_V - 0.05
CLEAR_V = CFG.warn_volts(CELLS) + BAND_V + 0.05
FLOOR_CLEAR_V = CFG.floor_volts(CELLS) + BAND_V + 0.02
NO_AMPS = math.nan
# The board sends one reading every 2 s.
PERIOD = 1.0 / bg.STATE_HZ


def _run(guard, volts, seconds, start, amps=NO_AMPS, feed=True, period=PERIOD):
    """Feed one sample every `period` s (or none, with feed=False) and tick every second."""
    events = []
    t = start
    for _ in range(int(seconds)):
        if feed and (t - start) % period == 0:
            guard.add((t, volts, amps))
        events += guard.tick(t)
        t += 1.0
    return t, events


class TestLevels:
    def test_ok_while_above_the_levels(self):
        guard = bg.Guard(BatteryConfig())
        _, events = _run(guard, OK_V, 400, 0.0)
        assert guard.level == 'ok' and events == []
        assert guard.last.valid and guard.last.volts == OK_V

    def test_warns_once_the_median_has_its_readings(self):
        # 12 readings at 0.5 Hz: the twelfth arrives 22 s after the first.
        guard = bg.Guard(BatteryConfig())
        t, events = _run(guard, WARN_V, 22, 0.0)
        assert guard.level == 'ok' and events == []
        _, events = _run(guard, WARN_V, 8, t)
        assert guard.level == 'warn' and events == ['warn']

    def test_warn_from_a_good_pack(self):
        # The median crosses once more than half of its window is under the level.
        guard = bg.Guard(BatteryConfig())
        t, _ = _run(guard, OK_V, 100, 0.0)
        t, events = _run(guard, WARN_V, 14, t)
        assert guard.level == 'ok' and events == []
        _, events = _run(guard, WARN_V, 10, t)
        assert guard.level == 'warn' and events == ['warn']

    def test_warning_clears_after_the_hold(self):
        guard = bg.Guard(BatteryConfig())
        t, _ = _run(guard, WARN_V, 100, 0.0)
        assert guard.level == 'warn'
        t, events = _run(guard, OK_V, 60, t)
        assert guard.level == 'warn' and events == []
        _, events = _run(guard, OK_V, 30, t)
        assert guard.level == 'ok' and events == ['clear']

    def test_a_short_rise_does_not_clear(self):
        guard = bg.Guard(BatteryConfig())
        t, _ = _run(guard, WARN_V, 100, 0.0)
        t, _ = _run(guard, OK_V, 50, t)
        _, events = _run(guard, WARN_V, 100, t)
        assert guard.level == 'warn' and events == []

    def test_a_short_dip_does_not_warn(self):
        guard = bg.Guard(BatteryConfig())
        t, _ = _run(guard, OK_V, 100, 0.0)
        t, _ = _run(guard, WARN_V, 10, t)
        _, events = _run(guard, OK_V, 60, t)
        assert guard.level == 'ok' and events == []

    def test_stale_data_never_warns(self):
        guard = bg.Guard(BatteryConfig())
        t, _ = _run(guard, WARN_V, 10, 0.0)
        _, events = _run(guard, WARN_V, 300, t, feed=False)
        assert guard.level == 'ok' and events == []
        assert not guard.last.valid

    def test_implausible_data_never_warns(self):
        # About 1 V: the board on USB power alone.
        guard = bg.Guard(BatteryConfig())
        t, _ = _run(guard, OK_V, 100, 0.0)
        _, events = _run(guard, 1.0, 200, t)
        assert guard.level == 'ok' and events == []
        assert not guard.last.valid

    def test_implausible_readings_never_count_in_the_median(self):
        # A minute on USB power alone, about 1 V, then a charged pack is
        # connected. The median takes the pack's readings only, so no level
        # is set at any point.
        guard = bg.Guard(BatteryConfig())
        t, events = _run(guard, 1.0, 60, 0.0)
        assert guard.level == 'ok' and events == []
        _, events = _run(guard, 12.4, 100, t)
        assert guard.level == 'ok' and events == []
        assert guard.median_volts(t + 100) == 12.4

    def test_a_warning_holds_through_stale_data(self):
        guard = bg.Guard(BatteryConfig())
        t, _ = _run(guard, WARN_V, 100, 0.0)
        _, events = _run(guard, WARN_V, 100, t, feed=False)
        assert guard.level == 'warn' and events == []


class TestFloor:
    """The stronger level; nothing counts down."""

    def test_floor_from_warn(self):
        guard = bg.Guard(BatteryConfig())
        t, _ = _run(guard, WARN_V, 100, 0.0)
        _, events = _run(guard, FLOOR_V, 40, t)
        assert guard.level == 'floor' and events == ['floor']

    def test_floor_from_a_fresh_start(self):
        # A guard started on a low pack goes to the stronger level directly.
        guard = bg.Guard(BatteryConfig())
        _, events = _run(guard, FLOOR_V, 40, 0.0)
        assert guard.level == 'floor' and events == ['floor']

    def test_floor_holds_without_a_countdown(self):
        guard = bg.Guard(BatteryConfig())
        t, _ = _run(guard, FLOOR_V, 40, 0.0)
        _, events = _run(guard, FLOOR_V, 600, t)
        assert guard.level == 'floor' and events == []
        assert not hasattr(guard, 'shutdown_at') and not hasattr(guard, 'cancel')
        assert not hasattr(bg, 'COUNTDOWN_SEC') and not hasattr(bg, 'write_last_shutdown')

    def test_floor_falls_back_to_warn_after_the_hold(self):
        # Above the stronger level's band, under the first level's.
        guard = bg.Guard(BatteryConfig())
        t, _ = _run(guard, FLOOR_V, 100, 0.0)
        t, events = _run(guard, FLOOR_CLEAR_V, 60, t)
        assert guard.level == 'floor' and events == []
        _, events = _run(guard, FLOOR_CLEAR_V, 30, t)
        assert guard.level == 'warn' and events == ['warn']

    def test_floor_scales_with_cells(self):
        # cells 0: the count is read from the first voltage, as upstream ships.
        guard = bg.Guard(BatteryConfig(cells=0))
        t, _ = _run(guard, OK_V * 2 / 3, 100, 0.0)
        assert guard.cells == 2
        _, events = _run(guard, FLOOR_V * 2 / 3, 40, t)
        assert events == ['floor']

    def test_warn_override_raises_the_first_level(self):
        # The bench flag: a good pack reads as the first level.
        guard = bg.Guard(BatteryConfig(warn_cell_volts=4.3))
        _, events = _run(guard, OK_V, 40, 0.0)
        assert guard.level == 'warn' and events == ['warn']

    def test_floor_override_raises_the_stronger_level(self):
        guard = bg.Guard(BatteryConfig(floor_cell_volts=4.3))
        _, events = _run(guard, OK_V, 40, 0.0)
        assert guard.level == 'floor' and events == ['floor']


class TestClearBand:
    """A level clears only above its threshold plus the band, held for HOLD_SEC."""

    def test_the_band_is_0_05_v_per_cell(self):
        assert bg.CLEAR_BAND_CELL_VOLTS == 0.05
        assert BAND_V == pytest.approx(0.15)

    def test_a_pack_near_the_level_stays_at_warn(self):
        # 11.05 V under load and 11.2 V at rest, in turn: inside the band, so
        # no line and no bell at each turn.
        guard = bg.Guard(BatteryConfig())
        t, _ = _run(guard, WARN_V, 100, 0.0)
        assert guard.level == 'warn'
        events = []
        for _ in range(4):
            t, ev = _run(guard, IN_BAND_V, 30, t)
            events += ev
            t, ev = _run(guard, WARN_V, 30, t)
            events += ev
        assert guard.level == 'warn' and events == []

    def test_a_median_inside_the_band_never_clears(self):
        guard = bg.Guard(BatteryConfig())
        t, _ = _run(guard, WARN_V, 100, 0.0)
        _, events = _run(guard, IN_BAND_V, 300, t)
        assert guard.level == 'warn' and events == []

    def test_a_median_above_the_band_clears_after_the_hold(self):
        guard = bg.Guard(BatteryConfig())
        t, _ = _run(guard, WARN_V, 100, 0.0)
        t, events = _run(guard, CLEAR_V, 60, t)
        assert guard.level == 'warn' and events == []
        _, events = _run(guard, CLEAR_V, 30, t)
        assert guard.level == 'ok' and events == ['clear']

    def test_a_dip_into_the_band_restarts_the_hold(self):
        guard = bg.Guard(BatteryConfig())
        t, _ = _run(guard, WARN_V, 100, 0.0)
        t, _ = _run(guard, CLEAR_V, 50, t)
        t, _ = _run(guard, IN_BAND_V, 40, t)
        t, events = _run(guard, CLEAR_V, 50, t)
        assert guard.level == 'warn' and events == []
        _, events = _run(guard, CLEAR_V, 40, t)
        assert guard.level == 'ok' and events == ['clear']

    def test_floor_holds_inside_its_band(self):
        # 11.05 V is under the first level and inside the stronger level's band.
        guard = bg.Guard(BatteryConfig())
        t, _ = _run(guard, FLOOR_V, 100, 0.0)
        _, events = _run(guard, WARN_V, 300, t)
        assert guard.level == 'floor' and events == []


class TestSampleRule:
    """The median needs 80 percent of the readings expected at 0.5 Hz: 12 of 15."""

    def test_twelve_of_fifteen(self):
        assert bg.MIN_MEDIAN_SAMPLES == 12
        assert bg.MEDIAN_SEC * bg.STATE_HZ == 15

    def test_eleven_readings_set_no_level(self):
        guard = bg.Guard(BatteryConfig())
        for k in range(11):
            guard.add((2.0 * k, WARN_V, NO_AMPS))
        assert guard.tick(21.0) == [] and guard.level == 'ok'
        assert guard.median_volts(21.0) is None
        guard.add((22.0, WARN_V, NO_AMPS))
        assert guard.tick(22.0) == ['warn']
        assert guard.median_volts(22.0) == WARN_V

    def test_lost_readings_hold_the_level(self):
        # Every other reading lost: 8 of 15 in the window, under the rule, so
        # the median is unknown and the level stays where it was.
        guard = bg.Guard(BatteryConfig())
        t, _ = _run(guard, WARN_V, 100, 0.0)
        _, events = _run(guard, OK_V, 200, t, period=2 * PERIOD)
        assert guard.level == 'warn' and events == []
        assert guard.last.valid

    def test_a_faster_feed_counts_readings_not_seconds(self):
        guard = bg.Guard(BatteryConfig())
        _, events = _run(guard, WARN_V, 12, 0.0, period=1.0)
        assert events == ['warn']


class TestCells:
    def test_config_sets_cells(self):
        guard = bg.Guard(BatteryConfig())
        assert guard.cells == 3
        assert guard.add((0.0, 8.2, NO_AMPS)) is False
        assert guard.cells == 3 and guard.cells_known

    def test_detected_from_the_first_sample(self):
        guard = bg.Guard(BatteryConfig(cells=0))
        assert guard.add((0.0, 8.2, NO_AMPS)) is True
        assert guard.add((1.0, 8.2, NO_AMPS)) is False
        assert guard.cells == 2 and guard.cells_known

    def test_unknown_battery_still_gets_its_levels(self):
        guard = bg.Guard(BatteryConfig(cells=0))
        guard.add((0.0, 9.0, NO_AMPS))
        assert guard.cells == 2 and not guard.cells_known


class TestStatusAndLog:
    def test_status_values(self):
        guard = bg.Guard(BatteryConfig())
        t, _ = _run(guard, FLOOR_V, 40, 0.0)
        values = bg.status_values(guard)
        assert values['level'] == 'floor'
        assert values['cells'] == '3' and values['valid'] == 'true'
        assert values['volts'] == f'{FLOOR_V:.2f}'
        assert set(values) == {
            'level', 'valid', 'volts', 'soc', 'power_w', 'minutes_left',
            'capacity_mah', 'cells', 'cells_known',
        }  # fmt: skip

    def test_status_before_data(self):
        values = bg.status_values(bg.Guard(BatteryConfig()))
        assert values['valid'] == 'false' and values['minutes_left'] == ''

    def test_status_never_carries_nan(self):
        # With no current reading the window fills (min_samples, 60 s at
        # 0.5 Hz) and the estimate still has no charge, power or time left:
        # the three are empty strings, never 0 or nan, and every number parses.
        guard = bg.Guard(BatteryConfig())
        _run(guard, OK_V, 200, 0.0)
        values = bg.status_values(guard)
        assert values['valid'] == 'true'
        assert (values['soc'], values['power_w'], values['minutes_left']) == ('', '', '')
        for key, text in values.items():
            assert 'nan' not in text.lower(), key
            if key not in ('level', 'valid', 'cells_known') and text:
                assert math.isfinite(float(text)), key

    def test_num_formats(self):
        assert bg.num(None, 2) == '' and bg.num(math.nan, 2) == '' and bg.num(math.inf, 0) == ''
        assert bg.num(11.123, 2) == '11.12'

    def test_csv_log_appends_with_one_header(self, tmp_path):
        guard = bg.Guard(BatteryConfig())
        _run(guard, OK_V, 40, 0.0)
        path = tmp_path / 'battery' / 'run.csv'
        log = bg.CsvLog(path)
        log.write(bg.csv_row((38.0, OK_V, NO_AMPS), guard, ''))
        log.close()
        log = bg.CsvLog(path)
        log.write(bg.csv_row(None, guard, 'warn'))
        log.close()
        assert b'\r' not in path.read_bytes()
        rows = list(csv.reader(path.open()))
        assert rows[0] == list(bg.CSV_FIELDS)
        assert len(rows) == 3
        assert rows[1][:3] == ['38.000', f'{OK_V:.4f}', '']
        assert rows[1][8] == 'ok' and rows[2][9] == 'warn'
        assert rows[2][1] == ''
        assert 'nan' not in path.read_text()

    def test_csv_log_write_does_not_wait_for_the_disk(self, tmp_path, monkeypatch):
        stalled = bg.threading.Event()
        real_fsync = bg.os.fsync

        def slow_fsync(fd):
            stalled.wait(5)
            real_fsync(fd)

        monkeypatch.setattr(bg.os, 'fsync', slow_fsync)
        log = bg.CsvLog(tmp_path / 'run.csv')
        start = bg.time.monotonic()
        for i in range(20):
            log.write([f'{i}.000'] + [''] * 9)
        assert bg.time.monotonic() - start < 0.5
        stalled.set()
        log.close()
        rows = list(csv.reader((tmp_path / 'run.csv').open()))
        assert len(rows) == 21 and rows[-1][0] == '19.000'


class TestConfigAndFlags:
    def test_load_config_reads_the_yaml_and_the_overrides(self, monkeypatch, tmp_path):
        import types

        package = tmp_path / 'share'
        (package / 'config').mkdir(parents=True)
        shipped = bg.Path(bg.__file__).resolve().parent.parent / 'config' / 'battery.yaml'
        (package / 'config' / 'battery.yaml').write_text(shipped.read_text())
        fake = types.ModuleType('ament_index_python.packages')
        fake.get_package_share_directory = lambda name: str(package)
        monkeypatch.setitem(bg.sys.modules, 'ament_index_python', types.ModuleType('ament_index'))
        monkeypatch.setitem(bg.sys.modules, 'ament_index_python.packages', fake)
        assert bg.load_config() == BatteryConfig()
        cfg = bg.load_config(warn_cell_volts=4.3)
        assert cfg.warn_cell_volts == 4.3 and cfg.floor_cell_volts == CFG.floor_cell_volts
        cfg = bg.load_config(floor_cell_volts=4.3)
        assert cfg.floor_cell_volts == 4.3 and cfg.warn_cell_volts == CFG.warn_cell_volts

    def test_the_two_bench_flags_and_no_shutdown_path(self):
        text = bg.Path(bg.__file__).read_text()
        assert "'--warn-cell-volts'" in text and "'--floor-cell-volts'" in text
        assert '--dry-run' not in text
        for gone in ('shutdown_sequence', 'cancel_shutdown', 'poweroff'):
            assert gone not in text, gone


def test_a_bench_run_logs_to_its_own_file():
    assert bg.csv_name('20261207_170000', False) == '20261207_170000_guard.csv'
    assert bg.csv_name('20261207_170000', True) == '20261207_170000_guard_bench.csv'
