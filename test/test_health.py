"""
Unit tests for scripts/health.py (`racecar health`).

Ported from upstream's test_health.py at v0.9.1. The power rows read the
Jetson's board power monitor and over-current counters in place of the Pi's
5 V input and throttle bits, the nvme rows leave out the mount and SMART
checks, and the link rows read the controller's ESP32 report.
"""

import json
import math

from conftest import completed, load_script
import pytest

health = load_script('health')


def _clock(step):
    t = [0.0]

    def clock():
        t[0] += step
        return t[0]

    return clock


def _rails(mv=5072, mw=6695):
    rails = {'VDD_IN': {'mv': mv, 'ma': 1320, 'mw': mw}}
    return {**rails, 'VDD_SOC': {'mv': mv, 'ma': 328, 'mw': 1664}}


def _cfg(**kw):
    from neoracer_ros2_driver.battery import BatteryConfig

    return BatteryConfig(**kw)


class TestPower:
    def test_samples_until_the_time_is_up(self):
        waits = []
        samples = health.sample_input_rail(
            1.0, read=_rails, clock=_clock(0.25), sleep=waits.append
        )
        assert samples == [(0.25, 5.072, 6.695), (0.5, 5.072, 6.695), (0.75, 5.072, 6.695)]
        assert waits == [health.sysinfo.INPUT_SAMPLE_SEC] * 3

    def test_one_failed_read_is_left_out(self):
        reads = iter([_rails(), {}, _rails(mv=5060, mw=6600)])
        samples = health.sample_input_rail(
            1.0, read=lambda: next(reads), clock=_clock(0.25), sleep=lambda s: None
        )
        assert samples == [(0.25, 5.072, 6.695), (0.75, 5.06, 6.6)]

    def test_stops_without_a_power_monitor(self):
        samples = health.sample_input_rail(1.0, read=dict, clock=_clock(0.1), sleep=lambda s: None)
        assert samples == []

    @pytest.mark.parametrize(
        'volts,status', [([5.07, 4.88], 'OK'), ([5.07, 4.8], 'WARN'), ([5.07, 4.7, 5.07], 'FAIL')]
    )
    def test_input_row(self, volts, status):
        row = health.input_row([(i * 0.05, v, 6.7) for i, v in enumerate(volts)], 30)
        assert row.status == status and row.name == 'input'

    def test_input_row_reports_the_share_under_the_minimum_and_the_power(self):
        samples = [(0, 5.07, 6.0), (0.1, 4.7, 9.0), (0.2, 4.7, 9.0), (0.3, 5.07, 6.0)]
        row = health.input_row(samples, 30)
        assert '50.0% under 4.75 V' in row.detail and 'min 4.700 V' in row.detail
        assert '7.5 W mean, 9.0 W peak (4 samples in 30 s)' in row.detail

    def test_no_samples_skips(self):
        row = health.input_row([], 30)
        assert row.status == 'SKIP' and 'VDD_IN' in row.detail

    @pytest.mark.parametrize(
        'before,after,status',
        [
            ({1: 0, 2: 0, 3: 0}, {1: 0, 2: 0, 3: 0}, 'OK'),
            ({1: 0, 2: 0, 3: 4}, {1: 0, 2: 0, 3: 4}, 'WARN'),
            ({1: 0, 2: 0, 3: 0}, {1: 0, 2: 0, 3: 4}, 'FAIL'),
            ({1: 0, 2: 0, 3: 4}, {1: 2, 2: 0, 3: 4}, 'FAIL'),
            (None, {1: 1}, 'FAIL'),
            (None, None, 'SKIP'),
        ],
    )
    def test_throttle_row(self, before, after, status):
        assert health.throttle_row(before, after).status == status

    def test_throttle_row_names_the_events(self):
        row = health.throttle_row({1: 0, 3: 4}, {1: 2, 3: 4})
        assert row.detail == 'during the run: oc1 2 events'
        row = health.throttle_row({3: 4}, {3: 4})
        earlier = 'earlier this boot: over-current throttling oc3 has occurred (4 events)'
        assert row.detail == earlier

    def test_battery_over_the_levels(self):
        row = health.battery_row([(12.4, math.nan), (12.3, math.nan)], _cfg())
        assert row.status == 'OK' and 'levels 11.10 V and 10.95 V (3S)' in row.detail
        assert row.detail.startswith('min 12.30 V, mean 12.35 V;')

    def test_battery_under_the_first_level_warns(self):
        assert health.battery_row([(12.4, math.nan), (11.05, math.nan)], _cfg()).status == 'WARN'

    def test_battery_under_the_floor_fails(self):
        assert health.battery_row([(12.4, math.nan), (10.9, math.nan)], _cfg()).status == 'FAIL'

    def test_battery_without_teleop_skips(self):
        assert health.battery_row([], _cfg()).status == 'SKIP'

    def test_battery_on_usb_power_warns(self):
        # On USB power alone the board reads about 1 V; the guard never warns there.
        row = health.battery_row([(1.02, math.nan), (1.01, math.nan)], _cfg())
        assert row.status == 'WARN' and 'not a 3S pack voltage' in row.detail

    def test_battery_current_shows_only_when_it_is_a_number(self):
        assert ' A' not in health.battery_row([(12.4, math.nan)], _cfg()).detail
        assert ', 2.50 A;' in health.battery_row([(12.4, 2.5), (12.3, 2.5)], _cfg()).detail

    def test_battery_cells_come_from_the_config(self):
        # 13.2 V reads as a 4S pack by voltage; the config says 3S, so the
        # reading is outside the 3S range and the row warns.
        row = health.battery_row([(13.2, math.nan)], _cfg())
        assert row.status == 'WARN' and 'not a 3S pack voltage' in row.detail

    def test_battery_cells_read_from_the_voltage_when_not_set(self):
        row = health.battery_row([(7.8, 2.5), (7.7, 2.6)], _cfg(cells=0))
        assert row.status == 'OK' and 'levels 7.40 V and 7.30 V (2S)' in row.detail
        row = health.battery_row([(1.0, 2.5)], _cfg(cells=0))
        assert row.detail.endswith('cell count unknown')

    def test_battery_config_reads_the_guards_levels(self):
        cfg = health.battery_config()
        assert (cfg.cells, cfg.warn_cell_volts, cfg.floor_cell_volts) == (3, 3.7, 3.65)


class TestBatteryFloor:
    def test_floor_is_the_guards(self, monkeypatch):
        from neoracer_ros2_driver import battery

        monkeypatch.setattr(
            battery, 'load_config', lambda: battery.BatteryConfig(floor_cell_volts=3.6)
        )
        assert health.battery_config().floor_cell_volts == 3.6


class TestNvme:
    def test_speed_test_writes_reads_and_removes(self, tmp_path):
        write, read = health.speed_test(tmp_path, size_mb=8, chunk_mb=4)
        assert write > 0 and read > 0
        assert not (tmp_path / health.SPEED_FILE).exists()

    def test_speed_row_flags_a_mismatch(self, tmp_path):
        def bad(_folder):
            raise ValueError('read back differs at 4 MB')

        row = health.speed_row(tmp_path, bad)
        assert row.status == 'FAIL' and 'differs' in row.detail

    def test_slow_drive_warns(self, tmp_path):
        assert health.speed_row(tmp_path, lambda f: (40.0, 400.0)).status == 'WARN'
        assert health.speed_row(tmp_path, lambda f: (370.0, 410.0)).status == 'OK'

    def test_speed_skips_without_the_data_root(self):
        assert health.speed_row(None, lambda f: (1.0, 1.0)).status == 'SKIP'

    def test_kernel_log_clean(self):
        log = (
            'tegra194-pcie 14160000.pcie: Phy link never came up\n'
            'nvme nvme0: 8/0/0 default/read/poll queues\n'
            'usb 1-2.2: new high-speed USB device number 5 using tegra-xusb\n'
            'tegra tachometer overflow\n'
            'nvme nvme0: Shutdown timeout set to 8 seconds\n'
        )
        assert health.kernel_row(log).status == 'OK'

    def test_kernel_log_drops_the_boot_notice_before_counting(self):
        log = 'nvme nvme0: Shutdown timeout set to 8 seconds\n'
        log += 'nvme nvme0: resetting controller\n'
        row = health.kernel_row(log)
        assert row.status == 'FAIL' and row.detail.startswith('1 NVMe, 0 PCIe, 0 USB')
        assert 'resetting controller' in row.detail

    @pytest.mark.parametrize(
        'line',
        [
            'nvme nvme0: I/O tag 965 (83c5) QID 1 timeout, completion polled',
            'nvme nvme0: resetting controller',
            'pcieport 0005:00:00.0: AER: Corrected error received: 0005:01:00.0',
            'pcieport 0005:00:00.0: PCIe Bus Error: severity=Corrected',
            'usb 1-2.2: device descriptor read/64, error -71',
            'hub 1-2.2:1.0: hub_ext_port_status failed (err = -71)',
        ],
    )
    def test_kernel_log_errors_fail(self, line):
        row = health.kernel_row(f'boot\n{line}\n')
        assert row.status == 'FAIL' and line in row.detail

    def test_kernel_log_counts_each_kind(self):
        log = 'nvme nvme0: resetting controller\n'
        log += 'usb 1-2: device not accepting address 5, error -71\n'
        assert health.kernel_row(log).detail.startswith('1 NVMe, 0 PCIe, 1 USB error line(s)')

    def test_no_drive_fails_alone(self, monkeypatch, tmp_path):
        monkeypatch.setattr(health.sysinfo, 'NVME_SYS', tmp_path / 'absent')
        checks, extra = health.run_nvme()
        assert [c.status for c in checks] == ['FAIL'] and extra == {}

    def _drive(self, monkeypatch, tmp_path, temp):
        from neoracer_ros2_driver import data_root

        (tmp_path / 'model').write_text('NVMe drive\n')
        monkeypatch.setattr(health.sysinfo, 'NVME_SYS', tmp_path)
        monkeypatch.setattr(health.sysinfo, 'read_nvme_temp', lambda: temp)
        monkeypatch.setattr(data_root, 'current', lambda: (tmp_path, ''))
        disk = {'total': 115, 'used': 25, 'free': 84, 'percent_used': 22}
        monkeypatch.setattr(health.sysinfo, 'read_disk', lambda path: disk)
        run = lambda argv, **kw: completed(returncode=0, stdout='')  # noqa: E731
        checks, _ = health.run_nvme(run=run, test=lambda f: (400.0, 400.0))
        return checks

    def test_the_cars_drive_has_no_temperature_row(self, monkeypatch, tmp_path):
        # The car's kernel exposes no hwmon entry for the drive.
        checks = self._drive(monkeypatch, tmp_path, None)
        assert [c.name for c in checks] == ['drive', 'speed', 'free space', 'kernel log']
        rows = {c.name: c for c in checks}
        assert rows['drive'].detail == 'NVMe drive'
        assert rows['free space'].detail == '84G free of 115G (22% used)'
        assert all(c.status == 'OK' for c in checks)

    def test_temperature_row_with_the_hwmon_entry(self, monkeypatch, tmp_path):
        rows = {c.name: c for c in self._drive(monkeypatch, tmp_path, 72.0)}
        assert (rows['temperature'].status, rows['temperature'].detail) == ('WARN', '72 C')

    def test_missing_data_root_fails(self, monkeypatch, tmp_path):
        from neoracer_ros2_driver import data_root

        (tmp_path / 'model').write_text('NVMe drive\n')
        monkeypatch.setattr(health.sysinfo, 'NVME_SYS', tmp_path)
        monkeypatch.setattr(health.sysinfo, 'read_nvme_temp', lambda: None)
        monkeypatch.setattr(data_root, 'current', lambda: (tmp_path / 'gone', ''))
        run = lambda argv, **kw: completed(returncode=1, stdout='')  # noqa: E731
        rows = {c.name: c for c in health.run_nvme(run=run, test=lambda f: (1.0, 1.0))[0]}
        assert rows['speed'].status == 'SKIP' and rows['free space'].status == 'FAIL'
        assert rows['kernel log'].status == 'SKIP'


class TestReport:
    def _checks(self):
        return [
            health.Check('power', 'input', 'OK', 'min 5.062 V'),
            health.Check('nvme', 'kernel log', 'FAIL', 'nvme nvme0: timeout'),
        ]

    def test_writes_three_files(self, tmp_path):
        extra = {
            'input_samples': [(0.0, 5.07, 6.695), (0.05, 5.062, 6.8)],
            'rails': {'VDD_IN': {'mv': 5072, 'ma': 1320, 'mw': 6695}},
        }
        health.write_report(tmp_path / 'r', '2026-12-07 16:28:50', 'car1', self._checks(), extra)
        report = json.loads((tmp_path / 'r' / 'report.json').read_text())
        assert report['result'] == 'FAIL' and report['car'] == 'car1'
        assert report['rails'] == {'VDD_IN': {'mv': 5072, 'ma': 1320, 'mw': 6695}}
        assert report['checks'][1]['name'] == 'kernel log'
        md = (tmp_path / 'r' / 'report.md').read_text()
        assert '## Power' in md and '## Data drive' in md
        assert '| kernel log | FAIL | nvme nvme0: timeout |' in md
        csv = (tmp_path / 'r' / 'samples.csv').read_text().splitlines()
        assert csv == ['time_s,input_v,input_w', '0.0000,5.070,6.695', '0.0500,5.062,6.800']

    def test_last_report_with_a_key(self, tmp_path):
        for name, reports in (('20261206_100000', [{'rate_hz': 200.0}]), ('20261207_100000', [])):
            (tmp_path / name).mkdir()
            (tmp_path / name / 'report.json').write_text(json.dumps({'link_reports': reports}))
        (tmp_path / 'battery').mkdir()
        found = health.last_report(tmp_path, 'link_reports')
        assert found == {'link_reports': [{'rate_hz': 200.0}]}

    def test_render_groups_by_step(self):
        lines = health.render_lines(self._checks())
        assert lines[1] == 'POWER' and lines[4] == 'NVME'

    def test_link_title(self):
        checks = [health.Check('link', 'frame rate', 'OK', '')]
        assert '## ESP32 link' in health.report_markdown('t', 'car1', checks, 'OK')

    def test_titles_cover_every_step(self):
        assert tuple(health.TITLES) == health.STEPS

    def test_no_events_table_without_events(self):
        md = health.report_markdown('t', 'car1', self._checks(), 'FAIL')
        assert '## Events' not in md

    def test_shake_and_poke_rows_render_last(self):
        checks = self._checks() + [
            health.Check('poke', 'battery', 'OK', 'min 5.070 V, no events'),
            health.Check('shake', 'deck taps', 'OK', 'min 5.070 V, no events'),
        ]
        lines = health.render_lines(checks)
        assert [ln for ln in lines if ln.isupper()] == ['POWER', 'NVME', 'SHAKE', 'POKE']
        md = health.report_markdown('t', 'car1', checks, 'FAIL')
        assert md.index('## Shake test') < md.index('## Poke test')


class TestLink:
    def _report(self, **kw):
        base = {'rate_hz': 200.0, 'gap_ms': 5.0, 'frames': 1000, 'parse_failures': 0}
        return {**base, 'unknown_lines': 0, 'reconnects': 0, 'longest_gap_ms': 12.0, **kw}

    def test_clean_link_passes(self):
        rows = health.link_rows([self._report(), self._report(frames=1200)])
        assert all(c.status == 'OK' for c in rows)
        assert rows[0].detail.startswith('mean 200.0 Hz')
        assert rows[-1].detail == (
            '1200 frames, 0 parse failures, 0 unknown lines, 0 reconnects, longest gap 12.0 ms'
        )

    def test_counts_are_new_during_the_sample(self):
        rows = {
            c.name: c
            for c in health.link_rows(
                [
                    self._report(unknown_lines=5, parse_failures=1),
                    self._report(unknown_lines=7, parse_failures=1),
                ]
            )
        }
        assert (rows['unknown lines'].status, rows['unknown lines'].detail) == ('WARN', '2')
        assert rows['parse failures'].status == 'OK'

    def test_faults(self):
        rows = {
            c.name: c
            for c in health.link_rows(
                [
                    self._report(),
                    self._report(gap_ms=80.0, parse_failures=1, reconnects=1, rate_hz=150.0),
                ]
            )
        }
        assert rows['longest gap'].status == 'FAIL'
        assert rows['parse failures'].status == 'FAIL'
        assert rows['reconnects'].status == 'FAIL'
        assert rows['frame rate'].status == 'WARN'

    def test_the_cars_gaps_pass(self):
        # A healthy car measured longest host-clock gaps of 10 to 40 ms.
        rows = {c.name: c for c in health.link_rows([self._report(), self._report(gap_ms=40.0)])}
        assert (rows['longest gap'].status, rows['longest gap'].detail) == ('OK', '40.0 ms')

    def test_no_reports(self):
        rows = health.link_rows([])
        assert [(c.name, c.status) for c in rows] == [('esp32 link', 'FAIL')]

    def test_all_runs_link(self):
        assert health.DEFAULT_STEPS == ('power', 'link', 'nvme')

    def test_shake_and_poke_run_only_when_named(self):
        assert health.STEPS == ('power', 'link', 'nvme', 'shake', 'poke')
        assert health.DEFAULT_STEPS == health.STEPS[:3]
