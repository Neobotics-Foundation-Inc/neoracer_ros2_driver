"""
neoracer_ros2_driver/readiness.py and scripts/neoracer_check.py: the parked checks.

Ported from upstream's test_readiness.py at v0.9.3 with the NeoRacer's rows:
the board's IMU and odometry topics, the LakiBeam's 30 Hz scan and its 270
degree live window, the ESP32 link rate from the controller's report, the
counted camera stream and no depth row.
"""

import json
import math
from pathlib import Path

from conftest import load_script
import pytest
from neoracer_ros2_driver import readiness as rd

ROOT = Path(__file__).resolve().parent.parent
G = rd.GRAVITY


def still(n=200, gyro=(0.0, 0.0, 0.0), accel=(0.0, 0.0, G)):
    return [[*accel, *gyro] for _ in range(n)]


class TestRows:
    def test_imu_still_passes(self):
        rows = rd.imu_rows(still())
        assert [r.status for r in rows] == [rd.OK, rd.OK] and rows[0].repair == ''

    def test_gyro_bias_case(self):
        # A parked bias of 1.59 deg/s on z warns; above the odometry's 2 deg/s
        # stopped gate it fails.
        rows = rd.imu_rows(still(gyro=(0.0, 0.0, math.radians(-1.59))))
        assert rows[0].status == rd.WARN and rows[0].repair == rd.STILL
        assert rd.imu_rows(still(gyro=(0.0, 0.0, 0.05)))[0].status == rd.FAIL
        assert rows[0].link == 'handbook/health'

    def test_gravity(self):
        assert rd.imu_rows(still(accel=(0, 0, G * 1.04)))[1].status == rd.WARN
        assert rd.imu_rows(still(accel=(0, 0, G * 1.06)))[1].status == rd.FAIL
        assert rd.imu_rows([])[0].status == rd.FAIL

    def test_gravity_as_the_board_reports_it(self):
        # The test car at rest on 2026-12-22: x -0.54, y 0.00, z 9.97 m/s^2,
        # a magnitude 1.8 % over g, which warns under upstream's 1 % and 3 %.
        row = rd.imu_rows(still(accel=(-0.54, 0.0, 9.97)))[1]
        assert row.status == rd.OK and row.detail == '9.985 m/s^2 (+1.8%)'

    def test_odometry(self):
        assert rd.odom_rows([[0, 0, 0], [0.005, 0, 0.001]])[0].status == rd.OK
        assert rd.odom_rows([[0, 0, 0], [0.03, 0, 0]])[0].status == rd.WARN
        assert rd.odom_rows([[0, 0, 0], [0, 0, math.radians(5)]])[0].status == rd.FAIL
        assert rd.odom_rows([])[0].status == rd.FAIL

    def test_lidar(self):
        # 90 scans in 3 s is the LakiBeam's 30 Hz; 60 is 20 Hz, under the 80 % mark.
        assert rd.lidar_rows([(900, 1440)] * 90, 3.0)[0].status == rd.OK
        assert rd.lidar_rows([(200, 1440)] * 90, 3.0)[0].status == rd.FAIL
        assert rd.lidar_rows([(900, 1440)] * 60, 3.0)[0].status == rd.WARN
        assert rd.lidar_rows([(900, 1440)] * 40, 3.0)[0].status == rd.FAIL
        assert rd.lidar_rows([], 3.0)[0].status == rd.FAIL

    def test_lidar_share_counts_the_live_window(self):
        # The rear 360 rays never return, so a full live window is 100 % valid
        # and half of it is 50 %, which is OK; counted over every ray it would warn.
        assert rd.lidar_rows([(1080, 1440)] * 90, 3.0)[0].detail == '30.0 Hz, 100% valid'
        half = rd.lidar_rows([(540, 1440)] * 90, 3.0)[0]
        assert half.status == rd.OK and half.detail.endswith('50% valid')
        # A scan with fewer rays than the window counts against its own total.
        assert rd.lidar_rows([(360, 360)] * 90, 3.0)[0].detail.endswith('100% valid')

    def test_lidar_thresholds_follow_the_stream_shares(self):
        assert rd.SCAN_LIVE_RAYS == 1080 and rd.SCAN_HZ_NOMINAL == 30.0
        assert rd.SCAN_HZ_OK == rd.SCAN_HZ_NOMINAL * rd.RATE_OK
        assert rd.SCAN_HZ_FAIL == rd.SCAN_HZ_NOMINAL * rd.RATE_FAIL

    def test_rate_teleop_battery(self):
        assert rd.rate_row('ESP32 link rate', 199.0, 200.0).status == rd.OK
        assert rd.rate_row('ESP32 link rate', 120.0, 200.0).status == rd.WARN
        assert rd.rate_row('ESP32 link rate', None, 200.0).status == rd.FAIL
        assert rd.teleop_row(False).status == rd.FAIL
        ok = {'volts': 12.0, 'state': 'ok', 'estimate': {'level': 'ok', 'soc': 80}}
        assert rd.battery_row(ok).detail == '12.00 V, 80%'
        assert rd.battery_row({**ok, 'estimate': {'level': 'warn'}}).status == rd.WARN
        assert rd.battery_row({**ok, 'estimate': {'level': 'floor'}}).status == rd.FAIL
        assert rd.battery_row(None).status == rd.WARN

    def test_battery_reads_the_8080_summary(self):
        # The 8080 page marks an old reading with state 'stale', and the guard's
        # estimate is None until it has one.
        stale = {'volts': 12.0, 'state': 'stale', 'estimate': None}
        assert rd.battery_row(stale).status == rd.WARN
        assert rd.battery_row(stale).detail == 'no reading'
        fresh = rd.battery_row({'volts': 12.3, 'state': 'ok', 'estimate': None})
        assert fresh.status == rd.OK and fresh.detail == '12.30 V'
        # With no estimate from the guard, the page's own state grades the pack.
        low = rd.battery_row({'volts': 11.0, 'state': 'low', 'estimate': None})
        assert low.status == rd.WARN
        empty = rd.battery_row({'volts': 10.6, 'state': 'charge', 'estimate': None})
        assert empty.status == rd.FAIL

    def test_calibration(self):
        steps = [('lidar', 'calibrated', False), ('dynamics', 'default', True)]
        assert rd.calibration_rows(steps, {})[0].status == rd.OK
        assert rd.calibration_rows([('lidar', 'default', False)], {})[0].status == rd.FAIL
        failed = rd.calibration_rows(steps, {'lidar': {'result': 'FAIL'}})[0]
        assert failed.status == rd.WARN and 'lidar' in failed.detail

    def test_health(self):
        power = {'group': 'power', 'name': 'input', 'status': 'OK', 'detail': ''}
        link = {'group': 'link', 'name': 'gaps', 'status': 'FAIL', 'detail': '80 ms'}
        report = {'checks': [power, link]}
        rows = rd.health_rows(report, ['power', 'link', 'nvme'])
        assert [r.status for r in rows] == [rd.OK, rd.FAIL, rd.FAIL]
        assert rows[1].detail == 'gaps 80 ms' and rows[2].detail == 'not run'

    def test_worst(self):
        assert rd.worst([]) == rd.OK
        assert rd.worst([rd.row('a', rd.WARN, ''), rd.row('b', rd.OK, '')]) == rd.WARN


@pytest.fixture
def rc():
    return load_script('neoracer_check')


def test_group_of(rc):
    assert rc.group_of('gyro at rest') == 'imu'
    assert rc.group_of('ESP32 link rate') == 'rates'
    assert rc.group_of('camera color rate') == 'rates'
    assert rc.group_of('health nvme') == 'nvme'
    assert rc.group_of('lidar') == 'lidar'


def test_save_keeps_other_checks(rc, tmp_path, monkeypatch):
    from neoracer_ros2_driver import data_root

    monkeypatch.setattr(data_root, 'data_dir', lambda sub=None: tmp_path)
    monkeypatch.setattr(rc, 'teleop_started', lambda: 'now')
    monkeypatch.setattr(rc, 'calibration_mtime', lambda: 1.0)
    rc.save(
        [rd.row('lidar', rd.OK, 'fine'), rd.row('teleop', rd.FAIL, 'off')], ['lidar', 'teleop']
    )
    rc.save([rd.row('lidar', rd.WARN, 'slow')], ['lidar'])
    data = json.loads((tmp_path / rc.LAST_FILE).read_text())
    assert {(r['group'], r['status']) for r in data['rows']} == {
        ('teleop', 'FAIL'),
        ('lidar', 'WARN'),
    }
    assert data['result'] == rd.FAIL


def test_rates_from_diagnostics(rc):
    sample = rc.Sample()
    sample.seconds = 3.0
    sample.diag = {rc.LINK_STATUS_NAME: 200.0}
    sample.counts = {'/camera/color': 177}
    rows = {r.name: r for r in rc.sampled_rows(['rates'], sample)}
    assert rows['ESP32 link rate'].status == rd.OK
    assert rows['camera color rate'].status == rd.OK
    assert rows['camera color rate'].detail == '59 Hz of 60'
    # The USB camera has no depth stream.
    assert set(rows) == {'ESP32 link rate', 'camera color rate'}


def test_rates_without_the_report_or_the_camera(rc):
    # The link rate comes from the controller's report alone; no report is a
    # FAIL. A camera that sends nothing warns, as it may be switched off.
    sample = rc.Sample()
    sample.seconds = 3.0
    rows = {r.name: r for r in rc.sampled_rows(['rates'], sample)}
    assert rows['ESP32 link rate'].status == rd.FAIL
    assert rows['ESP32 link rate'].detail == 'no data'
    assert rows['camera color rate'].status == rd.WARN
    assert rows['camera color rate'].repair == 'Turn the camera on in 8080 Features'


def test_sampled_topics_are_the_neoracers(rc):
    text = (ROOT / 'scripts' / 'neoracer_check.py').read_text()
    for topic in (
        "'/imu/fused'",
        "'/odom/integrated'",
        "'/scan'",
        "'/diagnostics'",
        "'/camera/color'",
    ):
        assert topic in text, topic
    for gone in ('/imu/lsm9ds1', "'/odom'", 'camera: depth', 'camera: color', 'PIT'):
        assert gone not in text, gone
    assert rc.DIAG_RATES == {rc.LINK_STATUS_NAME: ('ESP32 link rate', 200.0)}
    assert rc.COUNTED_RATES == {'/camera/color': ('camera color rate', 60.0)}


def test_main_exit_codes(rc, monkeypatch, capsys):
    monkeypatch.setattr(rc, 'save', lambda rows, names: None)
    monkeypatch.setattr(rc, 'run', lambda names, seconds: [rd.row('teleop', rd.OK, 'running')])
    assert rc.main(['teleop']) == 0
    monkeypatch.setattr(
        rc, 'run', lambda names, seconds: [rd.row('teleop', rd.FAIL, 'off', 'Start it')]
    )
    assert rc.main([]) == 1
    out = capsys.readouterr().out
    assert '[FAIL]  teleop  off' in out and 'Start it' in out
    with pytest.raises(SystemExit):
        rc.main(['nope'])


class TestPage:
    @pytest.fixture
    def pa(self):
        return load_script('profile_app')

    def test_argv(self, pa):
        assert pa.checks_argv([], True, '')[-1] == '--all'
        assert pa.checks_argv([], True, '')[-2].endswith('neoracer_check.py')
        assert pa.checks_argv(['imu', 'lidar'], False, '')[-2:] == ['imu', 'lidar']
        assert pa.checks_argv([], False, 'shake')[-1] == 'shake'
        with pytest.raises(ValueError):
            pa.checks_argv(['nope'], False, '')
        with pytest.raises(ValueError):
            pa.checks_argv([], False, 'reboot')

    def test_view(self, pa):
        view = pa.checks_view()
        assert view['guided'] == ['shake', 'poke'] and 'imu' in view['parked']
        assert view['health'] == ['power', 'link', 'nvme']


def test_racecar_check_dispatches():
    tool = (ROOT / 'scripts' / 'racecar-tool.sh').read_text()
    assert 'python3 "$pkg_dir/scripts/neoracer_check.py" "$@"' in tool
    assert 'racecar_check.py' not in tool


class TestGate:
    @pytest.fixture
    def last(self, rc, monkeypatch):
        monkeypatch.setattr(rc, 'boot_id', lambda: 'boot')
        monkeypatch.setattr(rc, 'teleop_started', lambda: 'start')
        monkeypatch.setattr(rc, 'calibration_mtime', lambda: 10.0)
        rows = [{'group': g, 'status': 'OK'} for g in rc.PARKED]
        return {'boot_id': 'boot', 'teleop_started': 'start', 'calibration_mtime': 10.0,
                'rows': rows, 'time': 't'}  # fmt: skip

    def test_pass_and_warn(self, rc, last):
        assert rc.gate(last)['passed']
        last['rows'][0]['status'] = 'WARN'
        assert rc.gate(last)['passed']

    def test_reasons(self, rc, last, monkeypatch):
        assert rc.gate({})['reason'] == 'The checks have not run.'
        assert 'Not every' in rc.gate({**last, 'rows': last['rows'][1:]})['reason']
        failed = [{**r, 'status': 'FAIL'} if i == 0 else r for i, r in enumerate(last['rows'])]
        assert rc.gate({**last, 'rows': failed})['reason'] == 'A check failed.'
        assert 'restarted' in rc.gate({**last, 'boot_id': 'old'})['reason']
        assert 'Teleop' in rc.gate({**last, 'teleop_started': 'old'})['reason']
        monkeypatch.setattr(rc, 'calibration_mtime', lambda: 11.0)
        assert 'calibration' in rc.gate(last)['reason']

    def test_health_rows_do_not_block(self, rc, last):
        last['rows'].append({'group': 'power', 'status': 'FAIL'})
        assert rc.gate(last)['passed']
