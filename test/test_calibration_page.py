"""
Calibration page support: ranges, progress events, --verify, the page.

The expected ranges and the refusal before a write, the progress events,
calibrate --verify, and the page's view and commands.

Ported from upstream's test_calibration_page.py at v0.9.3 with the NeoRacer's
steps (lidar, odom, steering, dynamics) and ranges; no IMU, magnetometer or
camera cases.
"""

import json
from pathlib import Path
import subprocess

from conftest import load_script
import pytest
import yaml

# calibrate.py and calibrate_common.py import rclpy, so these run on the car
# (off car the module is skipped; a stand-in ROS plugin runs them there).
pytest.importorskip('rclpy')

ROOT = Path(__file__).resolve().parent.parent


@pytest.fixture
def ex():
    return load_script('expected')


@pytest.fixture
def pg():
    return load_script('progress')


class TestExpected:
    def test_every_range_is_ordered(self, ex):
        for key, rule in ex.ranges().items():
            fail, warn = rule['fail'], rule.get('warn')
            assert fail[0] < fail[1], key
            if warn:
                assert fail[0] <= warn[0] < warn[1] <= fail[1], key

    def test_rate(self, ex):
        assert ex.rate('laser_yaw_deg', 0.4)['verdict'] == ex.OK
        assert ex.rate('laser_yaw_deg', 7.0)['verdict'] == ex.FAIL
        assert ex.rate('odometry.speed_scale', [1.0, 1.0, 1.2])['verdict'] == ex.FAIL
        assert ex.rate('no_such_key', 1.0) is None

    def test_require_refuses_a_fail(self, ex):
        assert ex.require({'laser_yaw_deg': 0.1})[0]['verdict'] == ex.OK
        with pytest.raises(ex.NotSaved, match='laser_yaw_deg 90'):
            ex.require({'laser_yaw_deg': 90})

    def test_values_a_sound_calibration_writes_pass(self, ex):
        # Values of the kind the NeoRacer's tools write; the test car's measured
        # set replaces them once its calibration runs exist.
        values = {
            'laser_yaw_deg': 0.4,
            'odometry.speed_scale': 0.97,
            'odometry.yaw_rate_scale': 1.01,
            'trim_deg': -1.25,
            'previous_trim_deg': -1.0,
        }
        assert all(r['verdict'] != ex.FAIL for r in ex.verdicts(values))

    def test_the_keys_are_the_ones_the_tools_write(self, ex):
        assert set(ex.ranges()) == {
            'laser_yaw_deg',
            'odometry.speed_scale',
            'odometry.yaw_rate_scale',
            'trim_deg',
        }
        # No warn band and no spread until test-car runs exist, so nothing warns.
        assert all(set(rule) == {'fail'} for rule in ex.ranges().values())
        assert ex.rate('laser_yaw_deg', 4.9)['verdict'] == ex.OK

    def test_the_trim_range_is_the_boards(self, ex):
        from neoracer_ros2_driver import controller_lib

        st = load_script('calibrate_steering')
        assert tuple(ex.ranges()['trim_deg']['fail']) == controller_lib.TRIM_RANGE_DEFAULT
        assert ex.ranges()['trim_deg']['fail'] == [-st.TRIM_LIMIT_DEG, st.TRIM_LIMIT_DEG]


def test_a_value_outside_its_range_is_not_written(car_profile_dir):
    cc = load_script('calibrate_common')
    ex = load_script('expected')
    (car_profile_dir / 'params').mkdir(parents=True)
    frames = car_profile_dir / 'params' / 'frames.yaml'
    with pytest.raises(ex.NotSaved, match='laser_yaw_deg 12.0'):
        cc.update_local_values('frames', {'laser_yaw_deg': 12.0}, 'test')
    assert not frames.exists()
    cc.update_local_values('frames', {'laser_yaw_deg': 0.5}, 'test')
    assert 'laser_yaw_deg: 0.5' in frames.read_text()


class TestProgress:
    def test_off_without_the_file(self, pg, monkeypatch, tmp_path):
        monkeypatch.delenv(pg.PROGRESS_FILE, raising=False)
        pg.emit('stage', index=0)
        assert not pg.enabled()

    def test_lines(self, pg, monkeypatch, tmp_path):
        path = tmp_path / 'p.jsonl'
        monkeypatch.setenv(pg.PROGRESS_FILE, str(path))
        pg.emit('stage', index=1, total=6)
        pg.plot('t', [{'name': 'a', 'points': [[i, i] for i in range(1000)]}], x='x', y='y')
        events = [json.loads(line) for line in path.read_text().splitlines()]
        assert events[0]['kind'] == 'stage' and events[0]['total'] == 6
        points = events[1]['series'][0]['points']
        assert len(points) == pg.MAX_POINTS and points[-1] == [999, 999]

    def test_spread(self, pg):
        assert pg.spread([[1.0, 0.0], [3.0, 0.0]]) == pytest.approx([1.41421356, 0.0])
        assert pg.spread([[1.0, 2.0]]) == [0.0, 0.0]


def test_still_reading_skips_images():
    cc = load_script('calibrate_common')
    assert len(cc.still_reading([[0.0] * 6, [1.0] * 6])) == 6
    assert cc.still_reading([[[0.0] * 10] * 10]) == []
    assert cc.still_reading([]) == []


def test_the_teleop_restart_needs_no_password(monkeypatch):
    cal = load_script('calibrate')
    ran = []

    def run(cmd, **kw):
        ran.append(cmd)
        return subprocess.CompletedProcess(cmd, 0)

    monkeypatch.setattr(cal.subprocess, 'run', run)
    monkeypatch.setattr(cal.time, 'sleep', lambda s: None)
    monkeypatch.setattr(cal, 'teleop_active', lambda: True)
    assert cal.restart_teleop() is True
    assert ran == [['sudo', '-n', 'systemctl', 'restart', 'neoracer-teleop.service']]
    # A unit that does not come back within the wait is reported.
    clock = iter([0.0, 0.0, 100.0])
    monkeypatch.setattr(cal.time, 'monotonic', lambda: next(clock))
    monkeypatch.setattr(cal, 'teleop_active', lambda: False)
    assert cal.restart_teleop() is False


def test_a_failed_restart_is_reported(monkeypatch, capsys):
    # sudo -n ends with an error when the drop-in does not allow the restart.
    cal = load_script('calibrate')

    def run(cmd, **kw):
        return subprocess.CompletedProcess(cmd, 1)

    monkeypatch.setattr(cal.subprocess, 'run', run)
    monkeypatch.setattr(cal, 'teleop_active', lambda: pytest.fail('waited after a failed restart'))
    assert cal.restart_teleop() is False
    assert 'racecar service restart teleop' in capsys.readouterr().out


class TestVerify:
    @pytest.fixture
    def cal(self, car_profile_dir, monkeypatch):
        cal = load_script('calibrate')
        (car_profile_dir / 'params').mkdir(parents=True)
        (car_profile_dir / 'car.yaml').write_text('name: car\n')
        monkeypatch.setattr(cal, 'restart_teleop', lambda: True)
        return cal

    def fake_tool(self, cal, monkeypatch, write, verdict, name='frames'):
        def run(argv, **kw):
            if '--check' in argv:
                report = Path(argv[argv.index('--report') + 1])
                report.write_text(json.dumps({'overall': verdict, 'criteria': []}))
            elif write is not None:
                cal.car_profile.param_path(name).write_text(write)
            return subprocess.CompletedProcess(argv, 0)

        monkeypatch.setattr(cal.subprocess, 'run', run)

    def step(self, cal, key='lidar'):
        return next(s for s in cal.STEPS if s.key == key)

    def state(self, car_profile_dir, key='lidar'):
        return yaml.safe_load((car_profile_dir / 'car.yaml').read_text())['calibration'][key]

    def test_pass_keeps_the_new_values(self, cal, car_profile_dir, monkeypatch):
        self.fake_tool(cal, monkeypatch, 'laser_yaw_deg: 0.4\n', 'PASS')
        assert cal.verify_step(self.step(cal)) == 0
        assert '0.4' in cal.car_profile.param_path('frames').read_text()
        assert self.state(car_profile_dir)['result'] == 'PASS'

    def test_failed_check_restores_the_old_file(self, cal, car_profile_dir, monkeypatch):
        cal.car_profile.param_path('frames').write_text('laser_yaw_deg: 0.2\n')
        self.fake_tool(cal, monkeypatch, 'laser_yaw_deg: 1.1\n', 'FAIL')
        assert cal.verify_step(self.step(cal)) == 1
        assert '0.2' in cal.car_profile.param_path('frames').read_text()
        assert self.state(car_profile_dir)['result'] == 'FAIL'

    def test_nothing_written_fails(self, cal, car_profile_dir, monkeypatch):
        self.fake_tool(cal, monkeypatch, None, 'PASS')
        assert cal.verify_step(self.step(cal)) == 1
        assert self.state(car_profile_dir)['detail'] == 'nothing was written'

    def test_steering_restores_its_table_too(self, cal):
        assert cal.EXTRA_FILES['steering'] == ('steering_table', 'controller')

    def test_a_failed_steering_check_names_the_board_trim(
        self, cal, car_profile_dir, monkeypatch, capsys
    ):
        # The trim lives on the drive board: the profile copy comes back, the
        # board keeps what the step wrote, and the line says how to set it back.
        copy = cal.car_profile.param_path('steering')
        copy.write_text('trim_deg: -1.0\n')
        written = 'trim_deg: -1.75\nprevious_trim_deg: -1.0\n'
        self.fake_tool(cal, monkeypatch, written, 'FAIL', 'steering')
        assert cal.verify_step(self.step(cal, 'steering')) == 1
        assert copy.read_text() == 'trim_deg: -1.0\n'
        out = capsys.readouterr().out
        assert 'The previous values are back.' in out
        assert 'ros2 param set /controller_node board.steering_trim_deg -1.00' in out

    def test_the_board_trim_note(self, cal):
        steering = self.step(cal, 'steering')
        new = b'trim_deg: -1.75\nprevious_trim_deg: -1.0\n'
        assert cal.board_trim_note(steering, b'trim_deg: 0.5\n', new).endswith(
            'board.steering_trim_deg 0.50'
        )
        # No copy before the step: the copy it wrote names the board's earlier trim.
        assert cal.board_trim_note(steering, None, new).endswith('board.steering_trim_deg -1.00')
        assert 'no copy to set back' in cal.board_trim_note(steering, None, b'trim_deg: -1.75\n')
        # An unchanged copy: the step did not write the board.
        assert cal.board_trim_note(steering, b'trim_deg: 0.5\n', b'trim_deg: 0.5\n') == ''
        assert cal.board_trim_note(self.step(cal), b'laser_yaw_deg: 0.1\n', b'x: 1\n') == ''

    def test_verify_takes_exactly_one_step(self, cal, monkeypatch, capsys):
        monkeypatch.setattr(cal, 'teleop_active', lambda: True)
        assert cal.main(['--verify']) == 2
        assert cal.main(['check', 'lidar', '--verify']) == 2
        assert '--verify takes exactly one step.' in capsys.readouterr().err
        called = []
        monkeypatch.setattr(cal, 'verify_step', lambda step: called.append(step.key) or 0)
        assert cal.main(['lidar', '--verify']) == 0 and called == ['lidar']

    def test_verify_of_a_missing_tool_runs_nothing(self, cal, tmp_path, monkeypatch, capsys):
        monkeypatch.setattr(cal, 'HERE', tmp_path)  # no tools here
        monkeypatch.setattr(cal.subprocess, 'run', lambda *a, **k: pytest.fail('a tool ran'))
        assert cal.verify_step(self.step(cal)) == 1
        out = capsys.readouterr().out
        assert 'calibrate_lidar.py is not in this driver yet; nothing to run.' in out


class TestPage:
    @pytest.fixture
    def pa(self):
        return load_script('profile_app')

    def test_tile_state(self, pa):
        assert pa.tile_state('default', 'x', None) == 'open'
        assert pa.tile_state('calibrated', '2026-11-20 10:00', None) == 'unchecked'
        old = {'result': 'PASS', 'time': '2026-11-19 10:00'}
        assert pa.tile_state('calibrated', '2026-11-20 10:00', old) == 'unchecked'
        new = {'result': 'PASS', 'time': '2026-11-20 10:05'}
        assert pa.tile_state('calibrated', '2026-11-20 10:00', new) == 'valid'
        assert (
            pa.tile_state('calibrated', '2026-11-20 10:00', {**new, 'result': 'FAIL'}) == 'failed'
        )

    def test_argv(self, pa):
        assert pa.calibration_argv('odom', 'calibrate')[-2:] == ['odom', '--verify']
        assert pa.calibration_argv('lidar', 'check')[-2:] == ['check', 'lidar']
        with pytest.raises(ValueError):
            pa.calibration_argv('dynamics', 'check')
        with pytest.raises(ValueError):
            pa.calibration_argv('nope', 'calibrate')

    def test_read_progress(self, pa, tmp_path):
        path = tmp_path / 'p.jsonl'
        path.write_text('{"kind": "stage"}\nnot json\n{"kind": "plot"}\n')
        got = pa.read_progress(0, path)
        assert [e['kind'] for e in got['events']] == ['stage', 'plot'] and got['next'] == 3
        assert pa.read_progress(2, path)['events'] == [{'kind': 'plot'}]
        assert pa.read_progress(0, tmp_path / 'none')['next'] == 0

    def test_view_reads_the_profile(self, pa, car_profile_dir):
        # The tiles follow car.yaml and the profile's files, as racecar calibrate
        # status does: open, then unchecked once a value is written, then valid
        # once a check after that write passed.
        assert all(s['state'] == 'open' for s in pa.calibration_view()['steps'])
        (car_profile_dir / 'params').mkdir(parents=True)
        (car_profile_dir / 'params' / 'frames.yaml').write_text('laser_yaw_deg: 0.4\n')
        lidar = pa.calibration_view()['steps'][0]
        assert lidar['key'] == 'lidar' and lidar['state'] == 'unchecked'
        assert lidar['values'] == {'laser_yaw_deg': 0.4} and lidar['result'] is None
        (car_profile_dir / 'car.yaml').write_text(
            'calibration:\n  lidar: {result: PASS, time: "2999-01-01 00:00", detail: ""}\n'
        )
        lidar = pa.calibration_view()['steps'][0]
        assert lidar['state'] == 'valid' and lidar['result']['result'] == 'PASS'

    def test_expected_column_shows_the_fail_band(self):
        # The NeoRacer's ranges have a fail band only, so the results table
        # shows it where upstream's shows the warn band.
        page = (ROOT / 'scripts' / 'profile_calibration.html').read_text()
        assert 'const band = r.warn || r.fail;' in page
        assert '<td>${esc(expectedText(r))}</td>' in page

    def test_every_tool_emits_a_plot(self):
        tools = ROOT / 'scripts' / 'calibration'
        tools_with_plots = ('calibrate_lidar', 'calibrate_odom', 'calibrate_steering',
                            'calibrate_dynamics')  # fmt: skip
        for name in tools_with_plots:
            assert 'progress.plot(' in (tools / f'{name}.py').read_text(), name
