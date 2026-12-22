"""
scripts/car_setup.py: the guided first setup (`racecar setup car`).

Ported from upstream's test_car_setup.py at v0.9.3 (the .16 and .17 cases)
with the NeoRacer's step list: no car number, hostname change, NVMe, ESC,
camera firmware or eth0 address, so those cases are not here. The checks that
read a NeoRacer counterpart (the board's firmware, the student library, the
device rows, the calibration steps) have their own cases.
"""

import json
from pathlib import Path

from conftest import load_script
import pytest
import yaml

SCRIPTS = Path(__file__).resolve().parent.parent / 'scripts'


@pytest.fixture
def cs():
    return load_script('car_setup')


def write_car(path, data):
    path.mkdir(parents=True, exist_ok=True)
    (path / 'car.yaml').write_text(yaml.safe_dump(data))


def read_car(path):
    return yaml.safe_load((path / 'car.yaml').read_text())


class FakeCar:
    """The car state a check reads, set per test."""

    def __init__(self, cs, **kw):
        self.real = cs.Car()
        self.values = kw

    def __getattr__(self, name):
        if name in self.values:
            value = self.values[name]
            return lambda: value
        return getattr(self.real, name)


def test_steps_are_the_neoracer_list(cs):
    # D10: upstream's nvme and esc steps have no NeoRacer counterpart; the
    # camera firmware half of extras has none either.
    assert cs.STEP_KEYS == [
        'identity', 'hardware', 'access_point', 'reboot', 'firmware', 'extras',
        'measurements', 'calibration', 'health', 'record', 'finish',
    ]  # fmt: skip
    titles = [s.title for s in cs.STEPS]
    assert 'Board firmware' in titles and 'Student library' in titles
    assert not any('NVMe' in t or 'ESC' in t or 'Teensy' in t for t in titles)


class TestIdentity:
    def test_needs_the_identity_step(self, cs, car_profile_dir):
        # The name defaults to the hostname, so a car.yaml with the name alone
        # is not yet confirmed; the step writes the nickname key, empty or not.
        write_car(car_profile_dir, {'name': 'neoracer'})
        assert cs.check_identity(cs.Car()).detail == 'not set'
        write_car(car_profile_dir, {'name': 'neoracer', 'nickname': ''})
        assert cs.check_identity(cs.Car()).detail == 'neoracer'
        write_car(car_profile_dir, {'name': 'neoracer', 'nickname': 'Bill'})
        assert cs.check_identity(cs.Car()).detail == 'neoracer (Bill)'

    def test_run_writes_the_name_and_nickname_and_nothing_else(
        self, cs, car_profile_dir, monkeypatch
    ):
        write_car(car_profile_dir, {'name': 'neoracer'})
        answers = iter(['neoracer-10', 'Diana'])
        monkeypatch.setattr('builtins.input', lambda prompt='': next(answers))
        calls = []
        monkeypatch.setattr(cs.subprocess, 'run', lambda argv, **kw: calls.append(argv))
        assert cs.run_identity(cs.Car()) == 0
        info = read_car(car_profile_dir)
        assert info['name'] == 'neoracer-10' and info['nickname'] == 'Diana'
        # No car number, and no hostnamectl or /etc/hosts write, as upstream's does.
        assert 'id' not in info and calls == []
        assert cs.check_identity(cs.Car()).detail == 'neoracer-10 (Diana)'


class TestChecks:
    def test_hardware_names_the_missing_devices(self, cs, monkeypatch):
        diagnose = load_script('diagnose')
        missing = 'missing: check the cable, then racecar udev'
        checks = [
            diagnose.Check('devices', 'osrbot_base', diagnose.FAIL, missing),
            diagnose.Check('devices', 'osrbot_usb_cam', diagnose.OK, '/dev/video0'),
        ]
        monkeypatch.setattr(diagnose, 'check_devices', lambda: checks)
        assert cs.check_hardware(cs.Car()).detail == f'missing: osrbot_base ({missing})'
        monkeypatch.setattr(diagnose, 'check_devices', lambda: checks[1:])
        assert cs.check_hardware(cs.Car()).done

    def test_access_point_needs_the_connection(self, cs):
        car = FakeCar(cs, networking={}, active_connections=['wired-rj45'])
        assert cs.check_access_point(car).detail == 'not running'
        car = FakeCar(cs, networking={}, active_connections=['neoracer-ap', 'wired-rj45'])
        result = cs.check_access_point(car)
        assert result.done and result.detail == 'neoracer-1'
        net = {'RACECAR_AP_SSID': 'bill'}
        car = FakeCar(cs, networking=net, active_connections=['neoracer-ap'])
        assert cs.check_access_point(car).detail == 'bill'

    def test_reboot_reads_done(self, cs):
        # No hostname change and no NVMe mount wait for a reboot on the NeoRacer.
        assert cs.check_reboot(cs.Car()) == cs.Result(True, '')

    def test_firmware_reads_the_board_version(self, cs):
        payload = 'ProjectVer=V1.2-20260714-gab06ac4, Proto=1.1'
        result = cs.check_firmware(FakeCar(cs, about={'firmware': payload}))
        assert result.done and result.detail == 'V1.2-20260714-gab06ac4'
        assert cs.check_firmware(FakeCar(cs, about={'firmware': 'odd'})).detail == 'odd'
        result = cs.check_firmware(FakeCar(cs, about={}))
        assert not result.done and result.unknown and 'teleop' in result.detail

    def test_extras_needs_the_library(self, cs, tmp_path, monkeypatch):
        monkeypatch.setattr(cs, 'student_library', lambda: None)
        assert cs.check_extras(cs.Car()).detail == 'library not installed'
        ran = []
        monkeypatch.setattr(cs, 'shell', lambda *argv: ran.append(argv) or 0)
        assert cs.run_extras(cs.Car()) == 0 and ran == [('library', 'install')]
        monkeypatch.setattr(cs, 'student_library', lambda: tmp_path)
        assert cs.check_extras(cs.Car()).done
        assert cs.run_extras(cs.Car()) == 0 and len(ran) == 1

    def test_calibration_lists_the_open_steps(self, cs, monkeypatch):
        calibrate = load_script('calibrate')
        keys = [s.key for s in calibrate.STEPS]
        rows = [(k, 'default', 'not calibrated on this car') for k in keys]
        monkeypatch.setattr(calibrate, 'status_rows', lambda config_dir: rows)
        assert cs.check_calibration(cs.Car()).detail == 'not calibrated: lidar, odom, steering'
        rows = [(k, 'calibrated', '2026-11-09 12:00') for k in keys]
        monkeypatch.setattr(calibrate, 'status_rows', lambda config_dir: rows)
        assert cs.check_calibration(cs.Car()).done

    def test_record_needs_its_fields(self, cs, car_profile_dir):
        write_car(car_profile_dir, {'record': {'drive_board': 'x'}})
        required = len(cs.RECORD_FIELDS) - len(cs.OPTIONAL_FIELDS)
        assert cs.check_record(cs.Car()).detail == f'{required - 1} fields empty'
        full = {key: 'v' for key, _, _ in cs.RECORD_FIELDS}
        write_car(car_profile_dir, {'record': full})
        assert cs.check_record(cs.Car()).done

    def test_health_needs_power_and_link(self, cs, car_profile_dir, tmp_path, monkeypatch):
        from neoracer_ros2_driver import data_root

        health = tmp_path / 'health'
        monkeypatch.setattr(data_root, 'data_dir', lambda sub=None: health)
        assert cs.check_health(cs.Car()).detail == 'no report'
        run = health / '20261109_120000'
        run.mkdir(parents=True)
        report = {'time': 't', 'result': 'OK', 'checks': [{'group': 'power'}]}
        (run / 'report.json').write_text(json.dumps(report))
        assert cs.check_health(cs.Car()).detail.startswith('no link check in the last report')
        report['checks'].append({'group': 'link'})
        (run / 'report.json').write_text(json.dumps(report))
        assert cs.check_health(cs.Car()).done


class TestState:
    def test_passing_check_records_and_a_failing_one_clears(self, cs, car_profile_dir):
        write_car(car_profile_dir, {'name': 'bill'})
        step = cs.Step('extras', 'Library', lambda car: cs.Result(True, 'ok'), lambda car: 0)
        assert cs.evaluate(cs.Car(), step)[0]
        assert read_car(car_profile_dir)['setup']['extras']
        step = cs.Step('extras', 'Library', lambda car: cs.Result(False, 'gone'), lambda car: 0)
        assert not cs.evaluate(cs.Car(), step)[0]
        assert 'extras' not in read_car(car_profile_dir)['setup']

    def test_marked_done_stays_done(self, cs, car_profile_dir):
        write_car(car_profile_dir, {'name': 'bill'})
        cs.mark(cs.Car(), 'record', 'user')
        step = cs.Step('record', 'Record', lambda car: cs.Result(False, '9 fields empty'), None)
        done, by, detail = cs.evaluate(cs.Car(), step)
        assert done and by == 'user' and detail == 'marked done'

    def test_complete_only_with_every_step(self, cs):
        setup = {k: {'done': 'now', 'by': 'user'} for k in cs.STEP_KEYS}
        assert cs.setup_complete({'setup': setup})
        setup.pop('record')
        assert not cs.setup_complete({'setup': setup})
        assert cs.open_steps({'setup': setup}) == ['Car record']

    def test_other_car_yaml_keys_survive(self, cs, car_profile_dir):
        write_car(car_profile_dir, {'name': 'bill', 'terminal': {'allow_lan': True}})
        cs.update_car({'record': {'motor': 'm'}})
        cs.update_car({'record': {'servo': 's'}})
        info = read_car(car_profile_dir)
        assert info['terminal'] == {'allow_lan': True}
        assert info['record'] == {'motor': 'm', 'servo': 's'}


class TestMeasurements:
    def test_measured_keys_are_the_neoracer_frames(self, cs):
        from neoracer_ros2_driver.frames import load_frames

        stock = load_frames(cs.config_dir())
        keys = [key for key, _ in cs.MEASURED_FRAMES]
        assert keys == [
            'laser_x_mm', 'laser_z_mm', 'camera_x_mm', 'imu_x_mm', 'imu_y_mm', 'imu_z_mm',
        ]  # fmt: skip
        assert all(key in stock for key in keys)
        # Upstream measures the RealSense's front face; the NeoRacer's camera
        # position is its lens (config/frames.yaml).
        assert 'camera_front_x_mm' not in stock
        assert dict(cs.MEASURED_FRAMES)['camera_x_mm'].startswith('Camera lens')

    def test_stock_kept_writes_nothing(self, cs, car_profile_dir, monkeypatch):
        write_car(car_profile_dir, {'name': 'bill'})
        monkeypatch.setattr('builtins.input', lambda prompt='': '')
        assert cs.run_measurements(cs.Car()) == 0
        assert not (car_profile_dir / 'params' / 'frames.yaml').exists()
        assert read_car(car_profile_dir)['setup']['measurements']['note'] == 'stock'

    def test_changed_values_written(self, cs, car_profile_dir, monkeypatch):
        write_car(car_profile_dir, {'name': 'bill'})
        answers = iter(['n', '240', '', '', '', '', ''])
        monkeypatch.setattr('builtins.input', lambda prompt='': next(answers))
        cs.run_measurements(cs.Car())
        frames = yaml.safe_load((car_profile_dir / 'params' / 'frames.yaml').read_text())
        assert frames == {'laser_x_mm': 240.0}


class TestRecord:
    def test_defaults_name_the_stock_parts(self, cs, car_profile_dir, monkeypatch):
        write_car(car_profile_dir, {'name': 'bill'})
        monkeypatch.setattr('builtins.input', lambda prompt='': '')
        assert cs.run_record(cs.Car()) == 0
        record = read_car(car_profile_dir)['record']
        assert set(record) == {key for key, _, _ in cs.RECORD_FIELDS}
        assert record['lidar'] == 'RichBeam LakiBeam1' and record['battery'] == '3S LiPo'
        # No ESC: the drive board does that work.
        assert 'esc' not in record and not any(key.startswith('esc_') for key in record)
        # The motor and servo labels are optional, so the record passes with them empty.
        assert record['motor'] == '' and record['servo'] == '' and cs.check_record(cs.Car()).done

    def test_motor_and_servo_optional_and_count_wording(self, cs, car_profile_dir):
        assert cs.OPTIONAL_FIELDS == ('motor', 'servo')
        record = {key: 'v' for key, _, _ in cs.RECORD_FIELDS}
        record['motor'] = record['servo'] = ''
        write_car(car_profile_dir, {'record': record})
        assert cs.check_record(cs.Car()).done
        record['battery'] = ''
        write_car(car_profile_dir, {'record': record})
        assert cs.check_record(cs.Car()).detail == '1 field empty'


def test_racecar_setup_car_dispatches():
    tool = (SCRIPTS / 'racecar-tool.sh').read_text()
    assert 'python3 "$pkg_dir/scripts/car_setup.py" "$@"' in tool
    assert 'compgen -W "all car dashboards' in tool


class TestOutput:
    def test_checklist_rows_like_racecar_status(self, cs, car_profile_dir, capsys, monkeypatch):
        write_car(car_profile_dir, {'name': 'bill'})
        steps = (
            cs.Step('a', 'Hardware connection check', lambda car: cs.Result(True, ''), None),
            cs.Step('b', 'Car record', lambda car: cs.Result(False, '4 fields empty'), None),
        )
        monkeypatch.setattr(cs, 'STEPS', steps)
        monkeypatch.setattr(cs, 'use_color', lambda: False)
        cs.checklist(cs.Car())
        assert capsys.readouterr().out.splitlines() == [
            '  [DONE]  Hardware connection check',
            '  [OPEN]  Car record                 4 fields empty',
        ]

    def test_prompt_uses_the_calibration_wording(self, cs):
        calibrate = load_script('calibrate')
        assert calibrate.RUN_PROMPT == 'Press Enter to run, s to skip, and q to stop: '
        assert cs.STEP_PROMPT == (
            'Press Enter to run or confirm a step, d to mark done, s to skip, and q to stop'
        )

    def test_no_detail_repeats_its_step_name(self, cs):
        names = {s.title.lower() for s in cs.STEPS}
        assert 'hardware connection check' in names
        assert all('every device answers' not in n for n in names)


class TestUnknown:
    def test_unreadable_check_keeps_a_done_step(self, cs, car_profile_dir):
        write_car(car_profile_dir, {'name': 'bill'})
        cs.mark(cs.Car(), 'firmware', 'check')
        step = cs.Step(
            'firmware',
            'Board firmware',
            lambda car: cs.Result(False, 'no read', unknown=True),
            None,
        )
        assert not cs.evaluate(cs.Car(), step)[0]
        assert 'firmware' in read_car(car_profile_dir)['setup']


class TestRunsWithoutSideEffects:
    def test_access_point_prints_the_command_and_runs_nothing(self, cs, monkeypatch, capsys):
        # racecar setup networking switches the WiFi, which ends an SSH session
        # over WiFi, so the step names it and runs nothing.
        ran = []
        monkeypatch.setattr(cs, 'shell', lambda *argv: ran.append(argv) or 0)
        monkeypatch.setattr(cs.subprocess, 'run', lambda *a, **k: ran.append(a))
        assert cs.run_access_point(cs.Car()) == 0
        assert ran == [] and 'racecar setup networking' in capsys.readouterr().out

    def test_firmware_run_prints_the_build_or_the_teleop_start(self, cs, capsys):
        payload = 'ProjectVer=V1.2-20260714-gab06ac4, Proto=1.1'
        assert cs.run_firmware(FakeCar(cs, about={'firmware': payload})) == 0
        assert 'Board firmware: V1.2-20260714-gab06ac4' in capsys.readouterr().out
        assert cs.run_firmware(FakeCar(cs, about={})) == 0
        assert 'racecar service start teleop' in capsys.readouterr().out


def test_open_step_prints_its_handbook_link(cs, car_profile_dir, capsys, monkeypatch):
    write_car(car_profile_dir, {'name': 'bill'})
    step = cs.Step(
        'hardware', 'Hardware connection check', lambda car: cs.Result(False, 'lidar missing'),
        lambda car: 0,
    )  # fmt: skip
    monkeypatch.setattr(cs.socket, 'gethostname', lambda: 'neoracer')
    monkeypatch.setattr(cs, 'STEPS', (step,))
    cs.run_step(cs.Car(), step)
    out = capsys.readouterr().out
    assert 'Handbook: http://neoracer.local:8092/handbook/installation#hardware' in out
