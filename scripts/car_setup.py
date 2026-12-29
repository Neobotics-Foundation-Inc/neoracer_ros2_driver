#!/usr/bin/env python3
"""
Guided first setup of a car, behind `racecar setup car`.

After `setup_all.sh` and its reboot, this walks a new car through every step
that needs a person, in order: identity, hardware, the access point, a
reboot, the board's firmware, the student library, measurements, calibration,
health, the car record, and a profile backup. Each step has a check that
reads the car's state, so the checklist shows what is already done and the
tool can stop and start again at any point. A step is done when its check
passes or the operator marks it done (`racecar setup car done STEP`).

The state lives in the car profile's car.yaml under `setup:` (step: when, and
whether the check or the operator closed it); the car record under `record:`.
The 8080 apps page shows how many steps are open and locks nothing on them.
Upstream's page keeps every app outside the Core group closed until every step
is done; the NeoRacer's does not. The Setup page of the Car Profile app
(profile_app.py) runs the same steps from a browser: --set answers a step's
questions, and the step lock keeps one step at a time between the page and
the command line.

Upstream's checklist also sets a car number and the hostname, sets up an NVMe
drive, checks the ESC and flashes the board and camera firmware. The NeoRacer
has none of those steps: its hostname stays, its data root needs no mount, the
drive board does the ESC's work, and the board's firmware is read here and
never flashed.

    racecar setup car             the checklist, then the next open step
    racecar setup car status      the checklist only
    racecar setup car STEP        run one step
    racecar setup car done STEP   mark a step done
    racecar setup car STEP --set KEY=VALUE   run one step with an answer
"""

from __future__ import annotations

import argparse
from collections.abc import Callable, Iterator
from contextlib import contextmanager
from dataclasses import dataclass
from datetime import datetime
import fcntl
import json
import os
from pathlib import Path
import re
import socket
import subprocess
import sys
from typing import Any
import urllib.request

import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from neoracer_ros2_driver import car_profile, fileio  # noqa: E402, I100
from neoracer_ros2_driver.paths import config_dir, student_library  # noqa: E402
from neoracer_ros2_driver.term import paint, use_color  # noqa: E402
import sysinfo  # noqa: E402

NETWORKING_FILE = 'networking' + '.env'  # racecar setup networking writes it
# The access point connection setup_networking.sh adds, and its default SSID.
AP_CONNECTION = 'neoracer-ap'
AP_SSID_DEFAULT = 'neoracer-1'
STAMP = '%Y-%m-%d %H:%M'
HOME_PORT = 8080
# The step prompt, in racecar calibrate's option form.
STEP_PROMPT = 'Press Enter to run or confirm a step, d to mark done, s to skip, and q to stop'

# The stock build (README, Hardware); defaults for the record prompts.
RECORD_FIELDS: tuple[tuple[str, str, str], ...] = (
    ('drive_board', 'Drive board (label)', 'Seeed OSRbot ESP32 (OSCORE_NEO)'),
    ('motor', 'Motor (label, optional)', ''),
    ('servo', 'Steering servo (label, optional)', ''),
    ('battery', 'Battery (label)', '3S LiPo'),
    ('lidar', 'Lidar (label)', 'RichBeam LakiBeam1'),
    ('camera', 'Camera (label)', 'USB webcam (MJPG)'),
    ('display', 'Display (label)', '8x8 LED dot matrix'),
    ('handset', 'Handset (label)', 'FlySky RC transmitter'),
    ('compute', 'Compute (label)', 'Jetson Orin Nano (Seeed reComputer J4012)'),
)
# Fields the record may leave empty.
OPTIONAL_FIELDS = ('motor', 'servo')

# frames.yaml keys the operator may change from the stock geometry. Positions
# are in base_link: the floor point under the rear axle midpoint. The camera
# position is its lens (camera_link), as config/frames.yaml says.
MEASURED_FRAMES: tuple[tuple[str, str], ...] = (
    ('laser_x_mm', 'Lidar scan center ahead of the rear axle (mm)'),
    ('laser_z_mm', 'Lidar scan plane above the floor (mm)'),
    ('camera_x_mm', 'Camera lens ahead of the rear axle (mm)'),
    ('imu_x_mm', 'IMU ahead of the rear axle (mm)'),
    ('imu_y_mm', 'IMU left of the car center (mm)'),
    ('imu_z_mm', 'IMU above the floor (mm)'),
)


@dataclass(frozen=True)
class Result:
    done: bool
    detail: str
    # The check could not read the car (a service restarting, say): a step
    # already done stays done.
    unknown: bool = False


@dataclass(frozen=True)
class Step:
    key: str
    title: str
    check: Callable[[Car], Result]
    run: Callable[[Car], int]


# -- the car's state ----------------------------------------------------------


class Car:
    """What the checks read, each read once per run."""

    def __init__(self, run: Callable[..., Any] = subprocess.run) -> None:
        self.run = run
        self._cache: dict[str, Any] = {}

    def _once(self, key: str, read: Callable[[], Any]) -> Any:
        if key not in self._cache:
            self._cache[key] = read()
        return self._cache[key]

    def info(self) -> dict[str, Any]:
        return self._once('info', lambda: car_profile.read_yaml(car_yaml()))

    def networking(self) -> dict[str, str]:
        path = car_profile.profile_dir() / NETWORKING_FILE
        return self._once('net', lambda: fileio.read_keyvals(path))

    def active_connections(self) -> list[str]:
        argv = ['nmcli', '-t', '-f', 'NAME', 'connection', 'show', '--active']
        return self._once('nm', lambda: sysinfo.run_cmd(argv).split())

    def about(self) -> dict[str, Any]:
        return self._once('about', lambda: fetch_json(f'http://127.0.0.1:{HOME_PORT}/api/about'))


def car_yaml() -> Path:
    return car_profile.profile_dir() / 'car.yaml'


def fetch_json(url: str) -> dict[str, Any]:
    try:
        with urllib.request.urlopen(url, timeout=2) as r:  # noqa: S310  local page
            return dict(json.loads(r.read()))
    except (OSError, ValueError):
        return {}


def firmware_build(payload: str) -> str:
    """Return the build from `ProjectVer=<build>, Proto=<version>`, else the payload as is."""
    found = re.search(r'ProjectVer=([^,\s]+)', payload)
    return found.group(1) if found else payload


def update_car(values: dict[str, Any]) -> Path:
    """Merge `values` into car.yaml (nested one level), keeping the rest."""
    data = car_profile.read_yaml(car_yaml())
    for key, value in values.items():
        if isinstance(value, dict) and isinstance(data.get(key), dict):
            data[key] = {**data[key], **value}
        else:
            data[key] = value
    return car_profile.write_text(
        car_yaml(),
        '# This car. Written by racecar setup car and racecar profile.\n'
        + yaml.safe_dump(data, sort_keys=False),
    )


# Answers from the command line (--set KEY=VALUE), by field key; a step asks
# only for what is not here.
ANSWERS: dict[str, str] = {}


def ask(prompt: str, default: str = '', key: str = '') -> str:
    if key in ANSWERS:
        print(f'{prompt}: {ANSWERS[key]}')
        return ANSWERS[key]
    shown = f' [{default}]' if default else ''
    try:
        answer = input(f'{prompt}{shown}: ').strip()
    except EOFError:
        answer = ''
    return answer or default


def shell(*argv: str) -> int:
    """Run a racecar command in the operator's terminal; return its exit code."""
    tool = HERE / 'racecar-tool.sh'
    cmd = f'source {tool}; racecar ' + ' '.join(argv)
    return subprocess.run(['bash', '-c', cmd], check=False).returncode


# -- checks ---------------------------------------------------------------------


def check_identity(car: Car) -> Result:
    info = car.info()
    # The name defaults to the hostname, so the name alone cannot say whether
    # anyone confirmed it; the step is done once it has written the nickname
    # key, empty or not.
    if not info.get('name') or 'nickname' not in info:
        return Result(False, 'not set')
    nickname = f' ({info["nickname"]})' if info.get('nickname') else ''
    return Result(True, f'{info["name"]}{nickname}')


def check_hardware(car: Car) -> Result:
    import diagnose

    bad = [c for c in diagnose.check_devices() if c.status == diagnose.FAIL]
    if bad:
        return Result(False, 'missing: ' + ', '.join(f'{c.name} ({c.detail})' for c in bad))
    return Result(True, '')


def check_access_point(car: Car) -> Result:
    if AP_CONNECTION not in car.active_connections():
        return Result(False, 'not running')
    return Result(True, car.networking().get('RACECAR_AP_SSID') or AP_SSID_DEFAULT)


def check_reboot(car: Car) -> Result:
    # Nothing on the NeoRacer waits for a reboot after setup_all.sh's own:
    # the hostname does not change and the data root needs no mount.
    return Result(True, '')


def check_firmware(car: Car) -> Result:
    have = car.about().get('firmware')
    if not have:
        return Result(False, 'no version read. Is teleop running?', unknown=True)
    return Result(True, firmware_build(str(have)))


def check_extras(car: Car) -> Result:
    if student_library() is None:
        return Result(False, 'library not installed')
    return Result(True, '')


def check_measurements(car: Car) -> Result:
    return Result(False, 'not confirmed')


def check_calibration(car: Car) -> Result:
    sys.path.insert(0, str(HERE / 'calibration'))
    import calibrate

    open_steps = [
        key
        for step, (key, state, _) in zip(
            calibrate.STEPS, calibrate.status_rows(config_dir()), strict=True
        )
        if not step.optional and state != 'calibrated'
    ]
    if open_steps:
        return Result(False, 'not calibrated: ' + ', '.join(open_steps))
    return Result(True, '')


def newest_health(root: Path) -> dict[str, Any] | None:
    for path in sorted(root.glob('*/report.json'), reverse=True):
        try:
            return dict(json.loads(path.read_text()))
        except (OSError, ValueError):
            continue
    return None


def check_health(car: Car) -> Result:
    from neoracer_ros2_driver.data_root import data_dir

    report = newest_health(data_dir('health'))
    if report is None:
        return Result(False, 'no report')
    groups = {c.get('group') for c in report.get('checks', [])}
    stamp = f'last report ({report.get("time", "")})'
    if report.get('result') == 'FAIL':
        return Result(False, f'{stamp} failed')
    missing = sorted({'power', 'link'} - groups)
    if missing:
        return Result(False, f'no {" or ".join(missing)} check in the {stamp}')
    return Result(True, str(report.get('time', '')))


def check_record(car: Car) -> Result:
    record = car.info().get('record') or {}
    missing = [
        key for key, _, _ in RECORD_FIELDS if key not in OPTIONAL_FIELDS and not record.get(key)
    ]
    if missing:
        return Result(False, f'{len(missing)} field{"" if len(missing) == 1 else "s"} empty')
    return Result(True, '')


def check_finish(car: Car) -> Result:
    backup = (car.info().get('setup') or {}).get('finish', {}).get('backup')
    if not backup:
        return Result(False, 'not made')
    return Result(True, str(backup))


# -- runs ------------------------------------------------------------------------


def run_identity(car: Car) -> int:
    info = car.info()
    name = ask('Car name', str(info.get('name') or car_profile.car_info()['name']), 'name')
    nickname = ask('Nickname (optional)', str(info.get('nickname') or ''), 'nickname')
    update_car({'name': name, 'nickname': nickname})
    return 0


def run_hardware(car: Car) -> int:
    print('Turn the car off before you fit a part.')
    return shell('status', '--quick', '--section', 'devices')


def run_access_point(car: Car) -> int:
    # Not run from here: it changes the WiFi setup, which ends an SSH session
    # that arrived over WiFi.
    print('The access point is optional.')
    print('To set it up, run racecar setup networking from the console or the router link.')
    print('To go on without it, run: racecar setup car done access_point')
    print('Then run: racecar setup car')
    return 0


def run_reboot(car: Car) -> int:
    print('Run: sudo reboot')
    print('Then run: racecar setup car')
    return 0


def run_firmware(car: Car) -> int:
    have = car.about().get('firmware')
    if have:
        print(f'Board firmware: {firmware_build(str(have))}')
        return 0
    print('No version read. Run: racecar service start teleop')
    print('Then run: racecar setup car firmware')
    return 0


def run_extras(car: Car) -> int:
    if student_library() is not None:
        return 0
    print('Installing the library uses sudo, which may ask for your password.')
    return shell('library', 'install')


def run_measurements(car: Car) -> int:
    from neoracer_ros2_driver.frames import load_frames

    stock = load_frames(config_dir())
    print('Stock geometry:')
    for key, label in MEASURED_FRAMES:
        print(f'  {label}: {stock.get(key)}')
    keep = ask('Keep the stock geometry? (y/n)', 'y', 'stock').lower().startswith('y')
    if not keep:
        changed = {}
        for key, label in MEASURED_FRAMES:
            raw = ask(label, str(stock.get(key)), key)
            try:
                value = float(raw)
            except ValueError:
                print(f'Not a number. {label} stays {stock.get(key)}.')
                continue
            if value != stock.get(key):
                changed[key] = value
        if changed:
            car_profile.write_values(
                'frames', changed, '# Per-car values; written by racecar setup car.\n'
            )
            print('Apply it: racecar service restart teleop')
    mark(car, 'measurements', 'user', note='stock' if keep else 'measured')
    return 0


def run_calibration(car: Car) -> int:
    code = shell('calibrate')
    return code or shell('calibrate', 'check')


def run_racecar_health(car: Car) -> int:
    return shell('health')


def run_record(car: Car) -> int:
    record = car.info().get('record') or {}
    values = {
        key: ask(label, str(record.get(key) or default), key)
        for key, label, default in RECORD_FIELDS
    }
    update_car({'record': values})
    return 0


def run_finish(car: Car) -> int:
    from neoracer_ros2_driver.data_root import data_dir

    folder = data_dir('profile-backups')
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / f'{datetime.now():%Y%m%d_%H%M%S}_profile.tar.gz'
    car_profile.export(path)
    update_car({'setup': {'finish': {'done': now(), 'by': 'check', 'backup': str(path)}}})
    print(f'Profile backup: {path}')
    return shell('status', '--quick')


STEPS: tuple[Step, ...] = (
    Step('identity', 'Car identity', check_identity, run_identity),
    Step('hardware', 'Hardware connection check', check_hardware, run_hardware),
    Step('access_point', 'Access point', check_access_point, run_access_point),
    Step('reboot', 'Reboot', check_reboot, run_reboot),
    Step('firmware', 'Board firmware', check_firmware, run_firmware),
    Step('extras', 'Student library', check_extras, run_extras),
    Step('measurements', 'Car geometry', check_measurements, run_measurements),
    Step('calibration', 'Sensor calibration', check_calibration, run_calibration),
    Step('health', 'Hardware health check', check_health, run_racecar_health),
    Step('record', 'Car record', check_record, run_record),
    Step('finish', 'Profile backup', check_finish, run_finish),
)
STEP_KEYS = [s.key for s in STEPS]
# The Car Profile Setup page: tiles in these groups. Sensor calibration has
# its own page. Upstream's storage and drive train groups hold the NVMe and
# ESC steps, which the NeoRacer does not have.
STEP_GROUPS: tuple[tuple[str, tuple[str, ...]], ...] = (
    ('Identity and network', ('identity', 'access_point', 'reboot')),
    ('Hardware', ('hardware',)),
    ('Firmware and software', ('firmware', 'extras')),
    ('Car details', ('measurements', 'record')),
    ('Health and finish', ('health', 'finish')),
)
# About how long each step takes, shown before it runs. The access point,
# reboot and firmware steps print what to do or read a version, so they are
# short here; upstream's reboot and flash the board.
STEP_TIME = {
    'identity': 'about 5 seconds',
    'hardware': 'about 10 seconds',
    'access_point': 'about 5 seconds',
    'reboot': 'about 5 seconds',
    'firmware': 'about 5 seconds',
    'extras': '2 to 5 minutes',
    'measurements': 'about 10 minutes with a tape measure',
    'record': 'about 5 minutes',
    'health': 'about 2 minutes',
    'finish': 'about 10 seconds',
}


def field(key: str, label: str, value: Any, kind: str = 'text') -> dict[str, str]:
    return {'key': key, 'label': label, 'value': '' if value is None else str(value), 'kind': kind}


def step_fields(car: Car, key: str) -> list[dict[str, str]]:
    """Return the questions a step asks, with current values; kind: text, number, yes-no."""
    info = car.info()
    if key == 'identity':
        return [
            field('name', 'Car name', info.get('name') or car_profile.car_info()['name']),
            field('nickname', 'Nickname (optional)', info.get('nickname')),
        ]
    if key == 'record':
        record = info.get('record') or {}
        return [field(k, label, record.get(k) or default) for k, label, default in RECORD_FIELDS]
    if key == 'measurements':
        from neoracer_ros2_driver.frames import load_frames

        stock = load_frames(config_dir())
        keep = field('stock', 'Keep the stock geometry', 'y', 'yes-no')
        return [keep] + [field(k, label, stock.get(k), 'number') for k, label in MEASURED_FRAMES]
    return []


# -- state ------------------------------------------------------------------------


def now() -> str:
    return datetime.now().strftime(STAMP)


def mark(car: Car, key: str, by: str, note: str = '') -> None:
    entry = {'done': now(), 'by': by}
    if note:
        entry['note'] = note
    update_car({'setup': {key: entry}})
    car._cache.pop('info', None)


def unmark(car: Car, key: str) -> None:
    data = car_profile.read_yaml(car_yaml())
    setup = dict(data.get('setup') or {})
    if setup.pop(key, None) is not None:
        data['setup'] = setup
        car_profile.write_text(car_yaml(), yaml.safe_dump(data, sort_keys=False))
    car._cache.pop('info', None)


def evaluate(car: Car, step: Step) -> tuple[bool, str, str]:
    """
    Return (done, by, detail) for a step and keep car.yaml in step with it.

    A passing check records the step; a check that stops passing removes a
    record the check wrote. A step the operator marked stays done.
    """
    recorded = (car.info().get('setup') or {}).get(step.key) or {}
    try:
        result = step.check(car)
    except Exception as exc:  # noqa: BLE001  one broken check must not stop the list
        result = Result(False, f'check failed: {exc}')
    if result.done:
        if not recorded:
            mark(car, step.key, 'check')
        return True, recorded.get('by', 'check'), result.detail
    if recorded.get('by') == 'user':
        return True, 'user', recorded.get('note') or 'marked done'
    if recorded.get('by') == 'check' and step.key != 'finish' and not result.unknown:
        unmark(car, step.key)
    return False, '', result.detail


def setup_complete(info: dict[str, Any]) -> bool:
    """Return True when car.yaml records every step done (the 8080 apps page notes it)."""
    setup = info.get('setup') or {}
    return all(isinstance(setup.get(k), dict) and setup[k].get('done') for k in STEP_KEYS)


def open_steps(info: dict[str, Any]) -> list[str]:
    setup = info.get('setup') or {}
    return [s.title for s in STEPS if not (isinstance(setup.get(s.key), dict))]


# -- command line ------------------------------------------------------------------


MARK = {True: '[DONE]', False: '[OPEN]'}


def checklist(car: Car) -> list[tuple[Step, bool, str]]:
    """Print one row per step, as `racecar status` does; return (step, done, detail)."""
    color = use_color()
    width = max(len(s.title) for s in STEPS)
    rows = []
    for step in STEPS:
        done, _, detail = evaluate(car, step)
        mark = paint(MARK[done], 'OK' if done else 'FAIL', color)
        print(f'  {mark}  {step.title:<{width}}  {detail}'.rstrip())
        rows.append((step, done, detail))
    return rows


def handbook_url(key: str) -> str:
    """Return the installation page link for a step, in the Car Profile app."""
    from neoracer_ros2_driver import apps

    host = socket.gethostname()
    return f'http://{host}.local:{apps.port("profile")}/handbook/installation#{key}'


def lock_path() -> Path:
    runtime = os.environ.get('XDG_RUNTIME_DIR') or f'/run/user/{os.getuid()}'
    folder = Path(runtime) if Path(runtime).is_dir() else Path('/tmp')  # noqa: S108
    return folder / 'racecar-setup.lock'


class Busy(Exception):
    """Another setup step holds the lock; the message names it."""


@contextmanager
def step_lock(key: str, path: Path | None = None) -> Iterator[None]:
    """Hold the setup lock while a step runs; raise Busy when another step has it."""
    path = path or lock_path()
    with open(path, 'a+') as f:
        try:
            fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            f.seek(0)
            raise Busy(f.read().strip() or 'another step') from None
        f.seek(0)
        f.truncate()
        f.write(f'{key} (started {datetime.now():%H:%M})')
        f.flush()
        try:
            yield
        finally:
            f.seek(0)
            f.truncate()
            fcntl.flock(f, fcntl.LOCK_UN)


def run_step(car: Car, step: Step) -> int:
    print(f'\n=== {STEPS.index(step) + 1}/{len(STEPS)} {step.title} ===')
    try:
        with step_lock(step.key):
            code = step.run(car)
    except Busy as exc:
        print(f'Another setup step is running: {exc}')
        return 1
    fresh = Car(car.run)
    done, _, detail = evaluate(fresh, step)
    print(f'{step.title}: ' + ('done' if done else 'open') + (f' ({detail})' if detail else ''))
    if not done:
        print(f'Handbook: {handbook_url(step.key)}')
    return code


def guided(car: Car) -> int:
    rows = checklist(car)
    for step, done, _ in rows:
        if done:
            continue
        print(f'\nNext: {step.title}')
        answer = ask(STEP_PROMPT).lower()
        if answer == 'q':
            return 0
        if answer == 's':
            continue
        if answer == 'd':
            mark(car, step.key, 'user')
            continue
        run_step(car, step)
    left = open_steps(Car().info())
    print('\nSetup complete.' if not left else f'\nOpen: {", ".join(left)}')
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog='racecar setup car', description=__doc__.split('\n\n')[0]
    )
    parser.add_argument('action', nargs='?', default='', help='status, done, or a step name')
    parser.add_argument('step', nargs='?', default='', help='with done: the step to mark')
    parser.add_argument(
        '--set',
        action='append',
        default=[],
        metavar='KEY=VALUE',
        help="an answer to one of the step's questions, by field",
    )
    args = parser.parse_args(argv)
    for item in args.set:
        key, sep, value = item.partition('=')
        if not sep:
            parser.error(f'--set needs KEY=VALUE: {item}')
        ANSWERS[key] = value
    car_profile.ensure_profile()
    car = Car()
    by_key = {s.key: s for s in STEPS}
    if args.action == '':
        return guided(car)
    if args.action == 'status':
        checklist(car)
        return 0
    if args.action == 'done':
        if args.step not in by_key:
            print(f'Steps: {", ".join(STEP_KEYS)}', file=sys.stderr)
            return 2
        mark(car, args.step, 'user')
        print(f'{by_key[args.step].title}: marked done')
        return 0
    if args.action in by_key:
        return run_step(car, by_key[args.action])
    print(f'Unknown step {args.action!r}. Steps: {", ".join(STEP_KEYS)}', file=sys.stderr)
    return 2


if __name__ == '__main__':
    sys.exit(main())
