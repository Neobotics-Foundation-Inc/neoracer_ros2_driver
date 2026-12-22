#!/usr/bin/env python3
"""
Car Profile app on port 8092: the car's own page.

The home page lists the car's parts; a click on a part shows what it is,
its live rate, its calibration and its place on the car. The sidebar leads
to the handbook (docs/handbook/, rendered by handbook.py) and the setup and
calibration pages, which run `racecar setup car` and `racecar calibrate`
steps in a pseudo-terminal (pty_job.py), one step at a time.

The model is not in the driver: a .glb in models/car/ under the data root
is drawn in 3D, and a car without one shows the part list without the 3D
view. The NeoRacer has no model file yet.

ROS subscriptions open while a page polls a part and close IDLE_SEC after the
last poll, so with no page open the app costs no ROS traffic. Firmware and
link details come from the 8080 home page's /api/about.

Run by scripts/neoracer-profile.service. The pages are scripts/profile.html,
profile_handbook.html, profile_setup.html and profile_calibration.html.
"""

from __future__ import annotations

from collections import deque
from collections.abc import Callable
from dataclasses import dataclass
import hashlib
import json
import os
from pathlib import Path
import re
import sys
import threading
import time
from typing import Any
from urllib.parse import parse_qs, unquote, urlparse
import urllib.request

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import handbook  # noqa: E402, I100  sibling scripts, after the path insert
import pty_job  # noqa: E402
from neoracer_ros2_driver import apps, car_profile, frames  # noqa: E402
from neoracer_ros2_driver.check_words import (  # noqa: E402, F401
    check_detail,
    check_row,
    checks_last,
)
from neoracer_ros2_driver.paths import config_dir  # noqa: E402
import sysinfo  # noqa: E402
import webui  # noqa: E402

PAGE = HERE / 'profile.html'
HANDBOOK_PAGE = HERE / 'profile_handbook.html'
SETUP_PAGE = HERE / 'profile_setup.html'
CALIBRATION_PAGE = HERE / 'profile_calibration.html'
CALIBRATE = HERE / 'calibration' / 'calibrate.py'
CAR_SETUP = HERE / 'car_setup.py'
# The model: any .glb in models/car/ under the data root; none ships with the driver.
MODEL_GLOB = '*.glb'
IDLE_SEC = 10.0
RATE_WINDOW_SEC = 2.0
ABOUT_TIMEOUT_SEC = 2.0
# The car's access point, as racecar setup networking names the connection.
AP_CONNECTION = 'neoracer-ap'
# The board's /controller/firmware fields, as the page labels them.
FIRMWARE_LABELS = {'ProjectVer': 'Firmware build', 'Proto': 'Protocol'}
# The board's firmware topic, latched by the controller once the board has answered.
FIRMWARE_TOPIC = '/controller/firmware'


def port() -> int:
    return apps.port('profile')


@dataclass(frozen=True)
class Part:
    label: str
    deck: str
    what: str
    topics: tuple[str, ...] = ()
    calibration: tuple[str, ...] = ()  # racecar calibrate step keys
    frames: str = ''  # frames.yaml key prefix
    record: tuple[str, ...] = ()  # car.yaml record keys


# Model node -> part. The NeoRacer has no model yet, so the decks are empty;
# a model's node names take these ids when one is made.
PARTS: dict[str, Part] = {
    'lidar': Part(
        'Lidar',
        '',
        'LakiBeam1 2D laser scanner. It measures the distance to walls around the car.',
        ('/scan',),
        ('lidar',),
        'laser_',
        record=('lidar',),
    ),
    'camera': Part(
        'Camera',
        '',
        'USB webcam: color frames at 640x480, no depth.',
        ('/camera/color',),
        frames='camera_',
        record=('camera',),
    ),
    'imu': Part(
        'IMU',
        '',
        'Inertial sensor on the drive board. The board fuses it and sends the result.',
        ('/imu/fused',),
        frames='imu_',
    ),
    'drive_board': Part(
        'Drive board',
        '',
        'ESP32 board for the motor, the steering, the IMU, the odometry and the handset.',
        ('/encoder/speed', '/battery/voltage'),
        record=('drive_board',),
    ),
    'battery': Part('Battery', '', 'Powers the car.', ('/battery/state',), record=('battery',)),
    'esc': Part('ESC', '', 'Electronic speed controller. It drives the motor.', ('/motor',)),
    'motor': Part(
        'Motor',
        '',
        'Brushless drive motor with a wheel encoder.',
        ('/encoder/speed',),
        ('odom', 'dynamics'),
        record=('motor',),
    ),
    'steering_servo': Part(
        'Steering servo',
        '',
        'Servo that turns the front wheels.',
        ('/mux_out',),
        ('steering',),
        record=('servo',),
    ),
    'wheels': Part('Wheels', '', 'Four wheels, Ackermann steering.', ('/odom',), ('odom',)),
    'jetson': Part(
        'Jetson Orin Nano',
        '',
        'The car computer. It runs ROS and every page the car serves.',
        record=('compute',),
    ),
    'dot_matrix': Part(
        'Dot matrix', '', '8x8 LED display for text.', ('/dotmatrix/text',), record=('display',)
    ),
}
# Wheel nodes open the wheels part.
ALIASES = {f'wheel_{w}': 'wheels' for w in ('fl', 'fr', 'rl', 'rr')}
STRUCTURES = {
    'bottom_structure': ('Bottom deck', 'bottom'),
    'middle_structure': ('Middle deck', 'middle'),
    'top_structure': ('Top deck', 'top'),
}
# Parts the model does not show.
NOT_IN_MODEL: tuple[dict[str, Any], ...] = (
    {'id': 'detection', 'label': 'Object detection',
     'what': 'YOLO on the GPU, on the camera frames.', 'topics': ['/edgetpu/inference']},
    {'id': 'handset', 'label': 'Handset',
     'what': 'FlySky handset. Its receiver feeds the drive board.', 'topics': ['/joy']},
    {'id': 'encoder', 'label': 'Wheel encoder', 'what': 'Counts motor turns for the speed.',
     'topics': ['/encoder/speed']},
)  # fmt: skip


def model_path() -> Path | None:
    from neoracer_ros2_driver import data_root

    return next(iter(sorted(data_root.data_dir('models/car').glob(MODEL_GLOB))), None)


@dataclass
class ModelFile:
    path: Path
    etag: str
    size: int


def model_file() -> ModelFile | None:
    """Return the model with an ETag from its size and modification time."""
    path = model_path()
    if path is None:
        return None
    st = path.stat()
    tag = hashlib.sha1(f'{st.st_size}:{st.st_mtime_ns}'.encode()).hexdigest()[:16]
    return ModelFile(path, f'"{tag}"', st.st_size)


# The power mode comes from `nvpmodel -q`, a process start; the mode changes
# only with `sudo nvpmodel -m`, so one reading serves POWER_MODE_SEC.
POWER_MODE_SEC = 30.0
_power_mode: dict[str, Any] = {}


def power_mode(now: Callable[[], float] = time.monotonic) -> str | None:
    """Return the Jetson power mode name, read at most once per POWER_MODE_SEC."""
    t = now()
    if 'at' not in _power_mode or t - _power_mode['at'] >= POWER_MODE_SEC:
        _power_mode.update(at=t, name=sysinfo.read_power_mode()[0])
    return _power_mode['name']


# Parts that read the 8080 battery summary (/api/battery).
POWER_PARTS = ('battery',)
# Handbook pages left out of the menu; their routes still work.
HIDDEN_PAGES = ('troubleshooting',)


def fetch_about(port_: int | None = None) -> dict[str, Any]:
    return fetch_home('/api/about', port_)


def fetch_home(path: str, port_: int | None = None) -> dict[str, Any]:
    url = f'http://127.0.0.1:{port_ or apps.home_port()}{path}'
    try:
        with urllib.request.urlopen(url, timeout=ABOUT_TIMEOUT_SEC) as r:  # noqa: S310  local page
            return dict(json.loads(r.read()))
    except (OSError, ValueError):
        return {}


def access_point(run: Callable[[list[str]], str] = sysinfo.run_cmd) -> dict[str, str]:
    """SSID and address of the car's access point; never the password."""
    out = run(['nmcli', '-t', '-f', '802-11-wireless.ssid,IP4.ADDRESS', 'connection', 'show',
               AP_CONNECTION])  # fmt: skip
    ap = {'ssid': '', 'ip': ''}
    for line in out.splitlines():
        key, _, value = line.partition(':')
        if key == '802-11-wireless.ssid':
            ap['ssid'] = value
        elif key.startswith('IP4.ADDRESS'):
            ap['ip'] = value.split('/')[0]
    return ap


def calibration_rows() -> list[dict[str, Any]]:
    sys.path.insert(0, str(HERE / 'calibration'))
    import calibrate

    rows = []
    for step, (key, state, detail) in zip(
        calibrate.STEPS, calibrate.status_rows(config_dir()), strict=True
    ):
        rows.append({'key': key, 'label': step.label, 'state': state, 'detail': detail,
                     'values': calibrate.step_values(step)})  # fmt: skip
    return rows


def car_view(about: dict[str, Any] | None = None) -> dict[str, Any]:
    info = car_profile.read_yaml(car_profile.profile_dir() / 'car.yaml')
    dynamics = car_profile.read_yaml(car_profile.param_path('dynamics'))
    return {
        'name': info.get('name') or '',
        'nickname': info.get('nickname') or '',
        'hostname': sysinfo.run_cmd(['hostname']).strip(),
        'ap': access_point(),
        'frames': frames.current() or {},
        'dynamics': dynamics,
        'record': info.get('record') or {},
        'calibration': calibration_rows(),
        'about': about if about is not None else fetch_about(),
        'model': model_path() is not None,
    }


def parse_firmware(text: str) -> dict[str, str]:
    """Return the key=value fields of /controller/firmware, labelled for the page."""
    out = {}
    for field in text.split(','):
        key, sep, value = field.partition('=')
        key = key.strip()
        if sep and key:
            out[FIRMWARE_LABELS.get(key, key)] = value.strip()
    return out


def part_view(
    node: str,
    car: dict[str, Any],
    rates: dict[str, float | None],
    firmware: dict[str, str] | None = None,
) -> dict[str, Any]:
    """Details of one model node, with live rates for its topics."""
    node = ALIASES.get(node, node)
    part = PARTS.get(node)
    if part is None and node in STRUCTURES:
        label, deck = STRUCTURES[node]
        part = Part(label, deck, 'Frame and body parts.', frames='*')
    if part is None:
        extra = next((p for p in NOT_IN_MODEL if p['id'] == node), None)
        if extra is None:
            raise KeyError(node)
        part = Part(extra['label'], '', extra['what'], tuple(extra['topics']))
    view: dict[str, Any] = {
        'id': node,
        'label': part.label,
        'deck': part.deck,
        'what': part.what,
        'topics': [{'topic': t, 'hz': rates.get(t)} for t in part.topics],
        'calibration': [r for r in car['calibration'] if r['key'] in part.calibration],
        'frames': {
            k: v
            for k, v in car['frames'].items()
            if part.frames == '*' or (part.frames and k.startswith(part.frames))
        },
        'record': {k: car['record'].get(k, '') for k in part.record},
    }
    if node == 'drive_board':
        view['firmware'] = firmware or {}
    if node == 'jetson':
        view['system'] = system_view()
    if node in POWER_PARTS:
        view['power'] = power_view(fetch_home('/api/battery').get('battery'))
    return view


def power_view(battery: dict[str, Any] | None) -> dict[str, Any]:
    """Voltage and charge from the 8080 battery summary; the board reads no current."""
    if not battery or battery.get('state') == 'stale' or battery.get('volts') is None:
        return {}
    view: dict[str, Any] = {'Voltage (V)': round(float(battery['volts']), 2)}
    if battery.get('pct') is not None:
        view['Charge (%)'] = battery['pct']
    estimate = battery.get('estimate') or {}
    if estimate.get('minutes_left') is not None:
        view['Time left (min)'] = estimate['minutes_left']
    return view


def system_view() -> dict[str, Any]:
    """Return the Jetson's readings from sysinfo: temperature, clocks, GPU, fan, power, memory."""
    current, maximum = sysinfo.read_arm_clock()
    memory = sysinfo.read_memory() or {}
    return {
        'soc_temp_c': sysinfo.read_soc_temp(),
        'arm_mhz': current,
        'arm_max_mhz': maximum,
        'gpu': sysinfo.read_gpu(),
        'fan': sysinfo.read_fan(),
        'power': sysinfo.read_power_rails().get(sysinfo.INPUT_RAIL),
        'power_mode': power_mode(),
        'memory': memory,
    }


# -- live rates --


class Rates:
    """Arrival counts per topic over RATE_WINDOW_SEC, only for topics a page asked for."""

    def __init__(self, now: Callable[[], float] = time.monotonic) -> None:
        self.now = now
        self._lock = threading.Lock()
        self._arrivals: dict[str, deque[float]] = {}

    def add(self, topic: str) -> None:
        t = self.now()
        with self._lock:
            stamps = self._arrivals.setdefault(topic, deque())
            stamps.append(t)
            while stamps[0] < t - RATE_WINDOW_SEC:
                stamps.popleft()

    def hz(self, topic: str) -> float | None:
        """Return the rate over the samples in the window; None without two recent ones."""
        with self._lock:
            cutoff = self.now() - RATE_WINDOW_SEC
            stamps = [s for s in self._arrivals.get(topic, ()) if s >= cutoff]
        if len(stamps) < 2 or stamps[-1] <= stamps[0]:
            return None
        return (len(stamps) - 1) / (stamps[-1] - stamps[0])

    def clear(self) -> None:
        with self._lock:
            self._arrivals.clear()


class Live:
    """rclpy node that subscribes to the topics of the parts a page is showing."""

    def __init__(self) -> None:
        import rclpy

        self.node = rclpy.create_node('profile_app')
        self.rates = Rates()
        self._lock = threading.Lock()
        self._subs: dict[str, Any] = {}
        self._diag: Any = None
        self._diag_rates: dict[str, float] = {}
        self._fw_sub: Any = None
        self.types: dict[str, str] = {}
        self.firmware: dict[str, str] = {}
        self.gate = webui.IdleGate(IDLE_SEC, lambda: None, self._close)
        threading.Thread(target=self._idle_loop, daemon=True).start()

    def _idle_loop(self) -> None:
        while True:
            time.sleep(1.0)
            with self._lock:
                self.gate.check()

    def watch(self, topics: list[str]) -> dict[str, float | None]:
        """Keep `topics` subscribed while polled; return their rates."""
        with self._lock:
            self.gate.touch()
            wanted = set(topics)
            for topic in list(self._subs):
                if topic not in wanted:
                    self.node.destroy_subscription(self._subs.pop(topic))
            for topic in wanted - set(self._subs):
                if topic in sysinfo.DIAGNOSTIC_RATE_TOPICS:
                    self._watch_diagnostics()
                    continue
                sub = self._subscribe(topic)
                if sub is not None:
                    self._subs[topic] = sub
        out: dict[str, float | None] = {}
        for topic in topics:
            if topic in self._diag_rates:
                out[topic] = self._diag_rates[topic]
            else:
                out[topic] = self.rates.hz(topic)
        return out

    def watch_firmware(self) -> dict[str, str]:
        """Keep /controller/firmware subscribed while polled; return its last reply."""
        with self._lock:
            self.gate.touch()
            if self._fw_sub is None:
                from neoracer_ros2_driver.qos import LATCHED
                from std_msgs.msg import String

                self._fw_sub = self.node.create_subscription(
                    String, FIRMWARE_TOPIC, self._on_firmware, LATCHED
                )
        return dict(self.firmware)

    def _on_firmware(self, msg: Any) -> None:
        self.firmware = parse_firmware(msg.data)

    def _subscribe(self, topic: str) -> Any:
        from rclpy.qos import qos_profile_sensor_data
        from rosidl_runtime_py.utilities import get_message

        types = dict(self.node.get_topic_names_and_types())
        if topic not in types:
            return None
        self.types[topic] = types[topic][0]
        kind = get_message(types[topic][0])
        # Raw: the arrivals are counted, never deserialized, so the camera
        # frames cost no CPU here (the 8080 page counts them the same way).
        return self.node.create_subscription(
            kind, topic, lambda _msg, t=topic: self.rates.add(t), qos_profile_sensor_data, raw=True
        )

    def _watch_diagnostics(self) -> None:
        # The board's 200 Hz topics are not subscribed to; the controller
        # reports their rate in its link report on /diagnostics.
        if self._diag is not None:
            return
        from diagnostic_msgs.msg import DiagnosticArray

        self._diag = self.node.create_subscription(
            DiagnosticArray, '/diagnostics', self._on_diagnostics, 10
        )

    def _on_diagnostics(self, msg: Any) -> None:
        sysinfo.read_diagnostic_rates(msg, self._diag_rates)

    def _close(self) -> None:
        """Drop every subscription; called with the lock held."""
        for sub in self._subs.values():
            self.node.destroy_subscription(sub)
        self._subs.clear()
        if self._diag is not None:
            self.node.destroy_subscription(self._diag)
            self._diag = None
        if self._fw_sub is not None:
            self.node.destroy_subscription(self._fw_sub)
            self._fw_sub = None
        self.firmware = {}
        self._diag_rates.clear()
        self.rates.clear()

    def shutdown(self) -> None:
        with self._lock:
            self._close()
        self.node.destroy_node()


# -- handbook --


def handbook_link(target: str, page: str = 'index') -> str:
    """
    Point a handbook link at its route in this app, relative to the app's address.

    An in-page link (#anchor) names its page too: the page's <base href> is
    the app's address, where a bare #anchor would land on the home page.
    """
    path, _, frag = target.partition('#')
    if not path and frag:
        return f'handbook/{page}#{frag}'
    if path in handbook.LINKED_DOCS:
        path = Path(path).name
    if '://' in target or not path.endswith('.md') or '/' in path:
        return target
    return f'handbook/{path[:-3]}' + (f'#{frag}' if frag else '')


def handbook_menu() -> list[dict[str, str]]:
    """Handbook pages for the menu, index first, hidden pages left out."""
    return [
        {'name': stem, 'title': handbook.render(path.read_text()).title or stem}
        for stem, path in handbook_files().items()
        if stem not in HIDDEN_PAGES
    ]


def handbook_files() -> dict[str, Path]:
    files = {p.stem: p for p in handbook.pages()}
    for doc in handbook.LINKED_DOCS.values():
        if doc.exists():
            files[doc.stem] = doc
    return files


def handbook_view(name: str) -> dict[str, Any] | None:
    files = handbook_files()
    if name not in files:
        return None
    page = handbook.render(
        files[name].read_text(),
        lambda target: handbook_link(target, name),
        lambda src: 'handbook/img/' + Path(src).name,
    )
    return {'name': name, 'title': page.title, 'html': page.html}


# -- server --


# -- setup page --


def load_car_setup() -> Any:
    import car_setup

    return car_setup


# -- page wording --
# The command-line tool keeps its own wording; the page reads the same data.


def field_label(label: str) -> str:
    """Return a setup question's label as the page shows it: no '(label)' notes."""
    note = re.compile(r' \(label(, optional)?\)$')
    return note.sub(lambda m: ' (optional)' if m.group(1) else '', label)


def setup_view() -> dict[str, Any]:
    """Return the Setup page tiles: each step's state, detail, time and questions, by group."""
    cs = load_car_setup()
    car = cs.Car()
    by_key = {step.key: step for step in cs.STEPS}
    groups = []
    for title, keys in cs.STEP_GROUPS:
        steps = []
        for key in keys:
            step = by_key[key]
            done, by, detail = cs.evaluate(car, step)
            fields = [{**f, 'label': field_label(f['label'])} for f in cs.step_fields(car, key)]
            steps.append({
                'key': key, 'title': step.title, 'done': done, 'by': by, 'detail': detail,
                'time': cs.STEP_TIME.get(key, ''), 'fields': fields,
            })  # fmt: skip
        groups.append({'title': title, 'steps': steps})
    return {'groups': groups, 'complete': cs.setup_complete(car.info())}


def setup_argv(step: str, values: dict[str, Any]) -> list[str]:
    """Return the command that runs one step with the popup's answers."""
    cs = load_car_setup()
    keys = {k for _, group in cs.STEP_GROUPS for k in group}
    if step not in keys:
        raise ValueError(f'no step {step!r}')
    argv = [sys.executable, str(CAR_SETUP), step]
    allowed = {f['key'] for f in cs.step_fields(cs.Car(), step)}
    for key, value in values.items():
        if key not in allowed:
            raise ValueError(f'{step} has no field {key!r}')
        text = str(value)
        if '\n' in text or len(text) > 200:
            raise ValueError(f'{key}: one short line')
        argv += ['--set', f'{key}={text}']
    return argv


# -- calibration page --


def load_calibrate() -> Any:
    sys.path.insert(0, str(HERE / 'calibration'))
    import calibrate

    return calibrate


def progress_path() -> Path:
    runtime = Path(f'/run/user/{os.getuid()}')
    folder = runtime if runtime.is_dir() else Path('/tmp')  # noqa: S108
    return folder / 'racecar-cal-progress.jsonl'


def tile_state(state: str, stamp: str, result: dict[str, Any] | None) -> str:
    """
    Return a calibration tile's state.

    valid: calibrated and its check passed after the last write; failed: the
    last check after it failed; unchecked: calibrated with no check since;
    open: not calibrated on this car.
    """
    if state != 'calibrated':
        return 'open'
    if not result or str(result.get('time', '')) < stamp:
        return 'unchecked'
    return 'valid' if result.get('result') in ('PASS', 'WARN') else 'failed'


def calibration_view() -> dict[str, Any]:
    cal = load_calibrate()
    results = (
        car_profile.read_yaml(car_profile.profile_dir() / 'car.yaml').get('calibration') or {}
    )
    steps = []
    for step, (key, state, detail) in zip(cal.STEPS, cal.status_rows(config_dir()), strict=True):
        result = results.get(key)
        # Long lists (the steering table) stay off the tile.
        values = {
            k: v
            for k, v in cal.step_values(step).items()
            if not isinstance(v, list) or len(v) <= 3
        }
        steps.append({
            'key': key, 'label': step.label, 'state': tile_state(state, detail, result),
            'detail': detail, 'result': result, 'check': bool(step.check),
            'optional': step.optional, 'position': step.position, 'values': values,
        })  # fmt: skip
    return {'steps': steps}


def calibration_argv(step: str, mode: str) -> list[str]:
    cal = load_calibrate()
    if step not in cal.STEP_KEYS:
        raise ValueError(f'no step {step!r}')
    if mode == 'check':
        if not next(s for s in cal.STEPS if s.key == step).check:
            raise ValueError(f'{step} has no check')
        return [sys.executable, str(CALIBRATE), 'check', step]
    if mode != 'calibrate':
        raise ValueError(f'no mode {mode!r}')
    return [sys.executable, str(CALIBRATE), step, '--verify']


def read_progress(since: int, path: Path | None = None) -> dict[str, Any]:
    """Return the progress events from line `since` on, and the next line number."""
    path = path or progress_path()
    try:
        lines = path.read_text().splitlines()
    except OSError:
        lines = []
    events = []
    for line in lines[since:]:
        try:
            events.append(json.loads(line))
        except ValueError:
            continue
    return {'events': events, 'next': len(lines)}


# -- checks page --

CHECKS_PAGE = HERE / 'profile_checks.html'
NEORACER_CHECK = HERE / 'neoracer_check.py'
HEALTH = HERE / 'health.py'
# Health steps that need a person moving the car: their own buttons, not in Run all.
GUIDED = ('shake', 'poke')


def load_neoracer_check() -> Any:
    import neoracer_check

    return neoracer_check


def checks_view() -> dict[str, Any]:
    nc = load_neoracer_check()
    return {'parked': list(nc.PARKED), 'health': list(nc.HEALTH), 'guided': list(GUIDED),
            'last': checks_last(nc.read_last())}  # fmt: skip


def checks_argv(names: list[str], run_all: bool, guided: str) -> list[str]:
    """Return the command for one check, a list of checks, Run all, or a guided step."""
    if guided:
        if guided not in GUIDED:
            raise ValueError(f'no guided check {guided!r}')
        return [sys.executable, str(HEALTH), guided]
    nc = load_neoracer_check()
    unknown = [n for n in names if n not in nc.NAMES]
    if unknown:
        raise ValueError(f'no check {", ".join(unknown)}')
    if run_all:
        return [sys.executable, str(NEORACER_CHECK), '--all']
    return [sys.executable, str(NEORACER_CHECK), *names]


class Handler(webui.AppHandler):
    live: Live | None = None
    job = pty_job.PtyJob()
    cache = 'no-store'

    def do_GET(self) -> None:  # noqa: N802
        if self.serve_asset():
            return
        url = urlparse(self.path)
        path = unquote(url.path)
        q = {k: v[0] for k, v in parse_qs(url.query).items()}
        if path in ('/', '/index.html'):
            self.page(PAGE)
        elif path == '/model':
            self._model()
        elif path == '/api/car':
            self.send_json(car_view())
        elif path == '/api/part':
            self._part(q.get('id', ''))
        elif path == '/api/parts':
            self.send_json({'parts': {k: p.label for k, p in PARTS.items()},
                            'aliases': ALIASES,
                            'structures': {k: v[0] for k, v in STRUCTURES.items()},
                            'extra': list(NOT_IN_MODEL)})  # fmt: skip
        elif path == '/setup':
            self.page(SETUP_PAGE)
        elif path == '/api/setup':
            self.send_json({**setup_view(), 'job': self.job.state(int(q.get('since', 0)))})
        elif path == '/calibration':
            self.page(CALIBRATION_PAGE)
        elif path == '/api/calibration':
            self.send_json({**calibration_view(), 'job': self.job.state(int(q.get('since', 0)))})
        elif path == '/api/calibration/progress':
            self.send_json(read_progress(int(q.get('since', 0))))
        elif path == '/checks':
            self.page(CHECKS_PAGE)
        elif path == '/api/checks':
            self.send_json({**checks_view(), 'job': self.job.state(int(q.get('since', 0)))})
        elif path == '/api/setup/job':
            self.send_json(self.job.state(int(q.get('since', 0))))
        elif path == '/api/handbook':
            self.send_json({'pages': handbook_menu()})
        elif path == '/handbook' or path == '/handbook/':
            self.redirect('handbook/index')
        elif path.startswith('/handbook/img/'):
            self._image(path.removeprefix('/handbook/img/'))
        elif path.startswith('/api/handbook/'):
            view = handbook_view(path.removeprefix('/api/handbook/'))
            if view is None:
                self.send(404, b'no such page', 'text/plain')
            else:
                self.send_json(view)
        elif path.startswith('/handbook/'):
            if path.removeprefix('/handbook/') in handbook_files():
                self.page(HANDBOOK_PAGE)
            else:
                self.send(404, b'no such page', 'text/plain')
        else:
            self.send(404, b'not found', 'text/plain')

    def do_POST(self) -> None:  # noqa: N802
        path = urlparse(self.path).path
        # Only a page this app sent may post: a request with no Origin gets
        # 403 too, since nothing here is for a script.
        if not webui.same_origin(self.headers.get('Origin'), self.headers.get('Host')):
            self.send_json({'ok': False, 'message': 'Not allowed from this page.'}, 403)
            return
        try:
            body = self.read_json()
            if path == '/api/setup/run':
                step = str(body.get('step', ''))
                argv = setup_argv(step, dict(body.get('values') or {}))
                if not self.job.start(argv, step):
                    self.send_json({'ok': False, 'message': 'Another step is running.'}, 409)
                    return
                self.send_json({'ok': True})
            elif path == '/api/calibration/run':
                step, mode = str(body.get('step', '')), str(body.get('mode', 'calibrate'))
                argv = calibration_argv(step, mode)
                progress = progress_path()
                if self.job.running:
                    self.send_json({'ok': False, 'message': 'Another step is running.'}, 409)
                    return
                progress.write_text('')
                if not self.job.start(
                    argv, f'{mode}:{step}', {'RACECAR_CAL_PROGRESS': str(progress)}
                ):
                    self.send_json({'ok': False, 'message': 'Another step is running.'}, 409)
                    return
                self.send_json({'ok': True})
            elif path == '/api/checks/run':
                names = [str(n) for n in body.get('names') or []]
                guided = str(body.get('guided', ''))
                argv = checks_argv(names, bool(body.get('all')), guided)
                which = 'all' if body.get('all') else ','.join(names) or 'parked'
                label = f'check:{guided or which}'
                if not self.job.start(argv, label):
                    self.send_json({'ok': False, 'message': 'Another step is running.'}, 409)
                    return
                self.send_json({'ok': True})
            elif path == '/api/setup/input':
                ok = self.job.send(str(body.get('text', '')))
                self.send_json({'ok': ok}, 200 if ok else 409)
            elif path == '/api/setup/stop':
                self.job.stop()
                self.send_json({'ok': True})
            elif path == '/api/setup/done':
                cs = load_car_setup()
                step = str(body.get('step', ''))
                if step not in cs.STEP_KEYS:
                    raise ValueError(f'no step {step!r}')
                cs.mark(cs.Car(), step, 'user')
                self.send_json({'ok': True})
            else:
                self.send(404, b'not found', 'text/plain')
        except (ValueError, TypeError) as exc:
            self.send_json({'ok': False, 'message': str(exc)}, 400)

    def _model(self) -> None:
        model = model_file()
        if model is None:
            self.send(404, b'no model on this car', 'text/plain')
            return
        headers = {'ETag': model.etag}
        if self.headers.get('If-None-Match') == model.etag:
            self.send(304, b'', 'model/gltf-binary', cache='no-cache', headers=headers)
            return
        self.send(200, model.path.read_bytes(), 'model/gltf-binary', cache='no-cache',
                  headers=headers)  # fmt: skip

    def _image(self, name: str) -> None:
        target = (handbook.IMG_DIR / Path(name).name).resolve()
        if target.parent != handbook.IMG_DIR.resolve() or target.suffix != '.png':
            self.send(404, b'not found', 'text/plain')
        elif not target.is_file():
            self.send(404, b'not found', 'text/plain')
        else:
            self.send(200, target.read_bytes(), 'image/png', cache=webui.CACHE_CONTROL)

    def _part(self, node: str) -> None:
        car = car_view()
        try:
            static = part_view(node, car, {})
        except KeyError:
            self.send(404, b'no such part', 'text/plain')
            return
        topics = [t['topic'] for t in static['topics']]
        rates = self.live.watch(topics) if self.live is not None and topics else {}
        firmware = None
        if self.live is not None and static['id'] == 'drive_board':
            firmware = self.live.watch_firmware()
        view = part_view(node, car, rates, firmware)
        if self.live is not None:
            for t in view['topics']:
                t['type'] = self.live.types.get(t['topic'], '')
        self.send_json(view)


def main() -> int:
    import rclpy

    rclpy.init()
    Handler.live = Live()
    print(f'profile: http://0.0.0.0:{port()}', flush=True)
    webui.serve(
        port(), Handler, spin=webui.ros_spinner(Handler.live.node), cleanup=Handler.live.shutdown
    )
    return 0


if __name__ == '__main__':
    sys.exit(main())
