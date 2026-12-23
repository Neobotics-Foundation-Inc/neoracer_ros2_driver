#!/usr/bin/env python3
"""NeoRacer web dashboard on port 8080: the apps page and the node and topic monitor."""

from __future__ import annotations

from collections import deque
from collections.abc import Callable
import http.client
import logging
from pathlib import Path
import shutil
import socket
import subprocess
import sys
import threading
import time
from typing import Any
from urllib.parse import parse_qs, urlparse

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from neoracer_ros2_driver import apps, car_profile, drive_lease, units
from neoracer_ros2_driver.qos import LATCHED, SENSOR_LATEST
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String

# The shared web assets and the host readings live beside this file. It is run
# by path, so its folder goes on the path before they are imported.
sys.path.insert(0, str(Path(__file__).resolve().parent))

import car_setup  # noqa: E402, I100  sibling scripts, after the path insert
import features  # noqa: E402
import overview  # noqa: E402
import sysinfo  # noqa: E402
import webui  # noqa: E402

# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------

PORT = apps.home_port()

# Home page apps, from config/apps.yaml (neoracer_ros2_driver/apps.py). Core
# apps start at boot, except Terminal, which starts when opened. The lab
# dashboards start when opened and stop with Clear apps, through
# `sudo -n systemctl` and the sudoers drop-in /etc/sudoers.d/neoracer.
# `exclusive` apps publish /drive, so one runs at a time. `needs` names what an
# app reads: the camera, or inference, which turns the camera on too.
APPS: list[dict[str, Any]] = apps.all_apps()

# fmt: off
# Features: parts of the car that cost CPU and can be turned off. The camera
# and detections are teleop subsystems (scripts/features.py); changing one
# restarts teleop. Autonomy is its own unit, started from the map viewer.
FEATURES: list[dict[str, Any]] = [
    {'id': 'camera', 'name': 'Camera', 'icon': 'camera',
     'desc': 'USB camera'},
    {'id': 'detections', 'name': 'Detections', 'icon': 'target',
     'desc': 'YOLO object detection'},
    {'id': 'autonomy', 'name': 'Autonomy', 'icon': 'radar',
     'desc': 'Mapping or localization'},
]
# fmt: on
TELEOP_UNIT = units.service(units.TELEOP)
AUTONOMY_UNIT = units.service(units.AUTONOMY)
MAP_TOOL = [sys.executable, str(Path(__file__).resolve().parent / 'neoracer_map.py')]
MAP_TOOL_TIMEOUT_SEC = 180.0
# Time for the sensors to come up after a teleop restart before autonomy resumes.
TELEOP_SETTLE_SEC = 10.0
READY_TIMEOUT_SEC = 1.0
SYSTEMCTL_TIMEOUT_SEC = 30.0
RATE_WINDOW_SEC = 3.0
# The drive lease held for a student program (drive_lease.ProgramWatch): the
# tick that keeps it, and how often the graph is read for the library's node.
PROGRAM_TICK_SEC = drive_lease.REFRESH_SEC
PROGRAM_GRAPH_SEC = 1.0
MAPVIEW_PORT = apps.port('mapview')
# /autonomy/status arrives at 1 Hz; older than this, the node has stopped.
AUTONOMY_STALE_SEC = 5.0
# The Data, Junction and Throttling chips.
SYSTEM_HEALTH_REFRESH_SEC = 15.0
# The network pill: NetworkManager and `ip` are read this often while a page polls.
NETWORK_REFRESH_SEC = 15.0
# Rates, nodes, and app states are measured only while a page polls: the rate
# subscriptions wake the process for every message, a large share of a core.
# They stop VIEW_IDLE_SEC after the last request.
VIEW_IDLE_SEC = 15.0
MONITOR_PERIOD_SEC = 3.0

# `supervised`: the watchdog restarts this node. A card whose topic has no
# publisher reads not detected either way; a subsystem teleop was launched
# without reads Off.
MONITORED: dict[str, dict[str, Any]] = {
    'controller': {'topic': '/imu/fused', 'label': 'ESP32 (IMU/odom/joy)', 'supervised': True},
    'throttle': {'topic': '/motor', 'label': 'Throttle', 'supervised': True},
    'mux': {'topic': '/mux_out', 'label': 'Mux', 'supervised': True},
    'gamepad': {'topic': '/gamepad_drive', 'label': 'Gamepad', 'supervised': True},
    'odom': {'topic': '/odom', 'label': 'Odometry', 'supervised': False},
    'joy': {'topic': '/joy', 'label': 'FlySky RC (/joy)', 'supervised': False},
    'lidar': {'topic': '/scan', 'label': 'Lakibeam lidar', 'supervised': True},
    'camera': {'topic': '/camera/color', 'label': 'USB camera', 'supervised': True},
    # Off at boot (scripts/features.py). The watchdog does not restart it, and
    # with it turned on, a car without `racecar setup ml` shows it as not
    # detected.
    'inference': {'topic': '/edgetpu/inference', 'label': 'YOLO inference', 'supervised': False},
}

# Subscribed to and counted by the dashboard, without deserializing a message.
RATE_TOPICS = [
    '/motor',
    '/mux_out',
    '/joy',
    '/scan',
    '/camera/color',
    '/edgetpu/inference',
]
# Every topic in the rates table; the 200 Hz board topics take the state
# frame rate from the controller's link report on /diagnostics
# (sysinfo.DIAGNOSTIC_RATE_TOPICS), so the page holds no subscription on them.
DISPLAY_RATE_TOPICS = [
    *RATE_TOPICS,
    '/imu/fused',
    '/odom',
]
# A parse failure or a reconnect keeps the Link chip yellow this long.
LINK_PROBLEM_HOLD_SEC = 60.0
LINK_STALE_SEC = 5.0

log = logging.getLogger('dashboard')

# ---------------------------------------------------------------------------
# Status collection (cached, background-refreshed)
# ---------------------------------------------------------------------------

_status_lock = threading.Lock()
_latest_status: dict[str, Any] = {
    'timestamp': '',
    'nodes': {},
    'node_list': [],
    'topic_list': [],
    'rates': {},
    'system_health': {},
    'watchdog_log': [],
    'log_dir': str(Path.home() / 'logs' / 'latest'),
    'autonomy': {},
    'apps': [],
    'network': [],
}
_monitor_running = True


# ---------------------------------------------------------------------------
# Rate measurement via rclpy subscriptions
# ---------------------------------------------------------------------------


class _RateSampler(Node):
    """Holds one BEST_EFFORT subscription per RATE_TOPICS entry and tracks arrivals."""

    def __init__(self, topics: list[str], window_sec: float = RATE_WINDOW_SEC) -> None:
        super().__init__('racecar_dashboard')
        self._window = window_sec
        self._stamps: dict[str, deque[float]] = {t: deque() for t in topics}
        self._lock = threading.Lock()
        # Subscriptions need a concrete message type, so attach_subscriptions()
        # creates each one once the topic and its type appear on the graph.
        self._qos = SENSOR_LATEST
        self._topics = list(topics)
        self._subs: dict[str, Any] = {}
        self.attached_at: float | None = None
        # The rates a publisher reports on /diagnostics, by topic, with when
        # each last arrived, and the controller's link report: one small
        # message a second, so the subscription stays while no page is open.
        self._diagnostic_rates: dict[str, float] = {}
        self._diagnostic_last_update: dict[str, float] = {}
        self._link: tuple[dict[str, float], float] | None = None
        self._link_problem_at: float | None = None
        self._diagnostics_sub = self.create_subscription(
            DiagnosticArray, '/diagnostics', self._record_diagnostics, 10
        )
        # 1 Hz and latched: the autonomy card costs one small message a second.
        self._autonomy: tuple[dict[str, str], float] | None = None
        latched = LATCHED
        self._autonomy_sub = self.create_subscription(
            DiagnosticStatus, '/autonomy/status', self._record_autonomy, latched
        )
        # 1 Hz and latched too: the battery guard's level.
        self._estimate: tuple[dict[str, str], float] | None = None
        self._estimate_sub = self.create_subscription(
            DiagnosticStatus, '/battery/estimate', self._record_estimate, latched
        )
        # The pack voltage as (volts, monotonic stamp), kept while no page is
        # open so the history has no gaps. None until the first /battery/state
        # message; pre-V1.1 firmware never sends one.
        self._battery: tuple[float, float] | None = None
        self._battery_sub = self.create_subscription(
            BatteryState, '/battery/state', self._record_battery, 10
        )
        # Latched as the controller publishes it, so this server reads the
        # board's firmware version even when it starts after teleop. None
        # until the board has answered; the footer draws nothing until then.
        self._firmware: str | None = None
        self._firmware_sub = self.create_subscription(
            String, '/controller/firmware', self._record_firmware, latched
        )
        # Programs on a library that takes no lease (drive_lease.ProgramWatch).
        self._program = drive_lease.ProgramWatch()
        self._program_seen = False
        self.create_timer(PROGRAM_TICK_SEC, self._watch_program)
        self.create_timer(PROGRAM_GRAPH_SEC, self._find_program)

    def _find_program(self) -> None:
        found = self.get_publishers_info_by_topic('/drive')
        self._program_seen = any(i.node_name == drive_lease.PROGRAM_NODE for i in found)

    def _watch_program(self) -> None:
        self._program.tick(self._program_seen)

    def _record(self, topic: str) -> None:
        now = time.monotonic()
        with self._lock:
            dq = self._stamps[topic]
            dq.append(now)
            cutoff = now - self._window
            while dq and dq[0] < cutoff:
                dq.popleft()

    def _record_diagnostics(self, msg: DiagnosticArray) -> None:
        updates: dict[str, float] = {}
        sysinfo.read_diagnostic_rates(msg, updates)
        if not updates:
            return
        now = time.monotonic()
        link = sysinfo.read_link_status(msg)
        with self._lock:
            if link is not None:
                self._link = (link, now)
                if link.get('level', 0) >= 1:
                    self._link_problem_at = now
            self._diagnostic_rates.update(updates)
            for topic in updates:
                self._diagnostic_last_update[topic] = now

    def _record_battery(self, msg: BatteryState) -> None:
        self._battery = (float(msg.voltage), time.monotonic())
        _battery_history.add(time.time(), float(msg.voltage))

    def battery(self) -> tuple[float, float] | None:
        """Return the latest (volts, age in seconds), or None before the first reading."""
        if self._battery is None:
            return None
        volts, stamp = self._battery
        return volts, time.monotonic() - stamp

    def _record_firmware(self, msg: String) -> None:
        with self._lock:
            self._firmware = msg.data or None

    def firmware(self) -> str | None:
        """Return the board's firmware payload as the controller latched it, or None."""
        with self._lock:
            return self._firmware

    def _record_autonomy(self, msg: DiagnosticStatus) -> None:
        values = {kv.key: kv.value for kv in msg.values}
        with self._lock:
            self._autonomy = (values, time.monotonic())

    def _record_estimate(self, msg: DiagnosticStatus) -> None:
        values = {kv.key: kv.value for kv in msg.values}
        with self._lock:
            self._estimate = (values, time.monotonic())

    def estimate(self) -> tuple[dict[str, str] | None, float | None]:
        """Return the last /battery/estimate values and their age in seconds."""
        with self._lock:
            if self._estimate is None:
                return None, None
            values, at = self._estimate
            return dict(values), time.monotonic() - at

    def link(self) -> tuple[dict[str, float] | None, float | None, float | None]:
        """Return the last ESP32 link report, its age, and the age of its last problem."""
        with self._lock:
            now = time.monotonic()
            problem = None if self._link_problem_at is None else now - self._link_problem_at
            if self._link is None:
                return None, None, problem
            report, at = self._link
            return dict(report), now - at, problem

    def autonomy(self) -> tuple[dict[str, str] | None, float | None]:
        """Return the last /autonomy/status values and their age in seconds."""
        with self._lock:
            if self._autonomy is None:
                return None, None
            values, at = self._autonomy
            return dict(values), time.monotonic() - at

    def attach_subscriptions(self) -> None:
        """Resolve each topic's type and create a subscription. Re-runnable; idempotent."""
        names_types = dict(self.get_topic_names_and_types())
        for topic in self._topics:
            if topic in self._subs:
                continue
            types = names_types.get(topic)
            if not types:
                continue
            try:
                msg_module, msg_name = types[0].rsplit('/', 1)
                pkg = msg_module.split('/')[0]
                module = __import__(f'{pkg}.msg', fromlist=[msg_name])
                msg_cls = getattr(module, msg_name)
            except (ValueError, ImportError, AttributeError) as exc:
                log.debug('Skipping %s: %s', topic, exc)
                continue
            self._subs[topic] = self.create_subscription(
                msg_cls, topic, self._arrival_callback(topic), self._qos, raw=True
            )
            if self.attached_at is None:
                self.attached_at = time.monotonic()

    def detach_subscriptions(self) -> None:
        """Drop the rate subscriptions and their counts until the next attach."""
        for sub in self._subs.values():
            self.destroy_subscription(sub)
        self._subs.clear()
        with self._lock:
            for dq in self._stamps.values():
                dq.clear()
        self.attached_at = None

    def warming(self) -> bool:
        """Return True until the rate window has filled since the subscriptions opened."""
        return self.attached_at is None or time.monotonic() - self.attached_at < self._window

    def _arrival_callback(self, topic: str) -> Callable[[Any], None]:
        return lambda _msg: self._record(topic)

    def measure_hz(self, topic: str) -> float | None:
        """
        Return the rate (Hz) for a topic, or None when no data.

        The board's 200 Hz topics are read from the controller's link report
        on /diagnostics; the rest are measured from arrival timestamps over
        the window.
        """
        with self._lock:
            if topic in sysinfo.DIAGNOSTIC_RATE_TOPICS:
                now = time.monotonic()
                last_update = self._diagnostic_last_update.get(topic)
                if last_update is None or now - last_update > self._window:
                    return None
                return self._diagnostic_rates[topic]
            dq = self._stamps.get(topic)
            if dq is None:
                return None
            now = time.monotonic()
            cutoff = now - self._window
            while dq and dq[0] < cutoff:
                dq.popleft()
            if len(dq) < 2:
                return None
            return len(dq) / self._window

    def topic_list(self) -> list[tuple[str, list[str]]]:
        return sorted(self.get_topic_names_and_types(), key=lambda x: x[0])

    def node_list(self) -> list[str]:
        return sorted(f'/{n}' if not n.startswith('/') else n for n in self.get_node_names())


_sampler: _RateSampler | None = None
# The System Health page's sensor panels (overview.Overview once main() runs),
# and its history charts: the battery voltage from /battery/state, the junction
# temperature and memory in use from the monitor loop.
_overview: Any = None
_battery_history = overview.History()
_system_history = overview.History()


def _measure_hz(topic: str) -> float | None:
    """Return arrival rate (Hz) for a topic from the rclpy sampler, or None."""
    sampler = _sampler
    if sampler is None:
        return None
    return sampler.measure_hz(topic)


def _count_publishers(topic: str) -> int:
    sampler = _sampler
    if sampler is None:
        return 0
    try:
        return sampler.count_publishers(topic)
    except Exception:  # noqa: BLE001  a graph query during shutdown
        return 0


def _get_topic_list() -> list[str]:
    sampler = _sampler
    if sampler is None:
        return []
    return [name for name, _types in sampler.topic_list()]


def _get_node_list() -> list[str]:
    sampler = _sampler
    if sampler is None:
        return []
    return sampler.node_list()


WATCHDOG_LOG = Path.home() / 'logs' / 'latest' / 'watchdog.log'
# Byte offset of the last Clear, beside the log of this teleop session.
WATCHDOG_CLEARED = WATCHDOG_LOG.with_name('watchdog.cleared')


def _cleared_offset(size: int) -> int:
    try:
        offset = int(WATCHDOG_CLEARED.read_text().strip() or 0)
    except (OSError, ValueError):
        return 0
    # A shorter log is a new file, so an old mark does not apply.
    return offset if offset <= size else 0


def _read_watchdog_tail(n: int = 10, max_bytes: int = 4096) -> list[str]:
    """Return the last n lines of the watchdog log after the last Clear."""
    try:
        with open(WATCHDOG_LOG, 'rb') as f:
            f.seek(0, 2)
            size = f.tell()
            f.seek(max(_cleared_offset(size), size - max_bytes))
            tail = f.read()
    except OSError:
        return []
    return tail.decode(errors='replace').splitlines()[-n:]


def clear_watchdog_log() -> tuple[bool, str]:
    """Hide the lines logged so far; the file itself is kept."""
    try:
        size = WATCHDOG_LOG.stat().st_size
    except OSError:
        return True, 'Log is empty.'
    try:
        WATCHDOG_CLEARED.write_text(f'{size}\n')
    except OSError as exc:
        return False, str(exc)
    return True, 'Log cleared.'


# Junction temperature bands (C), the same as `racecar status` and the System
# Health page. The Orin throttles near 95 C, so warm and hot warn well before.
TEMP_OK_C = 70.0
TEMP_HIGH_C = 85.0
# The data root reads low below this much free space.
DATA_WARN_FREE_GB = 10


def health(label: str, status: str, detail: str, word: str = '') -> dict[str, str]:
    """
    Return one health card: its status (card color), detail, and problem word.

    The page writes the word only for a problem, as the System Health page
    does, and keeps the detail for the card's lines and its tooltip.
    """
    return {'label': label, 'status': status, 'detail': detail, 'word': word}


def temperature_health(celsius: float | None) -> dict[str, str]:
    """Map the junction temperature to a health card; only HOT is a fault."""
    label = 'Junction temperature'
    if celsius is None:
        return health(label, 'stale', 'No reading', 'No reading')
    if celsius < TEMP_OK_C:
        return health(label, 'healthy', f'{celsius:.1f} C')
    if celsius < TEMP_HIGH_C:
        return health(label, 'stale', f'{celsius:.1f} C', 'Warm')
    return health(label, 'dead', f'{celsius:.1f} C', 'HOT')


def data_root_health(temp: float | None = None) -> dict[str, str]:
    """
    Report where the car's data goes, its free space and the drive's temperature.

    Missing or read-only is a fault. `temp` is the drive's hwmon reading,
    None on the car's kernel, which exposes none.
    """
    from neoracer_ros2_driver import data_root

    label = 'Data root'
    root = data_root.current()[0]
    try:
        free = shutil.disk_usage(root).free / 1e9 if root.is_dir() else None
    except OSError:
        free = None
    if free is None:
        return health(label, 'dead', f'{root} missing', 'Missing')
    detail = f'{root}, {free:.0f} GB free'
    if data_root.session_problem():
        return health(label, 'dead', f'{detail}, not writable', 'Not writable')
    if temp is not None:
        detail += f', {temp:.0f} \u00b0C'
        if temp >= sysinfo.NVME_TEMP_FAIL_C:
            return health(label, 'dead', detail, 'Drive too hot')
    if free < DATA_WARN_FREE_GB:
        return health(label, 'stale', detail, 'Low space')
    if temp is not None and temp >= sysinfo.NVME_TEMP_WARN_C:
        return health(label, 'stale', detail, 'Drive hot')
    return health(label, 'healthy', detail)


def link_view(
    report: dict[str, float] | None, age: float | None, problem_age: float | None
) -> dict[str, str]:
    """
    Return the Link chip: the controller's ESP32 link report.

    Yellow for a minute after a parse failure, a reconnect or a gap over the
    stall mark; red with no report or no frames.
    """
    label = 'ESP32 link'
    if report is None or age is None or age > LINK_STALE_SEC:
        return health(label, 'dead', 'No reading', 'No reading')
    rate = report.get('rate_hz', 0.0)
    totals = [
        (int(report.get('parse_failures', 0)), 'parse failure'),
        (int(report.get('unknown_lines', 0)), 'unknown line'),
        (int(report.get('reconnects', 0)), 'reconnect'),
    ]
    seen = [f'{n} {what}{"" if n == 1 else "s"}' for n, what in totals if n]
    detail = f'{rate:.0f} Hz. ' + (
        f'Since teleop started: {", ".join(seen)}' if seen else 'No parse failures'
    )
    if report.get('level', 0) >= 2 or rate < 1:
        return health(label, 'dead', detail, 'No frames')
    if problem_age is not None and problem_age < LINK_PROBLEM_HOLD_SEC:
        return health(label, 'stale', detail, 'Frames lost')
    return health(label, 'healthy', detail)


def throttle_health(flags: int | None, active: list[str]) -> dict[str, str]:
    """
    Report the SoC's over-current throttling since boot.

    The counters only grow until a reboot, so a count is a past event and
    reads Check, as in `racecar status`.
    """
    label = 'Throttling'
    if flags is None:
        return health(label, 'stale', 'No over-current counters', 'No reading')
    if not flags:
        return health(label, 'healthy', 'None since boot')
    return health(label, 'stale', '; '.join(active), 'Has occurred')


def _collect_system_health() -> dict[str, dict[str, str]]:
    """Slow-refresh diagnostics: the data root, the junction temperature, throttling."""
    return {
        'data': data_root_health(sysinfo.read_nvme_temp()),
        'temperature': temperature_health(sysinfo.read_soc_temp()),
        'throttling': throttle_health(*sysinfo.read_throttled()),
    }


# 3S LiPo bands: full 12.6 V, low warning 11.1 V, cutoff 10.8 V.
BATTERY_V_LOW = 11.1
BATTERY_V_MIN = 10.8
BATTERY_V_MAX = 12.6
BATTERY_STALE_SEC = 15.0
# neoracer-battery-guard publishes /battery/estimate at 1 Hz; older than this
# it has stopped, and the page shows no estimate.
ESTIMATE_STALE_SEC = 5.0


def estimate_view(values: dict[str, str] | None, age: float | None) -> dict[str, Any] | None:
    """Return the battery guard's /battery/estimate for the page, or None when it is stale."""
    if values is None or age is None or age > ESTIMATE_STALE_SEC:
        return None

    def num(key: str) -> float | None:
        try:
            return float(values.get(key, ''))
        except ValueError:
            return None

    return {
        'level': values.get('level', 'ok'),
        'minutes_left': num('minutes_left'),
        'power_w': num('power_w'),
        'soc': num('soc'),
    }


def _battery_host(estimate: dict[str, Any] | None = None) -> dict[str, Any] | None:
    """
    Battery reading for /api/host and the apps page, or None before the first reading.

    volts, percent, age and state from the pack voltage, and the battery
    guard's estimate when the caller passes one.
    """
    sampler = _sampler
    reading = sampler.battery() if sampler is not None else None
    if reading is None:
        return None
    volts, age = reading
    pct = min(1.0, max(0.0, (volts - BATTERY_V_MIN) / (BATTERY_V_MAX - BATTERY_V_MIN)))
    if age > BATTERY_STALE_SEC:
        state = 'stale'
    elif volts < BATTERY_V_MIN:
        state = 'charge'
    elif volts < BATTERY_V_LOW:
        state = 'low'
    else:
        state = 'ok'
    return {
        'volts': round(volts, 2),
        'pct': round(pct * 100),
        'age_s': round(age, 1),
        'state': state,
        'estimate': estimate,
    }


def current_battery() -> dict[str, Any] | None:
    """Return the battery reading with the guard's estimate, for /api/status and /api/battery."""
    estimate = estimate_view(*(_sampler.estimate() if _sampler else (None, None)))
    return _battery_host(estimate)


def car_label(host: str, nickname: str) -> str:
    """Return the car as the footer names it: `neoracer-7 (Bill)`, or the hostname alone."""
    return f'{host} ({nickname})' if nickname else host


def about_view(firmware: str | None) -> dict[str, Any]:
    """
    Return the page footer's car and versions: the driver, and the firmware the controller read.

    `firmware` is the payload on /controller/firmware (`ProjectVer=<build>,
    Proto=<version>`), passed through as a string; the footer derives its
    short form. None, never a word, until the board has answered.
    """
    nickname = str(car_profile.car_info().get('nickname') or '').strip()
    return {
        'driver': webui.driver_version(),
        'firmware': firmware or None,
        'car': car_label(socket.gethostname(), nickname),
    }


NETWORK_KINDS = {'ethernet': 'Ethernet', 'wifi': 'WiFi'}


def _cmd(argv: list[str], run: Callable[..., Any]) -> str:
    try:
        r = run(argv, capture_output=True, text=True, timeout=3)
    except (OSError, subprocess.TimeoutExpired):
        return ''
    return r.stdout if r.returncode == 0 else ''


def network_view(run: Callable[..., Any] = subprocess.run) -> list[dict[str, str]]:
    """
    Return one row per Ethernet and WiFi interface for the 8080 network pill.

    Each row: device, kind (Ethernet, WiFi, Access point), state
    (connected or NetworkManager's state), network (SSID or connection
    name), and address (IPv4 with prefix, or '').
    """
    addresses: dict[str, str] = {}
    for line in _cmd(['ip', '-4', '-o', 'addr'], run).splitlines():
        parts = line.split()
        if len(parts) >= 4 and parts[1] not in addresses:
            addresses[parts[1]] = parts[3]
    rows = []
    devices = _cmd(['nmcli', '-t', '-f', 'DEVICE,TYPE,STATE,CONNECTION', 'device'], run)
    for line in devices.splitlines():
        device, kind, state, connection = (line.split(':', 3) + ['', '', ''])[:4]
        if kind not in NETWORK_KINDS:
            continue
        label, network = NETWORK_KINDS[kind], connection
        if kind == 'wifi' and connection:
            mode, _, ssid = _cmd(
                [
                    'nmcli',
                    '-g',
                    '802-11-wireless.mode,802-11-wireless.ssid',
                    'con',
                    'show',
                    connection,
                ],
                run,
            ).partition('\n')
            network = ssid.strip() or connection
            if mode.strip() == 'ap':
                label = 'Access point'
        rows.append(
            {
                'device': device,
                'kind': label,
                'state': 'connected' if state.startswith('connected') else state,
                'network': network,
                'address': addresses.get(device, ''),
            }
        )
    return rows


def clock_view(now: float) -> dict[str, Any]:
    """Return the car's time, UTC offset, and zone name, so the page shows the car's clock."""
    local = time.localtime(now)
    return {'epoch': now, 'utc_offset': float(local.tm_gmtoff), 'zone': local.tm_zone}


def lab_origin(origin: str | None, host: str | None) -> str | None:
    """
    Return `origin` when an app page on this car (its own port) may read this server's JSON.

    /api/battery, /api/about, /api/driver and /api/camera.jpg answer such a page with the
    CORS header.
    """
    return webui.sibling_origin(origin, host, (a['port'] for a in APPS))


# Battery state -> (card status, problem word). Below 10.8 V the board has
# stopped the motor; the guard's own words, Low battery and Charge now, are
# on the page's badge and banner.
BATTERY_VIEW = {
    'ok': ('healthy', ''),
    'low': ('stale', 'Low'),
    'charge': ('dead', 'Empty'),
    'stale': ('stale', 'No reading'),
}


def _battery_card() -> dict[str, str] | None:
    """Battery card for system_health, or None before the first reading."""
    battery = _battery_host()
    if battery is None:
        return None
    status, word = BATTERY_VIEW[battery['state']]
    if battery['state'] == 'stale':
        detail = f'No reading for {battery["age_s"]:.0f} s'
    else:
        detail = f'{battery["volts"]:.1f} V ({battery["pct"]}%)'
    return health('Battery (3S pack)', status, detail, word)


# Watchdog states that change a card; healthy and starting leave the
# topic-based status alone. A node launched off reads Off, as on the System
# Health page.
WATCHDOG_VIEW = {
    'gave_up': ('dead', 'Watchdog gave up. Replug the device or restart teleop'),
    'no_device': ('stale', 'Device not connected'),
    'restarting': ('stale', 'Watchdog restarting'),
    'disabled': ('off', 'Turned off'),
}


def watchdog_view(status: str, watched: dict[str, Any] | None) -> tuple[str, str]:
    """Return (card status, detail) after applying the watchdog's state for a node."""
    if not watched or watched.get('state') not in WATCHDOG_VIEW:
        return status, ''
    view_status, detail = WATCHDOG_VIEW[watched['state']]
    if watched['state'] == 'restarting':
        detail += f" ({watched.get('restarts', 0)})"
    return view_status, detail


def autonomy_view(values: dict[str, str] | None, age: float | None) -> dict[str, Any]:
    """
    Card for the autonomy service: status (card color), headline, and detail lines.

    healthy: localized; stale: running but not localized; dead: status stopped
    arriving without the node saying it stopped; off: stopped.
    """
    if values is None or values.get('mode') in (None, '', 'off'):
        return {
            'status': 'off',
            'headline': 'Stopped',
            'lines': ['Start mapping or load a map in the Mapper.'],
            'port': MAPVIEW_PORT,
        }
    mode, name = values.get('mode', ''), values.get('map')
    headline = f'{mode.capitalize()} on {name}' if name else f'{mode.capitalize()}. No map'
    if mode == 'localization' and values.get('localizer'):
        headline += f" ({values['localizer']})"
    if age is not None and age > AUTONOMY_STALE_SEC:
        return {
            'status': 'dead',
            'headline': headline,
            'lines': [f'No status for {age:.0f} s.'],
            'port': MAPVIEW_PORT,
        }
    localized = values.get('localized') == 'true'
    lines = ['Localized' if localized else 'Not localized']
    if mode == 'localization' and values.get('scan_fit'):
        lines.append(f"Scan fit {float(values['scan_fit']):.0%}")
    if mode == 'localization' and values.get('pose_sd_m'):
        sd = f"{float(values['pose_sd_m']):.2f} m, {float(values.get('pose_sd_deg') or 0):.0f} deg"
        lines.append(f'Spread {sd}')
    if mode == 'mapping':
        last = values.get('last_save')
        lines.append(f'Saved {last}' if last else 'Not saved')
    return {
        'status': 'healthy' if localized else 'stale',
        'headline': headline,
        'lines': lines,
        'port': MAPVIEW_PORT,
    }


def unit_states(units: list[str], run: Callable[..., Any] = subprocess.run) -> dict[str, str]:
    """Return systemctl is-active for each unit: active, inactive, failed, activating, ..."""
    try:
        out = run(['systemctl', 'is-active', *units], capture_output=True, text=True, timeout=5)
    except (OSError, subprocess.TimeoutExpired):
        return dict.fromkeys(units, 'unknown')
    lines = out.stdout.split()
    return {u: (lines[i] if i < len(lines) else 'unknown') for i, u in enumerate(units)}


def app_list(states: dict[str, str]) -> list[dict[str, Any]]:
    return [
        {**app, 'state': states.get(app['unit'], 'unknown') if app['unit'] else 'unavailable'}
        for app in APPS
    ]


def _app_units() -> list[str]:
    return [a['unit'] for a in APPS if a['unit']]


# A request the page sends only when it is out of date is answered with this.
RELOAD = 'Reload the page.'


def setup_view() -> dict[str, Any] | None:
    """
    Return whether `racecar setup car` is complete and its open steps (car.yaml).

    The page shows how many steps are open and nothing locks on them. Upstream's
    page keeps every app outside Core closed until setup is complete; the
    NeoRacer's opens every app whatever car.yaml holds. A car.yaml that does
    not parse gives None, and the page shows no note.
    """
    try:
        info = car_profile.car_info()
        return {'complete': car_setup.setup_complete(info), 'open': car_setup.open_steps(info)}
    except Exception:  # noqa: BLE001  a hand-edited car.yaml must not stop /api/status
        return None


def driver_view() -> dict[str, Any] | None:
    """Return who holds the drive lease (name, share), or None."""
    found = drive_lease.holder()
    return None if found is None else {'name': found.name, 'share': found.share}


def program_driving() -> str:
    """Return why a driving app may not open: something that is not an app drives, or ''."""
    found = drive_lease.holder()
    names = {a['name'] for a in APPS}
    return drive_lease.refused(found) if found and found.name not in names else ''


def open_app(target: str, run: Callable[..., Any] = subprocess.run) -> tuple[bool, str]:
    """
    Start `target` if it is not running.

    An exclusive app first stops the other exclusive one and a running
    autonomy run (a mapping run is saved first); the page asks the user before
    calling this. It does not open while something that is not an app holds
    the drive lease (a program or a calibration drive).
    """
    app = next((a for a in APPS if a['id'] == target), None)
    if app is None:
        return False, RELOAD
    if app['unit'] is None:
        return False, f'{app["name"]} is not available.'
    if app['exclusive']:
        live = ('active', 'activating')
        busy = program_driving()
        if busy and unit_states([app['unit']], run)[app['unit']] not in live:
            return False, busy
        if (
            unit_states([app['unit']], run)[app['unit']] not in live
            and unit_states([AUTONOMY_UNIT], run)[AUTONOMY_UNIT] in live
        ):
            mapping = last_run().get('mode') == 'mapping'
            autonomy_action('save-stop' if mapping else 'stop', run)
            if unit_states([AUTONOMY_UNIT], run)[AUTONOMY_UNIT] in live:
                return False, 'Could not stop autonomy.'
        return activate(target, run)
    if unit_states([app['unit']], run)[app['unit']] in ('active', 'activating'):
        return True, f'{app["name"]} is running.'
    if not app['startable']:
        return False, f'Could not start {app["name"]}.'
    error = _systemctl('start', app['unit'], run)
    if error:
        log.warning('Starting %s: %s', app['unit'], error)
        return False, f'Could not start {app["name"]}.'
    return True, f'{app["name"]} started.'


# Units started at boot (neoracer_ros2_driver/units.py); Clear apps leaves them running.
CORE_UNITS = frozenset(units.CORE)


def clear_apps(run: Callable[..., Any] = subprocess.run) -> tuple[bool, str]:
    """Stop every running app not started at boot to free CPU; the boot apps keep running."""
    units = [a['unit'] for a in APPS if a['unit'] and a['unit'] not in CORE_UNITS]
    states = unit_states(units, run)
    failed = False
    for unit in units:
        if states.get(unit) in ('active', 'activating'):
            error = _systemctl('stop', unit, run)
            if error:
                log.warning('Stopping %s: %s', unit, error)
                failed = True
    # The tiles show the result; only a failure has words.
    return (False, 'Could not stop the apps.') if failed else (True, '')


def unit_file(unit: str) -> str:
    """Return the unit's full name, the form the sudoers file lists."""
    return unit if unit.endswith('.service') else f'{unit}.service'


def systemctl_argv(verb: str, unit: str) -> list[str]:
    """
    Return the command that starts, stops or restarts one unit.

    /etc/sudoers.d/neoracer lets the racecar user run exactly this for each
    neoracer-* unit by its full name, with no password. -n makes sudo fail at
    once when the file is missing, instead of waiting for a password.
    """
    return ['sudo', '-n', 'systemctl', verb, unit_file(unit)]


def _systemctl(verb: str, unit: str, run: Callable[..., Any]) -> str:
    """Run one unit's systemctl command through sudo; return '' or a short error."""
    argv = systemctl_argv(verb, unit)
    try:
        r = run(argv, capture_output=True, text=True, timeout=SYSTEMCTL_TIMEOUT_SEC)
    except (OSError, subprocess.TimeoutExpired) as exc:
        return str(exc)
    if r.returncode == 0:
        return ''
    stderr = (r.stderr or '').strip()
    if 'password is required' in stderr or 'not allowed to execute' in stderr:
        return f'No permission to {verb} {argv[-1]}. Run: racecar service install'
    return stderr.splitlines()[-1] if stderr else f'{verb} failed'


def app_ready(port: int, timeout: float = READY_TIMEOUT_SEC) -> bool:
    """Return True once the app's web server answers on localhost."""
    conn = http.client.HTTPConnection('127.0.0.1', port, timeout=timeout)
    try:
        conn.request('GET', '/')
        # The whole answer, so the app finishes its write. A connection closed
        # with the page unread cuts the app off mid-write, and Python's
        # http.server prints a traceback in the app's journal for it.
        conn.getresponse().read()
        return True
    except (OSError, http.client.HTTPException):
        return False
    finally:
        conn.close()


def activate(target: str, run: Callable[..., Any] = subprocess.run) -> tuple[bool, str]:
    """Make `target` the one running exclusive app, or stop them all for 'none'."""
    labs = {a['id']: a['unit'] for a in APPS if a['exclusive']}
    if target != 'none' and target not in labs:
        return False, RELOAD
    names = {a['id']: a['name'] for a in APPS}
    states = unit_states(list(labs.values()), run)

    for lab_id, unit in labs.items():
        if lab_id != target and states.get(unit) in ('active', 'activating'):
            error = _systemctl('stop', unit, run)
            if error:
                log.warning('Stopping %s: %s', unit, error)
                return False, f'Could not stop {names[lab_id]}.'
    if target == 'none':
        return True, 'Lab dashboards stopped.'
    if states.get(labs[target]) not in ('active', 'activating'):
        error = _systemctl('start', labs[target], run)
        if error:
            log.warning('Starting %s: %s', labs[target], error)
            return False, f'Could not start {names[target]}.'
    return True, f'{names[target]} active.'


def last_run(path: Path | None = None) -> dict[str, str]:
    """Return the mode and map of the last autonomy run from its mode file, or {}."""
    from map_control import read_mode_file

    values = read_mode_file(path)
    mode, name = values.get('AUTONOMY_MODE', ''), values.get('AUTONOMY_MAP', '')
    if mode not in ('mapping', 'localization') or not name:
        return {}
    return {'mode': mode, 'map': name}


def feature_list(
    states: dict[str, str],
    wanted: dict[str, bool],
    running: dict[str, bool],
    restarting: bool,
    last: dict[str, str],
) -> list[dict[str, Any]]:
    """
    Return one tile per feature with its state: active, activating, or inactive.

    `restarting` is true while a camera or detections change from the apps
    page restarts teleop. Starting or stopping autonomy leaves teleop running,
    so the camera and detections keep their own state meanwhile.
    """
    teleop = states.get(TELEOP_UNIT, 'unknown')
    out = []
    for item in FEATURES:
        if item['id'] == 'autonomy':
            state = states.get(AUTONOMY_UNIT, 'unknown')
            out.append({**item, 'state': state, 'last': last})
            continue
        on = teleop == 'active' and running[item['id']]
        pending = (
            restarting
            or teleop in ('activating', 'reloading')
            or (teleop == 'active' and running[item['id']] != wanted[item['id']])
        )
        state = 'activating' if pending else ('active' if on else 'inactive')
        out.append({**item, 'state': state, 'wanted': wanted[item['id']]})
    return out


def map_tool(*argv: str, run: Callable[..., Any] = subprocess.run) -> tuple[int, str]:
    """Run `racecar map ARGV`; return its exit code and last output line."""
    try:
        r = run(
            [*MAP_TOOL, *argv],
            capture_output=True,
            text=True,
            timeout=MAP_TOOL_TIMEOUT_SEC,
            stdin=subprocess.DEVNULL,
        )
    except (OSError, subprocess.TimeoutExpired) as exc:
        return 1, str(exc)
    lines = [line for line in (r.stdout + r.stderr).splitlines() if line.strip()]
    return r.returncode, lines[-1] if lines else ''


FEATURE_WORDS = {'camera': 'the camera', 'detections': 'detections'}


def feature_failure(name: str, on: bool) -> str:
    """Return the line shown when turning feature `name` on or off fails."""
    return f'Could not turn {"on" if on else "off"} {FEATURE_WORDS.get(name, name)}.'


def apply_features(
    values: dict[str, bool],
    run: Callable[..., Any] = subprocess.run,
    sleep: Callable[[float], None] = time.sleep,
    failure: str = 'Could not restart teleop.',
) -> str:
    """
    Restart teleop with `values`; a running autonomy run is stopped first and resumed after.

    Return '' when it worked (the tiles show it), else the line for the page.

    Stopping it first lets a localization run start again from the car's last
    pose rather than from where that run began. The run stays stopped when a
    driving app started meanwhile: the apps page turns on what an app needs
    while the app opens, and `racecar map resume` would close that app again.
    """
    features.write(values)
    resume = unit_states([AUTONOMY_UNIT], run)[AUTONOMY_UNIT] in ('active', 'activating')
    if resume:
        code, line = map_tool('stop', run=run)
        if code != 0:
            log.warning('Stopping autonomy: %s', line)
            return 'Could not stop autonomy.'
    error = _systemctl('restart', TELEOP_UNIT, run)
    if error:
        log.warning('Restarting teleop: %s', error)
        return failure
    if resume:
        sleep(TELEOP_SETTLE_SEC)
        driving = [a for a in APPS if a['exclusive']]
        states = unit_states([a['unit'] for a in driving], run)
        opened = [a['name'] for a in driving if states[a['unit']] in ('active', 'activating')]
        if opened:
            return f'Autonomy stays stopped while {opened[0]} is open.'
        code, line = map_tool('resume', run=run)
        if code != 0:
            log.warning('Resuming autonomy: %s', line)
            return 'Could not resume autonomy.'
    return ''


def autonomy_action(action: str, run: Callable[..., Any] = subprocess.run) -> str:
    """Resume, stop, or save and stop autonomy; return '' when it worked, else the line to show."""
    if action == 'resume':
        code, line = map_tool('resume', run=run)
        if code != 0:
            log.warning('Resuming autonomy: %s', line)
            return 'Could not resume autonomy.'
        return ''
    if action not in ('stop', 'save-stop'):
        raise ValueError(f'unknown autonomy action {action!r}')
    for step in ('save', 'stop') if action == 'save-stop' else ('stop',):
        code, line = map_tool(step, run=run)
        if code != 0:
            log.warning('Autonomy %s: %s', step, line)
            return 'Could not stop autonomy.'
    return ''


class FeatureJob:
    """One feature change at a time, in a thread; a failure's line is shown on the page."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self.busy = False
        self.teleop = False
        self.message = ''

    def start(self, work: Callable[[], str], failure: str, teleop: bool = False) -> bool:
        """
        Run `work` in a thread unless a job runs; `teleop` marks a job that restarts teleop.

        `work` returns '' or the line to show, `failure` if it raises.
        """
        with self._lock:
            if self.busy:
                return False
            self.busy, self.teleop, self.message = True, teleop, ''
        threading.Thread(target=self._run, args=(work, failure), daemon=True).start()
        return True

    def _run(self, work: Callable[[], str], failure: str) -> None:
        try:
            message = work()
        except Exception:  # noqa: BLE001  the page shows `failure`, the log the cause
            log.exception('feature change failed')
            message = failure
        log.info('features: %s', message or 'done')
        with self._lock:
            self.busy, self.message = False, message

    def state(self) -> dict[str, Any]:
        with self._lock:
            return {
                'busy': self.busy,
                'teleop': self.busy and self.teleop,
                'message': self.message,
            }


_features_job = FeatureJob()


def features_view() -> dict[str, Any]:
    job = _features_job.state()
    items = feature_list(
        unit_states([TELEOP_UNIT, AUTONOMY_UNIT]),
        features.read(),
        features.running(),
        job['teleop'],
        last_run(),
    )
    return {'items': items, 'job': job}


def change_feature(name: str, on: bool, action: str = '') -> tuple[bool, str]:
    """Start a feature change in the background; return whether it started."""
    if name == 'autonomy':
        if action not in ('resume', 'stop', 'save-stop'):
            return False, RELOAD
        verb = 'resume' if action == 'resume' else 'stop'
        failure = f'Could not {verb} autonomy.'
        work: Callable[[], str] = lambda: autonomy_action(action)  # noqa: E731
    else:
        try:
            values = features.change(features.read(), name, on)
        except ValueError:
            return False, RELOAD
        failure = feature_failure(name, on)
        work = lambda: apply_features(values, failure=failure)  # noqa: E731
    if not _features_job.start(work, failure, teleop=name != 'autonomy'):
        return False, 'Another change is running.'
    # The tiles gray out while it runs; only a failure has words.
    return True, ''


def _refresh_apps() -> None:
    apps = app_list(unit_states(_app_units()))
    with _status_lock:
        _latest_status['apps'] = apps


def _refresh_network() -> None:
    network = network_view()
    with _status_lock:
        _latest_status['network'] = network


_view = webui.IdleGate(VIEW_IDLE_SEC)
_wake = threading.Event()


def note_view() -> bool:
    """Record a page request; return True when monitoring was idle until now."""
    viewing()
    opened = _view.touch()
    if opened:
        _wake.set()
    return opened


def viewing() -> bool:
    return _view.check()


def node_status(
    present: bool, cfg: dict[str, Any], launched: bool, watched: dict[str, Any] | None
) -> tuple[str, str]:
    """
    Return (card status, detail) for one monitored node.

    Present is judged by publisher count, not topic existence: the sampler's
    own subscriptions create the topics, so existence always reads true and a
    dead node never went red.
    """
    if present:
        status = 'healthy'
    elif not launched:
        status = 'off'
    elif cfg['supervised']:
        status = 'dead'
    else:
        status = 'unsupervised'
    return watchdog_view(status, watched)


def _monitor_loop() -> None:
    """Background thread that refreshes the cached status snapshot while a page polls."""
    # Seed empty and let the first pass collect system health inside the try
    # block; an unguarded call here once killed the whole thread on boot.
    last_system_health = 0.0
    system_health: dict[str, dict[str, str]] = {}
    last_network = 0.0
    network: list[dict[str, str]] = []
    while _monitor_running:
        try:
            overview.sample_system(
                _system_history, time.time(), sysinfo.read_soc_temp(), sysinfo.read_memory()
            )
            if not viewing():
                if _sampler is not None and _sampler.attached_at is not None:
                    _sampler.detach_subscriptions()
                    log.info('No page open; rate sampling stopped')
                _wake.wait(MONITOR_PERIOD_SEC)
                _wake.clear()
                continue
            # Publishers can appear after the dashboard starts, so retry the
            # topic-to-type lookup each tick.
            if _sampler is not None:
                _sampler.attach_subscriptions()

            topics = _get_topic_list()
            nodes = _get_node_list()

            watchdog = sysinfo.read_watchdog_state()
            watched = (
                (watchdog or {}).get('nodes', {}) if not (watchdog or {}).get('stale') else {}
            )
            # By teleop subsystem, which is the card name here (the camera and
            # inference cards).
            launched = {
                features.SUBSYSTEMS[feature]: on for feature, on in features.running().items()
            }
            node_cards = {}
            for name, cfg in MONITORED.items():
                present = _count_publishers(cfg['topic']) > 0
                status, detail = node_status(
                    present, cfg, launched.get(name, True), watched.get(name)
                )
                node_cards[name] = {
                    'label': cfg['label'],
                    'topic': cfg['topic'],
                    'alive': present,
                    'supervised': cfg['supervised'],
                    'status': status,
                    'detail': detail,
                }

            rates: dict[str, dict[str, Any]] = {}
            warming = _sampler is not None and _sampler.warming()
            # A topic whose node was launched off reads Off, as its card does.
            off = {c['topic'] for c in node_cards.values() if c['status'] == 'off'}
            for topic in DISPLAY_RATE_TOPICS:
                hz = _measure_hz(topic)
                if topic in off and hz is None:
                    rates[topic] = {'hz': None, 'stale': False, 'off': True}
                elif warming and hz is None and topic not in sysinfo.DIAGNOSTIC_RATE_TOPICS:
                    rates[topic] = {'hz': None, 'stale': False, 'warming': True}
                else:
                    rates[topic] = {'hz': hz, 'stale': hz is None or hz < 0.5}

            now = time.monotonic()
            if now - last_network >= NETWORK_REFRESH_SEC:
                network = network_view()
                last_network = now
            if now - last_system_health >= SYSTEM_HEALTH_REFRESH_SEC:
                system_health = _collect_system_health()
                last_system_health = now
            # The battery changes faster than the 15 s health refresh; merge it
            # in every tick.
            health_now = dict(system_health)
            battery = _battery_card()
            if battery is not None:
                health_now['battery'] = battery
            health_now['link'] = link_view(
                *(_sampler.link() if _sampler is not None else (None, None, None))
            )

            snapshot = {
                'timestamp': time.strftime('%Y-%m-%d %H:%M:%S'),
                'nodes': node_cards,
                'node_list': nodes,
                'topic_list': topics,
                'rates': rates,
                'system_health': health_now,
                'watchdog_log': _read_watchdog_tail(),
                'log_dir': str(Path.home() / 'logs' / 'latest'),
                'autonomy': autonomy_view(*(_sampler.autonomy() if _sampler else (None, None))),
                'apps': app_list(unit_states(_app_units())),
                'battery': current_battery(),
                'network': network,
                'host': socket.gethostname(),
            }

            with _status_lock:
                _latest_status.update(snapshot)

        except Exception:  # noqa: BLE001
            log.exception('Error in monitor loop')

        _wake.wait(MONITOR_PERIOD_SEC)
        _wake.clear()


def get_status() -> dict[str, Any]:
    """Return the most recent status snapshot (non-blocking)."""
    with _status_lock:
        return dict(_latest_status)


# ---------------------------------------------------------------------------
# HTTP handler; the pages are scripts/dashboard.html, dashboard_launch.html
# and health.html
# ---------------------------------------------------------------------------

_HTML_PATH = Path(__file__).resolve().parent / 'dashboard.html'
_LAUNCH_PATH = Path(__file__).resolve().parent / 'dashboard_launch.html'
# The System Health page: the Jetson's live readings, the sensor panels and
# the battery, on the shared /ui/ styles.
_HEALTH_PATH = Path(__file__).resolve().parent / 'health.html'
_host_poller = sysinfo.HostPoller()
_host_lock = threading.Lock()


class DashboardHandler(webui.AppHandler):
    """
    Serve the pages, their JSON, the camera's latest frame, and /ui/ (shared files).

    GET: /, /launch and /health are HTML; /api/status, /api/ready, /api/host,
    /api/battery, /api/about, /api/driver, /api/overview and /api/history are JSON;
    /api/overview/color.jpg is the camera frame and /api/camera.jpg the camera panel's. POST:
    /api/open, /api/feature, /api/clear-apps and /api/clear-log.
    """

    cache = 'no-store'

    def do_GET(self) -> None:  # noqa: N802
        if self.serve_asset():
            return
        # Routes compare the path without its query, so /health?theme=light works.
        route = urlparse(self.path).path
        query = parse_qs(urlparse(self.path).query)
        if route == '/':
            self.page(_HTML_PATH)
        elif route == '/launch':
            self.page(_LAUNCH_PATH)
        elif route == '/api/status':
            if note_view():
                # The cached snapshot may be minutes old; refresh what is cheap,
                # so the first page after a quiet spell has its apps and its
                # network pill at once.
                _refresh_apps()
                _refresh_network()
            if query.get('refresh') == ['1']:
                _refresh_apps()
            self.send_json(
                {
                    **get_status(),
                    'battery': current_battery(),
                    'clock': clock_view(time.time()),
                    'features': features_view(),
                    'setup': setup_view(),
                }
            )
        elif route == '/api/ready':
            app = next((a for a in APPS if a['id'] == query.get('app', [''])[0]), None)
            if app is None:
                self.send_json({'ready': False}, 404)
            else:
                self.send_json({'ready': app_ready(app['port']), 'port': app['port']}, 200)
        elif route == '/health':
            self.page(_HEALTH_PATH)
        elif route == '/api/host':
            self._serve_host()
        elif route == '/api/battery':
            origin = lab_origin(self.headers.get('Origin'), self.headers.get('Host'))
            cors = {'Access-Control-Allow-Origin': origin, 'Vary': 'Origin'} if origin else {}
            self.send_json({'battery': current_battery()}, 200, cors)
        elif route == '/api/driver':
            origin = lab_origin(self.headers.get('Origin'), self.headers.get('Host'))
            cors = {'Access-Control-Allow-Origin': origin, 'Vary': 'Origin'} if origin else {}
            self.send_json({'driver': driver_view()}, 200, cors)
        elif route == '/api/about':
            origin = lab_origin(self.headers.get('Origin'), self.headers.get('Host'))
            cors = {'Access-Control-Allow-Origin': origin, 'Vary': 'Origin'} if origin else {}
            self.send_json(about_view(_sampler.firmware() if _sampler else None), 200, cors)
        elif route == '/api/overview':
            self._serve_overview()
        elif route == '/api/overview/color.jpg':
            self._camera('color')
        elif route == '/api/camera.jpg':
            # The camera panel of the map page, on its own port or name path.
            origin = lab_origin(self.headers.get('Origin'), self.headers.get('Host'))
            cors = {'Access-Control-Allow-Origin': origin, 'Vary': 'Origin'} if origin else {}
            self._camera('color', panel=True, headers=cors)
        elif route == '/api/history':
            data = overview.history_state(_battery_history, _system_history, time.time())
            self.send_json(data)
        else:
            self.send_error(404)

    def _serve_host(self) -> None:
        with _host_lock:
            data = dict(_host_poller.poll())
        data['battery'] = _battery_host()
        self.send_json(data)

    def _serve_overview(self) -> None:
        feeds = _overview
        if feeds is None:
            self.send_error(503)
            return
        feeds.touch()
        self.send_json(feeds.state())

    def _camera(
        self, name: str, panel: bool = False, headers: dict[str, str] | None = None
    ) -> None:
        frame = None
        if _overview is not None:
            _overview.touch_camera(name)
            frame = _overview.panel_jpeg() if panel else _overview.jpeg(name)
        if frame is None:
            self.send_error(404)
        else:
            self.send(200, frame, 'image/jpeg', cache='no-store', headers=headers)

    def do_POST(self) -> None:  # noqa: N802
        if self.refuse_cross_site():
            return
        route = urlparse(self.path).path
        if route == '/api/clear-apps':
            ok, message = clear_apps()
            _refresh_apps()
            log.info('clear apps: %s', message)
            self.send_json({'ok': ok, 'message': message}, 200 if ok else 400)
            return
        if route == '/api/clear-log':
            ok, message = clear_watchdog_log()
            self.send_json({'ok': ok, 'message': message}, 200 if ok else 400)
            return
        if route not in ('/api/open', '/api/feature'):
            self.send_error(404)
            return
        try:
            body = self.read_json()
            target = str(body.get('app', ''))
            action = str(body.get('action', ''))
            feature, on = str(body.get('feature', '')), bool(body.get('on'))
        except (ValueError, AttributeError):
            target = action = feature = ''
            on = False
        if route == '/api/feature':
            ok, message = change_feature(feature, on, action)
            self.send_json({'ok': ok, 'message': message}, 200 if ok else 400)
            return
        ok, message = open_app(target)
        _refresh_apps()
        log.info('open %s: %s', target, message)
        self.send_json({'ok': ok, 'message': message}, 200 if ok else 400)


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------


def main() -> None:
    global _monitor_running, _sampler, _overview

    logdir = Path.home() / 'logs' / 'latest'
    handlers: list[logging.Handler] = [logging.StreamHandler(sys.stderr)]
    try:
        if logdir.exists():
            handlers.append(logging.FileHandler(logdir / 'dashboard.log'))
    except OSError:
        pass

    logging.basicConfig(
        level=logging.INFO,
        format='%(asctime)s [%(levelname)s] %(message)s',
        datefmt='%Y-%m-%d %H:%M:%S',
        handlers=handlers,
    )

    rclpy.init()
    sampler = _RateSampler(RATE_TOPICS)
    _sampler = sampler
    _overview = overview.Overview(sampler)

    monitor = threading.Thread(target=_monitor_loop, daemon=True)
    monitor.start()
    log.info('Background monitor started')

    def stop() -> None:
        global _monitor_running
        log.info('Stopping')
        _monitor_running = False

    def cleanup() -> None:
        global _monitor_running
        _monitor_running = False
        monitor.join(timeout=5)
        webui.ros_shutdown()
        log.info('Dashboard stopped')

    log.info('Dashboard listening on http://0.0.0.0:%d', PORT)
    # The executor spins once at a time: subscriptions are created and
    # destroyed from other threads (rates while a page is open, Overview
    # frames), and a destroy that lands while it builds its wait set raises
    # once; the next spin rebuilds the set without it.
    webui.serve(
        PORT, DashboardHandler, spin=webui.ros_spinner(sampler), on_stop=stop, cleanup=cleanup
    )


if __name__ == '__main__':
    main()
