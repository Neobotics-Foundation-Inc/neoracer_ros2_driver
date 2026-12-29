#!/usr/bin/env python3
"""
Event watch behind `racecar health shake` and `poke`.

Everything that shows a loose contact is sampled together while the
operator moves the car one timed step at a time:

    input rail      the Jetson module's input (VDD_IN on the board's INA3221
                    power monitor) about 20 times a second; a sample under 4.75 V
    throttling      an over-current counter that grows, read once a second
    kernel log      USB disconnects, resets and over-current trips, NVMe and
                    PCIe errors
    data root       a 4 KB write with fsync once a second; a failure or a write
                    over 1 s
    ESP32 link      a gap over 50 ms between /imu/fused stamps (5 ms apart
                    while the board link holds), and a parse failure or a
                    reconnect in the controller's link report
    sensor rate     /scan in 2 s bins, under half of the still step's

Each event is charged to the step it falls in, so a fault is named for the
axis shaken or the connector poked.

Ported from upstream's health_watch.py. The input rail thread reads the
Jetson's power monitor in place of the Pi's 5 V input, and the throttling
check reads the SoC's over-current counters in place of the throttle bits.
The Jetson's kernel logs no under-voltage line, and the camera node reports
no stream rates on /diagnostics, so the kernel log watch has no
under-voltage pattern and the sensor rate watch covers /scan alone.
"""

from __future__ import annotations

from collections.abc import Callable, Sequence
from dataclasses import dataclass
import os
from pathlib import Path
import re
import subprocess
import sys
import threading
import time
from typing import Any

sys.path.insert(0, str(Path(__file__).resolve().parent))

from diagnose import Check, FAIL, OK  # noqa: E402, I100  sibling scripts
from neoracer_ros2_driver.geometry import stamp_sec  # noqa: E402
import sysinfo  # noqa: E402

# The controller stamps each frame as it reads it, so the gap between stamps
# is by the Jetson's clock. A healthy car at rest measures 10 to 40 ms
# between the farthest frames, so upstream's mark stays; it is also the link
# report's stall mark (controller_link.STALL_MS).
LINK_GAP_SEC = 0.05
RATE_DROP_FRAC = 0.5
# /scan arrives about 30 times a second; a 2 s bin holds about 60 scans, so
# a bin under half the still step's rate is a drop and not chance.
SCAN_BIN_SEC = 2.0
SLOW_WRITE_SEC = 1.0
# An event this soon after a step ends still belongs to it: the kernel logs
# and the rates trail the cause.
GRACE_SEC = 1.0
WRITE_FILE = '.racecar-health-write'
LINK_TOPIC = '/imu/fused'
SCAN_TOPIC = '/scan'

# Kernel log lines that mean the drive or its PCIe link misbehaved; health.py
# checks a whole boot against the same patterns.
NVME_ERROR = re.compile(
    r'nvme\S*:?\s.*(timeout|I/O error|resetting controller|controller is down|abort|failed)'
    r'|Buffer I/O error on dev nvme',
    re.IGNORECASE,
)
PCIE_ERROR = re.compile(
    r'PCIe Bus Error|AER: (Corrected|Uncorrected|Multiple)|link down|link reset',
    re.IGNORECASE,
)
KERNEL_EVENTS = (
    # A loose lead shows as a disconnect or a reset; a short on a port trips
    # the Jetson's over-current protection.
    (
        'usb',
        re.compile(r'USB disconnect|reset \S+ USB device|over-current condition', re.IGNORECASE),
    ),
    ('nvme', NVME_ERROR),
    ('pcie', PCIE_ERROR),
)


@dataclass
class Event:
    t: float
    kind: str
    detail: str


@dataclass
class Step:
    name: str
    prompt: str
    seconds: float
    start: float = 0.0
    end: float = 0.0


def kernel_event(line: str) -> tuple[str, str] | None:
    """Return (kind, line) for a kernel log line that means a fault, or None."""
    for kind, pattern in KERNEL_EVENTS:
        if pattern.search(line):
            return kind, line.strip()
    return None


def oc_events(before: dict[int, int], now: dict[int, int]) -> list[str]:
    """Name each over-current alarm whose count grew since `before`, with the new events."""
    out = []
    for k in sorted(now):
        new = now[k] - before.get(k, 0)
        if new > 0:
            out.append(f'oc{k} {new} event{"s" if new > 1 else ""}')
    return out


class Watch:
    """Runs the samplers on threads between start() and stop()."""

    def __init__(self, data_dir: Path, clock: Callable[[], float] = time.monotonic) -> None:
        self.data_dir = data_dir
        self.clock = clock
        self.events: list[Event] = []
        self.inputs: list[tuple[float, float, float]] = []
        self.scan_times: list[float] = []
        self.link_count = 0
        self.t0 = 0.0
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []
        self._journal: subprocess.Popen[str] | None = None

    def add(self, kind: str, detail: str, t: float | None = None) -> None:
        with self._lock:
            self.events.append(Event(self.clock() if t is None else t, kind, detail))

    def start(self) -> None:
        self.t0 = self.clock()
        for target in (self._input_loop, self._second_loop, self._kernel_loop, self._ros_loop):
            thread = threading.Thread(target=target, daemon=True)
            thread.start()
            self._threads.append(thread)

    def stop(self) -> None:
        self._stop.set()
        if self._journal is not None:
            self._journal.terminate()
        for thread in self._threads:
            thread.join(timeout=5)
        (self.data_dir / WRITE_FILE).unlink(missing_ok=True)

    def _input_loop(self) -> None:
        while not self._stop.is_set():
            rail = sysinfo.read_power_rails().get(sysinfo.INPUT_RAIL)
            if rail is None:
                # No power monitor: the thread ends, as upstream's does when
                # vcgencmd is gone. One empty read with samples behind it is
                # a hwmon hiccup: skip it and read again.
                if not self.inputs:
                    return
                self._stop.wait(sysinfo.INPUT_SAMPLE_SEC)
                continue
            t = self.clock()
            volts = rail['mv'] / 1000.0
            self.inputs.append((t, volts, rail['mw'] / 1000.0))
            if volts < sysinfo.INPUT_MIN_VOLTS:
                self.add('input rail', f'{volts:.3f} V', t)
            self._stop.wait(sysinfo.INPUT_SAMPLE_SEC)

    def _second_loop(self) -> None:
        last = sysinfo.read_oc_counts() or {}
        path = self.data_dir / WRITE_FILE
        while not self._stop.wait(1.0):
            counts = sysinfo.read_oc_counts()
            if counts is not None:
                grown = oc_events(last, counts)
                if grown:
                    self.add('throttling', ', '.join(grown))
                last = counts
            began = self.clock()
            try:
                with open(path, 'wb') as f:
                    f.write(os.urandom(4096))
                    f.flush()
                    os.fsync(f.fileno())
            except OSError as exc:
                self.add('data write', str(exc))
                continue
            took = self.clock() - began
            if took > SLOW_WRITE_SEC:
                self.add('data write', f'took {took:.1f} s')

    def _kernel_loop(self) -> None:
        try:
            self._journal = subprocess.Popen(
                ['journalctl', '-k', '-f', '-n', '0', '-o', 'cat'],
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
                text=True,
            )
        except OSError:
            return
        assert self._journal.stdout is not None
        for line in self._journal.stdout:
            found = kernel_event(line)
            if found:
                self.add(*found)

    def _ros_loop(self) -> None:
        try:
            import rclpy
            from rclpy.qos import qos_profile_sensor_data
            from diagnostic_msgs.msg import DiagnosticArray
            from sensor_msgs.msg import Imu, LaserScan
        except ImportError:
            return
        rclpy.init()
        node = rclpy.create_node('racecar_health_watch')
        last = [0.0]

        def on_imu(msg: Any) -> None:
            stamp = stamp_sec(msg.header.stamp)
            self.link_count += 1
            if last[0] and stamp - last[0] > LINK_GAP_SEC:
                self.add('ESP32 link', f'{(stamp - last[0]) * 1000:.0f} ms without a frame')
            last[0] = stamp

        previous: dict[str, float] = {}

        def on_diagnostics(msg: Any) -> None:
            report = sysinfo.read_link_status(msg)
            if report is None:
                return
            t = self.clock()
            for event in link_events(previous, report):
                self.add('ESP32 link', event, t)
            previous.clear()
            previous.update(report)

        # The controller publishes /imu/fused only while it has a subscriber,
        # read once a second, so the first frame can take about 2 s.
        node.create_subscription(Imu, LINK_TOPIC, on_imu, qos_profile_sensor_data)
        node.create_subscription(
            LaserScan,
            SCAN_TOPIC,
            lambda _m: self.scan_times.append(self.clock()),
            qos_profile_sensor_data,
        )
        node.create_subscription(DiagnosticArray, '/diagnostics', on_diagnostics, 10)
        try:
            while not self._stop.is_set():
                rclpy.spin_once(node, timeout_sec=0.2)
        finally:
            node.destroy_node()
            rclpy.shutdown()


def link_events(previous: dict[str, float], report: dict[str, float]) -> list[str]:
    """Return what the link report counts that the one before it did not."""
    if not previous:
        return []
    names = (
        ('parse_failures', 'parse failure'),
        ('reconnects', 'reconnect'),
    )
    out = []
    for key, name in names:
        new = int(report.get(key, 0) - previous.get(key, 0))
        if new > 0:
            out.append(f'{new} {name}{"s" if new > 1 else ""}')
    return out


def run_steps(
    steps: Sequence[Step],
    clock: Callable[[], float],
    ask: Callable[[str], str] = input,
    out: Callable[[str], None] = print,
    sleep: Callable[[float], None] = time.sleep,
) -> None:
    """Prompt each step, start it on Enter, and time it; sets each step's start and end."""
    for i, step in enumerate(steps, 1):
        out('')
        out(f'Step {i} of {len(steps)}: {step.prompt}')
        ask('Press Enter to start.')
        step.start = clock()
        out(f'Go. {step.seconds:.0f} seconds.')
        sleep(step.seconds)
        step.end = clock()
        out('Stop.')


def rate_drops(steps: Sequence[Step], scan_times: Sequence[float]) -> list[Event]:
    """
    Return an event where /scan falls under half of the still step's rate.

    The first step is the still one; its rate is the baseline. A stream
    already down when a step starts is charged to the step it went down in,
    not to the steps after it, until it comes back.
    """
    if not steps:
        return []
    still = steps[0]
    span = max(still.end - still.start, 1e-6)
    scan_base = sum(1 for t in scan_times if still.start <= t < still.end) / span
    events: list[Event] = []
    if not scan_base:
        return events
    floor = scan_base * RATE_DROP_FRAC
    for step in steps[1:]:
        lead = sum(1 for s in scan_times if step.start - SCAN_BIN_SEC <= s < step.start)
        down = lead / SCAN_BIN_SEC < floor
        t = step.start
        while t + SCAN_BIN_SEC <= step.end:
            hz = sum(1 for s in scan_times if t <= s < t + SCAN_BIN_SEC) / SCAN_BIN_SEC
            if hz < floor and not down:
                events.append(Event(t + SCAN_BIN_SEC, 'sensor rate', f'{SCAN_TOPIC} {hz:.1f} Hz'))
            down = hz < floor
            t += SCAN_BIN_SEC
    return events


def step_of(t: float, steps: Sequence[Step]) -> Step | None:
    for step in steps:
        if step.start <= t < step.end + GRACE_SEC:
            return step
    return None


def step_checks(
    group: str,
    steps: Sequence[Step],
    events: Sequence[Event],
    inputs: Sequence[tuple[float, float, float]],
) -> list[Check]:
    """Return one row per step, FAIL with its events; events outside every step get a row."""
    checks: list[Check] = []
    for step in steps:
        mine = [e for e in events if step_of(e.t, steps) is step]
        volts = [v for t, v, _ in inputs if step.start <= t < step.end]
        low = f'min {min(volts):.3f} V' if volts else 'no input rail samples'
        if not mine:
            checks.append(Check(group, step.name, OK, f'{low}, no events'))
            continue
        checks.append(Check(group, step.name, FAIL, f'{low}; {summarize(mine)}'))
    between = [e for e in events if step_of(e.t, steps) is None]
    if between:
        checks.append(Check(group, 'between steps', FAIL, summarize(between)))
    return checks


def summarize(events: Sequence[Event]) -> str:
    counts: dict[str, int] = {}
    for e in events:
        counts[e.kind] = counts.get(e.kind, 0) + 1
    kinds = ', '.join(f'{n} {kind}' for kind, n in counts.items())
    return f'{kinds}; first: {events[0].kind} {events[0].detail}'
