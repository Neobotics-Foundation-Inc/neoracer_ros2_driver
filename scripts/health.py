#!/usr/bin/env python3
"""
`racecar health`: hardware checks that sample over time and keep a report.

    racecar health [all]    power, link, then nvme
    racecar health power    the Jetson's input rail for 30 s, over-current
                            throttling, the ARM clock, the battery
    racecar health link     the ESP32 serial link for 30 s, from the
                            controller's report: frame rate, gaps, parse
                            failures, unknown lines, reconnects
    racecar health nvme     the data drive: a 256 MB write and read, free
                            space, temperature, kernel log errors
    racecar health shake    the car shaken on each axis and its deck tapped,
                            one timed step at a time, while the input rail,
                            the ESP32 link, USB, the drive and the scan rate
                            are watched (scripts/health_watch.py)
    racecar health poke     the same watch while each connector in
                            config/health.yaml is pressed as its prompt says

Each run writes report.md, report.json and samples.csv to
<data root>/health/<time>/. Exit 1 when any check fails. The battery row
needs teleop running (the controller publishes /battery/state); without it
the row is skipped. shake and poke need teleop running; without it they
write one FAIL row and run no step.

Ported from upstream's health.py. The power step reads the Jetson's board
power monitor (INA3221, hwmon) and the SoC's over-current counters in place
of the Pi's PMIC and throttle bits; the nvme step keeps the write and
read-back, the free space and the kernel log, and leaves out the mount and
SMART checks: the Jetson boots from its drive, and the port reads no SMART data.
"""

from __future__ import annotations

import argparse
from collections.abc import Callable, Sequence
from dataclasses import asdict
from datetime import datetime
import json
import math
import mmap
import os
from pathlib import Path
import re
import statistics
import subprocess
import sys
import threading
import time
from typing import Any, TYPE_CHECKING

sys.path.insert(0, str(Path(__file__).resolve().parent))

from diagnose import (  # noqa: E402, I100  sibling script, after the path insert
    Check,
    DATA_WARN_FREE_GB,
    DATA_WARN_PCT,
    FAIL,
    MARK,
    nvme_check,
    OK,
    overall,
    paint,
    SKIP,
    use_color,
    WARN,
)
import health_watch  # noqa: E402
import sysinfo  # noqa: E402

if TYPE_CHECKING:
    from neoracer_ros2_driver.battery import BatteryConfig

CONFIG_DIR = Path(__file__).resolve().parent.parent / 'config'
STEPS = ('power', 'link', 'nvme', 'shake', 'poke')
# `racecar health` and `all`; shake and poke run only when named.
DEFAULT_STEPS = ('power', 'link', 'nvme')
TITLES = {
    'power': 'Power',
    'link': 'ESP32 link',
    'nvme': 'Data drive',
    'shake': 'Shake test',
    'poke': 'Poke test',
}
# The ESP32 sends a state frame every 5 ms.
LINK_HZ = 200.0
LINK_RATE_TOLERANCE = 0.025
# Wait this long for the first state frame before calling teleop stopped. The
# controller publishes /imu/fused only while it has a subscriber, read once a
# second, so the first frame can take about 2 s.
TELEOP_WAIT_SEC = 5.0

SHAKE_SETUP = (
    'Lift the car so its wheels are off the ground.',
    'Hold it with both hands for every step.',
)
SHAKE_STEPS = (
    ('still', 'Hold the car still.', 5.0),
    ('left and right', 'Shake the car left and right.', 10.0),
    ('forward and back', 'Shake the car forward and back.', 10.0),
    ('up and down', 'Shake the car up and down.', 10.0),
    ('deck taps', 'Tap the top tray with your fingertips, about twice a second.', 10.0),
)
POKE_SETUP = ('Set the car on a box or stand so its wheels are off the ground.',)
POKE_STILL = ('still', 'Keep your hands off the car.', 5.0)
POKE_SEC = 5.0
# How a connector is handled unless its entry in config/health.yaml says
# otherwise (`how: Press` for a lead that is never wiggled or pulled).
POKE_HOW = 'Press and wiggle'
POWER_SEC = 30.0

SPEED_TEST_MB = 256
SPEED_CHUNK_MB = 4
SPEED_FILE = '.racecar-health-speed'
# A healthy drive on the Jetson's PCIe link gives several hundred MB/s;
# under these the drive or its link is in trouble.
SPEED_WARN_WRITE_MBS = 100.0
SPEED_WARN_READ_MBS = 150.0

# Kernel log lines that mean the drive, its PCIe link or a USB device
# misbehaved. The board, the display and the router link sit on one USB hub.
NVME_ERROR = re.compile(
    r'nvme\S*:?\s.*(timeout|I/O error|resetting controller|controller is down|abort|failed)'
    r'|Buffer I/O error on dev nvme',
    re.IGNORECASE,
)
PCIE_ERROR = re.compile(
    r'PCIe Bus Error|AER: (Corrected|Uncorrected|Multiple)|link down|link reset',
    re.IGNORECASE,
)
USB_ERROR = re.compile(
    r'usb \S+: device (descriptor read|not accepting address).*error'
    r'|hub_ext_port_status failed'
    r'|usb \S+: .*error -\d+'
    r'|xhci\S*.*(transfer error|timeout)',
    re.IGNORECASE,
)
# Lines the Jetson's kernel prints at every boot that match a pattern above
# but report nothing wrong. The kernel log row drops them before it counts.
KERNEL_NOTICES = (re.compile(r'nvme\S*: Shutdown timeout set to \d+ seconds'),)

Run = Callable[..., Any]


def run_command(argv: Sequence[str], **kw: Any) -> subprocess.CompletedProcess:
    return subprocess.run(list(argv), capture_output=True, text=True, check=False, **kw)


# ---------------------------------------------------------------------------
# Power
# ---------------------------------------------------------------------------


def sample_input_rail(
    seconds: float,
    read: Callable[[], dict[str, dict[str, int]]] = sysinfo.read_power_rails,
    clock: Callable[[], float] = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
) -> list[tuple[float, float, float]]:
    """
    Read the input rail every sysinfo.INPUT_SAMPLE_SEC for `seconds`; return (t, volts, watts).

    No reading at all ends the sample at once; a reading that fails once the
    sample has started is left out.
    """
    start = clock()
    samples: list[tuple[float, float, float]] = []
    while (t := clock() - start) < seconds:
        rail = read().get(sysinfo.INPUT_RAIL)
        if rail is None:
            if not samples:
                break
            # One read over I2C failed; the sample goes on.
            sleep(sysinfo.INPUT_SAMPLE_SEC)
            continue
        samples.append((t, rail['mv'] / 1000.0, rail['mw'] / 1000.0))
        sleep(sysinfo.INPUT_SAMPLE_SEC)
    return samples


def classify_input(volts: float) -> str:
    """Return OK, WARN (under the input rail's warn level) or FAIL (under its minimum)."""
    if volts < sysinfo.INPUT_MIN_VOLTS:
        return FAIL
    return OK if volts >= sysinfo.INPUT_WARN_VOLTS else WARN


def input_row(samples: Sequence[tuple[float, float, float]], seconds: float) -> Check:
    if not samples:
        rail = sysinfo.INPUT_RAIL
        return Check('power', 'input', SKIP, f'no {rail} reading from the power monitor')
    volts = [v for _, v, _ in samples]
    watts = [w for _, _, w in samples]
    low = min(volts)
    under = sum(1 for v in volts if v < sysinfo.INPUT_MIN_VOLTS)
    detail = (
        f'min {low:.3f} V, mean {statistics.fmean(volts):.3f} V, '
        f'{100 * under / len(volts):.1f}% under {sysinfo.INPUT_MIN_VOLTS:.2f} V; '
        f'{statistics.fmean(watts):.1f} W mean, {max(watts):.1f} W peak '
        f'({len(volts)} samples in {seconds:.0f} s)'
    )
    return Check('power', 'input', classify_input(low), detail)


def throttle_row(before: dict[int, int] | None, after: dict[int, int] | None) -> Check:
    """Events during the run fail; events from earlier in the boot warn."""
    if after is None:
        return Check('power', 'throttling', SKIP, 'no over-current counters')
    names = sysinfo.throttle_state(after)[1]
    new = [k for k, n in after.items() if n > (before or {}).get(k, 0)]
    if new:
        during = ', '.join(f'oc{k} {after[k] - (before or {}).get(k, 0)} events' for k in new)
        return Check('power', 'throttling', FAIL, f'during the run: {during}')
    if names:
        return Check('power', 'throttling', WARN, f'earlier this boot: {", ".join(names)}')
    return Check('power', 'throttling', OK, 'none')


def arm_row(current: int | None, maximum: int | None) -> Check:
    if not current or not maximum:
        return Check('power', 'arm clock', SKIP, 'unreadable')
    return Check('power', 'arm clock', OK, f'{current} of {maximum} MHz')


def battery_row(samples: Sequence[tuple[float, float]], cfg: BatteryConfig) -> Check:
    """
    Check the battery against the guard's two levels; `samples` are (volts, amps drawn).

    Under the first level warns, under the stronger one fails. The board
    reports no current, so the amps are left out while they are not a number.
    """
    from neoracer_ros2_driver import battery

    if not samples:
        return Check('power', 'battery', SKIP, 'no /battery/state; start teleop')
    volts = [v for v, _ in samples]
    amps = [a for _, a in samples if math.isfinite(a)]
    cells = cfg.cells or battery.detect_cells(max(volts))
    detail = f'min {min(volts):.2f} V, mean {statistics.fmean(volts):.2f} V'
    if amps:
        detail += f', {statistics.fmean(amps):.2f} A'
    if cells is None:
        return Check('power', 'battery', WARN, f'{detail}; cell count unknown')
    if not cfg.plausible(max(volts), cells):
        # On USB power alone the board reads about 1 V; the guard never
        # warns outside the plausible range either.
        return Check('power', 'battery', WARN, f'{detail}; not a {cells}S pack voltage')
    warn, floor = cfg.warn_volts(cells), cfg.floor_volts(cells)
    status = FAIL if min(volts) < floor else (WARN if min(volts) < warn else OK)
    levels = f'levels {warn:.2f} V and {floor:.2f} V ({cells}S)'
    return Check('power', 'battery', status, f'{detail}; {levels}')


def battery_config() -> BatteryConfig:
    """Return the guard's settings: config/battery.yaml with the car profile on top."""
    from neoracer_ros2_driver import car_profile
    from neoracer_ros2_driver.battery import BatteryConfig

    params = car_profile.node_params('battery', 'battery_guard', CONFIG_DIR)
    return BatteryConfig.from_params(params)


class BatterySampler:
    """Collects /battery/state (0.5 Hz from the controller) on a thread while a step runs."""

    def __init__(self) -> None:
        self.samples: list[tuple[float, float]] = []
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        self._thread = threading.Thread(target=self._spin, daemon=True)
        self._thread.start()

    def _spin(self) -> None:
        try:
            import rclpy
            from sensor_msgs.msg import BatteryState
        except ImportError:
            return
        rclpy.init()
        node = rclpy.create_node('racecar_health')

        def record(msg: Any) -> None:
            # ROS counts discharge current as negative.
            self.samples.append((float(msg.voltage), -float(msg.current)))

        node.create_subscription(BatteryState, '/battery/state', record, 10)
        try:
            while not self._stop.is_set():
                rclpy.spin_once(node, timeout_sec=0.2)
        finally:
            node.destroy_node()
            rclpy.shutdown()

    def stop(self) -> list[tuple[float, float]]:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=5)
        return self.samples


def run_power(seconds: float, out: Callable[[str], None]) -> tuple[list[Check], dict[str, Any]]:
    sampler = BatterySampler()
    sampler.start()
    before = sysinfo.read_oc_counts()
    out(f'Sampling the input rail for {seconds:.0f} s.')
    samples = sample_input_rail(seconds)
    after = sysinfo.read_oc_counts()
    battery = sampler.stop()
    checks = [
        input_row(samples, seconds),
        throttle_row(before, after),
        arm_row(*sysinfo.read_arm_clock()),
        battery_row(battery, battery_config()),
    ]
    rails = sysinfo.read_power_rails()
    return checks, {'input_samples': samples, 'rails': rails}


# ---------------------------------------------------------------------------
# ESP32 link
# ---------------------------------------------------------------------------


def collect_link(seconds: float) -> list[dict[str, float]]:
    """Return the controller's ESP32 link reports (1 Hz on /diagnostics) for `seconds`."""
    try:
        import rclpy
        from diagnostic_msgs.msg import DiagnosticArray
    except ImportError:
        return []
    reports: list[dict[str, float]] = []

    def record(msg: Any) -> None:
        report = sysinfo.read_link_status(msg)
        if report is not None:
            reports.append(report)

    rclpy.init()
    node = rclpy.create_node('racecar_health_link')
    node.create_subscription(DiagnosticArray, '/diagnostics', record, 10)
    end = time.monotonic() + seconds
    try:
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return reports


def link_rows(reports: Sequence[dict[str, float]]) -> list[Check]:
    """
    Turn the link reports into rows; counts are new during the sample.

    A parse failure, a reconnect, or a gap over 50 ms fails; an unknown
    line or a rate off 200 Hz warns. The board's lines carry no checksum,
    timestamp or sequence number, so there are no lost frames to count.
    """
    from neoracer_ros2_driver import controller_link

    g = 'link'
    if not reports:
        return [Check(g, 'esp32 link', FAIL, 'no report from the controller; start teleop')]
    first, last = reports[0], reports[-1]

    def new(key: str) -> int:
        base = 0 if len(reports) == 1 else first.get(key, 0)
        return int(last.get(key, 0) - base)

    rates = [r.get('rate_hz', 0.0) for r in reports[1:]] or [last.get('rate_hz', 0.0)]
    mean = statistics.fmean(rates)
    off = abs(mean - LINK_HZ) > LINK_HZ * LINK_RATE_TOLERANCE
    rate_status = FAIL if min(rates) < 2 else (WARN if off else OK)
    gap = max(r.get('gap_ms', 0.0) for r in reports)

    def counted(name: str, key: str, bad: str) -> Check:
        n = new(key)
        return Check(g, name, (bad if n else OK), str(n))

    return [
        Check(
            g,
            'frame rate',
            rate_status,
            f'mean {mean:.1f} Hz, min {min(rates):.1f} ({len(reports)} reports)',
        ),
        Check(g, 'longest gap', FAIL if gap > controller_link.STALL_MS else OK, f'{gap:.1f} ms'),
        counted('parse failures', 'parse_failures', FAIL),
        counted('unknown lines', 'unknown_lines', WARN),
        counted('reconnects', 'reconnects', FAIL),
        Check(
            g,
            'since teleop started',
            OK,
            f'{int(last.get("frames", 0))} frames, '
            f'{int(last.get("parse_failures", 0))} parse failures, '
            f'{int(last.get("unknown_lines", 0))} unknown lines, '
            f'{int(last.get("reconnects", 0))} reconnects, '
            f'longest gap {last.get("longest_gap_ms", 0.0):.1f} ms',
        ),
    ]


def run_link(seconds: float, out: Callable[[str], None]) -> tuple[list[Check], dict[str, Any]]:
    out(f'Watching the ESP32 link for {seconds:.0f} s.')
    reports = collect_link(seconds)
    return link_rows(reports), {'link_reports': reports}


# ---------------------------------------------------------------------------
# NVMe
# ---------------------------------------------------------------------------


def _open_direct(path: Path, flags: int) -> int:
    """Open with O_DIRECT so the page cache does not stand in for the drive."""
    try:
        return os.open(path, flags | getattr(os, 'O_DIRECT', 0), 0o600)
    except OSError:
        # tmpfs and some others take no O_DIRECT.
        return os.open(path, flags, 0o600)


def speed_test(
    folder: Path, size_mb: int = SPEED_TEST_MB, chunk_mb: int = SPEED_CHUNK_MB
) -> tuple[float, float]:
    """
    Write, read back and remove a test file; return (write MB/s, read MB/s).

    Each chunk carries its index, so a chunk read from the wrong place does
    not match. Raises OSError on an I/O failure, ValueError on a mismatch.
    """
    chunk = chunk_mb << 20
    count = max(1, size_mb // chunk_mb)
    # mmap buffers are page aligned, which O_DIRECT needs.
    wbuf = mmap.mmap(-1, chunk)
    wbuf.write(os.urandom(chunk))
    rbuf = mmap.mmap(-1, chunk)
    path = folder / SPEED_FILE
    try:
        fd = _open_direct(path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC)
        start = time.monotonic()
        try:
            for i in range(count):
                wbuf[:8] = i.to_bytes(8, 'little')
                if os.write(fd, wbuf) != chunk:
                    raise OSError('short write')
            os.fsync(fd)
        finally:
            os.close(fd)
        write_sec = time.monotonic() - start

        fd = _open_direct(path, os.O_RDONLY)
        read_sec = 0.0
        try:
            for i in range(count):
                start = time.monotonic()
                got = os.readv(fd, [rbuf])
                read_sec += time.monotonic() - start
                wbuf[:8] = i.to_bytes(8, 'little')
                if got != chunk or rbuf[:] != wbuf[:]:
                    raise ValueError(f'read back differs at {i * chunk_mb} MB')
        finally:
            os.close(fd)
    finally:
        path.unlink(missing_ok=True)
    total = count * chunk_mb
    return total / max(write_sec, 1e-6), total / max(read_sec, 1e-6)


def speed_row(folder: Path | None, test: Callable[[Path], tuple[float, float]]) -> Check:
    if folder is None:
        return Check('nvme', 'speed', SKIP, 'data root missing')
    try:
        write, read = test(folder)
    except (OSError, ValueError) as exc:
        return Check('nvme', 'speed', FAIL, f'{SPEED_TEST_MB} MB test: {exc}')
    slow = write < SPEED_WARN_WRITE_MBS or read < SPEED_WARN_READ_MBS
    detail = f'write {write:.0f} MB/s, read {read:.0f} MB/s ({SPEED_TEST_MB} MB, read back)'
    return Check('nvme', 'speed', WARN if slow else OK, detail)


def free_row(root: Path) -> Check:
    disk = sysinfo.read_disk(str(root)) if root.is_dir() else None
    if disk is None:
        return Check('nvme', 'free space', FAIL, f'{root} missing')
    low = disk['percent_used'] >= DATA_WARN_PCT or disk['free'] < DATA_WARN_FREE_GB
    detail = f'{disk["free"]}G free of {disk["total"]}G ({disk["percent_used"]}% used)'
    return Check('nvme', 'free space', WARN if low else OK, detail)


def kernel_row(text: str | None) -> Check:
    """Check this boot's kernel log for NVMe, PCIe and USB errors."""
    if text is None:
        return Check('nvme', 'kernel log', SKIP, 'journalctl unavailable')
    lines = [ln for ln in text.splitlines() if not any(p.search(ln) for p in KERNEL_NOTICES)]
    nvme = [ln for ln in lines if NVME_ERROR.search(ln)]
    pcie = [ln for ln in lines if PCIE_ERROR.search(ln)]
    usb = [ln for ln in lines if USB_ERROR.search(ln)]
    if not nvme and not pcie and not usb:
        return Check('nvme', 'kernel log', OK, 'no NVMe, PCIe or USB errors this boot')
    first = (nvme or pcie or usb)[0].strip()
    detail = (
        f'{len(nvme)} NVMe, {len(pcie)} PCIe, {len(usb)} USB error line(s) this boot; '
        f'first: {first}'
    )
    return Check('nvme', 'kernel log', FAIL, detail)


def read_kernel_log(run: Run = run_command) -> str | None:
    r = run(['journalctl', '-k', '-b', '--no-pager', '-o', 'cat'])
    return r.stdout if r.returncode == 0 else None


def run_nvme(
    run: Run = run_command,
    test: Callable[[Path], tuple[float, float]] = speed_test,
) -> tuple[list[Check], dict[str, Any]]:
    """
    Check the drive the Jetson boots from, which holds the data root.

    The temperature row appears only on a kernel that exposes the drive's
    hwmon entry; the car's does not.
    """
    from neoracer_ros2_driver import data_root

    if not sysinfo.NVME_SYS.exists():
        return [Check('nvme', 'drive', FAIL, 'no NVMe drive on PCIe')], {}
    model = ''
    try:
        model = (sysinfo.NVME_SYS / 'model').read_text().strip()
    except OSError:
        pass
    checks = [Check('nvme', 'drive', OK, model or 'present')]
    root = data_root.current()[0]
    checks.append(speed_row(root if root.is_dir() else None, test))
    checks.append(free_row(root))
    temp = sysinfo.read_nvme_temp()
    if temp is not None:
        health = nvme_check(temp)
        checks.append(Check('nvme', 'temperature', health.status, health.detail))
    checks.append(kernel_row(read_kernel_log(run)))
    return checks, {}


# ---------------------------------------------------------------------------
# Shake and poke
# ---------------------------------------------------------------------------


def poke_connectors(config_dir: Path = CONFIG_DIR) -> list[dict[str, str]]:
    """Return the poke list: config/health.yaml, or the car profile's list in its place."""
    from neoracer_ros2_driver import car_profile

    own = car_profile.read_yaml(car_profile.param_path('health')).get('poke')
    listed = own if own else car_profile.read_yaml(config_dir / 'health.yaml').get('poke')
    connectors = []
    for c in listed or []:
        if not (isinstance(c, dict) and c.get('name') and c.get('where')):
            continue
        connector = {'name': str(c['name']), 'where': str(c['where'])}
        if c.get('how'):
            connector['how'] = str(c['how'])
        connectors.append(connector)
    return connectors


def shake_steps() -> list[health_watch.Step]:
    return [health_watch.Step(*spec) for spec in SHAKE_STEPS]


def poke_steps(connectors: Sequence[dict[str, str]]) -> list[health_watch.Step]:
    steps = [health_watch.Step(*POKE_STILL)]
    steps += [
        health_watch.Step(c['name'], f'{c.get("how", POKE_HOW)} {c["where"]}.', POKE_SEC)
        for c in connectors
    ]
    return steps


def run_motion(
    group: str,
    setup: Sequence[str],
    steps: list[health_watch.Step],
    data_dir: Path,
    out: Callable[[str], None] = print,
    ask: Callable[[str], str] = input,
) -> tuple[list[Check], dict[str, Any]]:
    """Run the watch through `steps`; the first step is the still baseline."""
    watch = health_watch.Watch(data_dir)
    watch.start()
    waited = 0.0
    while watch.link_count == 0 and waited < TELEOP_WAIT_SEC:
        time.sleep(0.2)
        waited += 0.2
    if watch.link_count == 0:
        watch.stop()
        detail = f'no {health_watch.LINK_TOPIC}; start teleop: racecar service start teleop'
        return [Check(group, 'teleop', FAIL, detail)], {}
    for line in setup:
        out(line)
    try:
        health_watch.run_steps(steps, watch.clock, ask, out)
    finally:
        watch.stop()
    # Before the still step the subscriptions are still starting; a gap
    # there is theirs, not the car's.
    found = watch.events + health_watch.rate_drops(steps, watch.scan_times)
    events = sorted((e for e in found if e.t >= steps[0].start), key=lambda e: e.t)
    checks = health_watch.step_checks(group, steps, events, watch.inputs)
    record = [
        {
            't': round(e.t - watch.t0, 3),
            'step': getattr(health_watch.step_of(e.t, steps), 'name', 'between steps'),
            'kind': e.kind,
            'detail': e.detail,
        }
        for e in events
    ]
    samples = [(t - watch.t0, v, w) for t, v, w in watch.inputs]
    return checks, {'events': record, 'input_samples': samples}


# ---------------------------------------------------------------------------
# Report
# ---------------------------------------------------------------------------


def last_report(folder: Path, key: str) -> dict[str, Any] | None:
    """Return the newest report.json under `folder` that has `key`, or None."""
    for path in sorted(folder.glob('*/report.json'), reverse=True):
        try:
            report: dict[str, Any] = json.loads(path.read_text())
        except (OSError, ValueError):
            continue
        if report.get(key):
            return report
    return None


def render_lines(checks: Sequence[Check], color: bool = False) -> list[str]:
    width = max((len(c.name) for c in checks), default=10)
    lines: list[str] = []
    for step in STEPS:
        rows = [c for c in checks if c.group == step]
        if not rows:
            continue
        lines += ['', step.upper()]
        for c in rows:
            mark = paint(MARK[c.status], c.status, color)
            lines.append(f'  {mark}  {c.name:<{width}}  {c.detail}')
    return lines


def report_markdown(
    stamp: str,
    car: str,
    checks: Sequence[Check],
    result: str,
    events: Sequence[dict[str, Any]] = (),
) -> str:
    lines = [f'# Health report {stamp}', '', f'Car: {car}', f'Result: {result}', '']
    for step in STEPS:
        rows = [c for c in checks if c.group == step]
        if not rows:
            continue
        lines += [f'## {TITLES[step]}', '', '| Check | Result | Detail |', '| --- | --- | --- |']
        lines += [f'| {c.name} | {c.status} | {c.detail} |' for c in rows]
        lines.append('')
    if events:
        lines += ['## Events', '', '| Time (s) | Step | Kind | Detail |']
        lines.append('| --- | --- | --- | --- |')
        for e in events:
            lines.append(f'| {e["t"]:.2f} | {e["step"]} | {e["kind"]} | {e["detail"]} |')
        lines.append('')
    return '\n'.join(lines)


def write_report(
    folder: Path,
    stamp: str,
    car: str,
    checks: Sequence[Check],
    extra: dict[str, Any],
) -> None:
    folder.mkdir(parents=True, exist_ok=True)
    result = overall(list(checks))
    samples = extra.pop('input_samples', [])
    report = {
        'time': stamp,
        'car': car,
        'result': result,
        'checks': [asdict(c) for c in checks],
        **extra,
    }
    (folder / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
    (folder / 'report.md').write_text(
        report_markdown(stamp, car, checks, result, extra.get('events', ()))
    )
    with open(folder / 'samples.csv', 'w') as f:
        f.write('time_s,input_v,input_w\n')
        f.writelines(f'{t:.4f},{v:.3f},{w:.3f}\n' for t, v, w in samples)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog='racecar health', description='Hardware checks over time, with a saved report.'
    )
    parser.add_argument('step', nargs='?', default='all', choices=('all', *STEPS))
    parser.add_argument(
        '--seconds', type=float, default=POWER_SEC, help='power and link time (default 30)'
    )
    args = parser.parse_args(argv)

    from neoracer_ros2_driver import car_profile, data_root

    steps = DEFAULT_STEPS if args.step == 'all' else (args.step,)
    health_dir = data_root.data_dir('health')
    now = datetime.now()
    stamp = now.strftime('%Y-%m-%d %H:%M:%S')
    checks: list[Check] = []
    extra: dict[str, Any] = {}
    if 'power' in steps:
        rows, data = run_power(args.seconds, print)
        checks += rows
        extra.update(data)
    if 'link' in steps:
        rows, data = run_link(args.seconds, print)
        checks += rows
        extra.update(data)
    if 'nvme' in steps:
        print('Checking the data drive.')
        rows, data = run_nvme()
        checks += rows
        extra.update(data)
    if 'shake' in steps:
        rows, data = run_motion('shake', SHAKE_SETUP, shake_steps(), health_dir)
        checks += rows
        extra.update(data)
    if 'poke' in steps:
        rows, data = run_motion('poke', POKE_SETUP, poke_steps(poke_connectors()), health_dir)
        checks += rows
        extra.update(data)

    folder = health_dir / now.strftime('%Y%m%d_%H%M%S')
    write_report(folder, stamp, car_profile.car_info()['name'], checks, extra)
    color = use_color()
    for line in render_lines(checks, color):
        print(line)
    result = overall(checks)
    print(f'\n  RESULT {paint(result, result, color, bold=True)}   report: {folder}/report.md')
    return 1 if any(c.status == FAIL for c in checks) else 0


if __name__ == '__main__':
    sys.exit(main())
