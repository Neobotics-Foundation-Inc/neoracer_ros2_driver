"""
Parked checks: is the car fit to map and drive.

Pure functions over a few seconds of sensor data, with the car still. Each
returns rows of (name, status, detail, repair, link): the status is OK, WARN
or FAIL as in `racecar status`, and a row that is not OK names the step that
repairs it. scripts/neoracer_check.py samples the topics and runs them; the
Car Profile Checks page and the map viewer's gate read its results.

Ported from upstream's readiness.py. The NeoRacer's rows read the drive
board's fused IMU and its odometry, the LakiBeam's 30 Hz scan with its 270
degree live window, the board link rate from the controller's report and the
USB camera's colour stream; there is no depth stream and no IMU calibration
step. Each threshold names its source.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import asdict, dataclass
import math
from typing import Any

OK, WARN, FAIL = 'OK', 'WARN', 'FAIL'
ORDER = (OK, WARN, FAIL)
GRAVITY = 9.80665

# Gyro mean at rest, rad/s, as the board reports it on /imu/fused. The
# integrated odometry treats the car as stopped only under 2 deg/s
# (odometry.py zero_max_rate), so a bias above that drifts the heading
# parked. Upstream's values.
GYRO_OK, GYRO_FAIL = 0.01, math.radians(2.0)
# Gravity magnitude error at rest. The board's IMU carries gravity (the test
# car read x -0.54, y 0.00, z 9.97 m/s^2 at rest on 2026-12-22: 9.985 m/s^2,
# +1.8 %), so the row applies. Upstream warns past 1 % and fails past 3 %;
# no step on the Jetson calibrates the board's accelerometer, so a healthy
# NeoRacer would warn for good, and the marks are 3 % and 5 % here.
GRAVITY_OK, GRAVITY_FAIL = 0.03, 0.05
# Odometry drift over the sample with the car still, upstream's values.
DRIFT_OK_M, DRIFT_FAIL_M = 0.01, 0.05
TURN_OK_DEG, TURN_FAIL_DEG = 0.5, 2.0
# Lidar: the LakiBeam1 scans at about 30 Hz (29.6 Hz read on the test car,
# 2026-12-22). The rate thresholds take the stream shares below of that
# nominal; upstream's 6 and 3 Hz stand against its 7.2 Hz lidar.
SCAN_HZ_NOMINAL = 30.0
SCAN_HZ_OK, SCAN_HZ_FAIL = 24.0, 15.0
# A scan holds 1,440 ranges over 360 degrees, and the 90 degree rear sector
# reads as out of range (diagnose.py SCAN_RANGES), so the share of valid
# ranges is counted over the 1,080 rays of the 270 degree live window.
# The share thresholds are upstream's.
SCAN_LIVE_RAYS = 1080
SCAN_VALID_OK, SCAN_VALID_FAIL = 0.5, 0.2
# Share of a stream's nominal rate: under OK warns, under FAIL fails.
RATE_OK, RATE_FAIL = 0.8, 0.5
# Pages of the Car Profile app, relative to its address.
CALIBRATION_PAGE = 'calibration'
HEALTH_PAGE = 'handbook/health'
# The rows that read the board's IMU and odometry have no calibration step
# on the Jetson; a row that is not OK asks for a still car first.
STILL = 'Keep the car still, then check again'
# The 8080 page's own state of the pack voltage (dashboard.py), read when
# the battery guard has no estimate: 'low' warns and 'charge' fails, as the
# guard's warn and floor levels do.
SUMMARY_LEVEL = {'low': 'warn', 'charge': 'floor'}


@dataclass(frozen=True)
class Row:
    name: str
    status: str
    detail: str
    repair: str = ''
    link: str = ''

    def view(self) -> dict[str, str]:
        return asdict(self)


def row(name: str, status: str, detail: str, repair: str = '', link: str = '') -> Row:
    """Return a row; an OK row carries no repair."""
    if status == OK:
        return Row(name, OK, detail)
    return Row(name, status, detail, repair, link)


def worse(*statuses: str) -> str:
    return max(statuses, key=ORDER.index)


def worst(rows: Sequence[Row]) -> str:
    return worse(OK, *(r.status for r in rows))


def grade(value: float, ok: float, fail: float) -> str:
    """Grade a value that should stay small: OK up to `ok`, FAIL above `fail`."""
    return OK if value <= ok else WARN if value <= fail else FAIL


def grade_floor(value: float, ok: float, fail: float) -> str:
    """Grade a value that should stay large: OK from `ok` up, FAIL under `fail`."""
    return OK if value >= ok else WARN if value >= fail else FAIL


def calibration_rows(steps: Sequence[tuple[str, str, bool]], results: dict[str, Any]) -> list[Row]:
    """
    Rate the calibrations: (key, state, optional) per step, last check results by key.

    A required step not calibrated fails; a step whose last check failed warns.
    """
    missing = [key for key, state, optional in steps if state != 'calibrated' and not optional]
    failed = [key for key, *_ in steps if (results.get(key) or {}).get('result') == FAIL]
    if missing:
        detail = 'not calibrated: ' + ', '.join(missing)
        return [row('calibration', FAIL, detail, f'Calibrate {missing[0]}', CALIBRATION_PAGE)]
    if failed:
        detail = 'last check failed: ' + ', '.join(failed)
        return [row('calibration', WARN, detail, f'Calibrate {failed[0]} again', CALIBRATION_PAGE)]
    return [row('calibration', OK, 'every step calibrated')]


def imu_rows(samples: Sequence[Sequence[float]]) -> list[Row]:
    """Rate the IMU at rest from [ax, ay, az, wx, wy, wz] samples of /imu/fused."""
    if len(samples) < 10:
        return [row('gyro at rest', FAIL, 'no IMU data', 'Restart teleop', HEALTH_PAGE)]
    n = len(samples)
    mean = [sum(s[k] for s in samples) / n for k in range(6)]
    gyro = max(abs(v) for v in mean[3:])
    g = math.sqrt(sum(v * v for v in mean[:3]))
    error = (g - GRAVITY) / GRAVITY
    gyro_status = grade(gyro, GYRO_OK, GYRO_FAIL)
    gravity_status = grade(abs(error), GRAVITY_OK, GRAVITY_FAIL)
    return [
        row('gyro at rest', gyro_status, f'{gyro:.4f} rad/s', STILL, HEALTH_PAGE),
        row('gravity', gravity_status, f'{g:.3f} m/s^2 ({error:+.1%})', STILL, HEALTH_PAGE),
    ]


def odom_rows(poses: Sequence[Sequence[float]]) -> list[Row]:
    """Rate how still the odometry holds: [x, y, yaw] poses of /odom/integrated."""
    if len(poses) < 2:
        return [row('odometry still', FAIL, 'no odometry', 'Restart teleop', HEALTH_PAGE)]
    x0, y0, a0 = poses[0][:3]
    x1, y1, a1 = poses[-1][:3]
    moved = math.hypot(x1 - x0, y1 - y0)
    turned = abs(math.degrees(math.atan2(math.sin(a1 - a0), math.cos(a1 - a0))))
    status = worse(
        grade(moved, DRIFT_OK_M, DRIFT_FAIL_M), grade(turned, TURN_OK_DEG, TURN_FAIL_DEG)
    )
    detail = f'{moved * 1000:.0f} mm, {turned:.2f} deg'
    return [row('odometry still', status, detail, STILL, HEALTH_PAGE)]


def lidar_rows(scans: Sequence[tuple[int, int]], seconds: float) -> list[Row]:
    """
    Rate the lidar from (valid, total) ranges per scan over `seconds`.

    The valid share counts against the live window: a scan's total above
    SCAN_LIVE_RAYS is the rear sector, which never returns.
    """
    if not scans or seconds <= 0:
        return [row('lidar', FAIL, 'no scans', 'Check the lidar cable', HEALTH_PAGE)]
    hz = len(scans) / seconds
    live = sum(min(t, SCAN_LIVE_RAYS) for _, t in scans)
    share = min(1.0, sum(v for v, _ in scans) / max(live, 1))
    status = worse(
        grade_floor(hz, SCAN_HZ_OK, SCAN_HZ_FAIL),
        grade_floor(share, SCAN_VALID_OK, SCAN_VALID_FAIL),
    )
    detail = f'{hz:.1f} Hz, {share:.0%} valid'
    return [row('lidar', status, detail, 'Clear the lidar and check its cable', HEALTH_PAGE)]


def rate_row(name: str, hz: float | None, nominal: float) -> Row:
    if hz is None or hz <= 0:
        return row(name, FAIL, 'no data', 'Restart teleop', HEALTH_PAGE)
    status = grade_floor(hz / nominal, RATE_OK, RATE_FAIL)
    return row(name, status, f'{hz:.0f} Hz of {nominal:g}', 'Restart teleop', HEALTH_PAGE)


def teleop_row(active: bool) -> Row:
    if active:
        return row('teleop', OK, 'running')
    return row('teleop', FAIL, 'not running', 'Start teleop: racecar service start teleop')


def battery_row(battery: dict[str, Any] | None) -> Row:
    """Rate the battery from the 8080 /api/battery summary: the guard's level, else the page's."""
    if not battery or battery.get('state') == 'stale' or battery.get('volts') is None:
        return row('battery', WARN, 'no reading', 'Start teleop')
    estimate = battery.get('estimate') or {}
    detail = f"{float(battery['volts']):.2f} V"
    if estimate.get('soc') is not None:
        detail += f", {estimate['soc']:.0f}%"
    level = estimate.get('level') or SUMMARY_LEVEL.get(str(battery.get('state')), 'ok')
    status = OK if level == 'ok' else WARN if level == 'warn' else FAIL
    return row('battery', status, detail, 'Charge or swap the battery')


def health_rows(report: dict[str, Any] | None, groups: Sequence[str]) -> list[Row]:
    """Rate each named group (power, link, nvme) from a `racecar health` report."""
    rows = []
    checks = (report or {}).get('checks') or []
    for group in groups:
        mine = [c for c in checks if c.get('group') == group]
        if not mine:
            rows.append(row(f'health {group}', FAIL, 'not run', f'Run: racecar health {group}'))
            continue
        bad = [c for c in mine if c.get('status') in (FAIL, WARN)]
        status = worse(OK, *(c.get('status', OK) for c in mine if c.get('status') in ORDER))
        detail = '; '.join(f"{c['name']} {c.get('detail', '')}" for c in bad)
        detail = detail or f'{len(mine)} checks'
        rows.append(row(f'health {group}', status, detail, 'See Health checks', HEALTH_PAGE))
    return rows
