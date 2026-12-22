#!/usr/bin/env python3
"""
Odometry scale calibration for the controller's /odom/integrated, referenced to the lidar.

Each run is bracketed by two lidar scans at rest. Scan matching
(scan_match.py) gives base_link's true motion between them, so the car may
stop anywhere. A person drives each run with the handset, mode switch UP
(manual); this tool commands nothing.

Spin: the car drives circles and stops near its start. The scan match gives
the heading change modulo 360 deg; the gyro integral picks the whole-turn
count. odometry.yaw_rate_scale = current scale x lidar / gyro. A scale far
from 1 is not written: the ESP32 sends the gyro in rad/s, so it points at the
axis settings or at a run that did not go as driven.

Drive: the car drives straight toward a wall and stops short of it.
odometry.speed_scale = current scale x lidar distance / integrated distance.

Every run and --check report two poses against the lidar. The firmware pose
is the ESP32's own, on /odom, with the board's odom scale. The integrated
estimate is what odometry.source: integrated gives with the scales in use:
/odom/integrated on the integrated source, and on the firmware source a
replay of the run's /odom speed and /imu/fused gyro through the driver's
OdomIntegrator with the controller's settings. --check judges the source in
use and lists the other one for comparison, so a fault in the integration
shows instead of hiding in a scale.

Both scales act only on the integrated source (odometry.source: integrated,
neoracer_ros2_driver/odometry.py). The firmware's own `odom scale` is not
changed here. Writes the car profile's params/odom.yaml for controller_node,
keeping the other step's value.

Before a run the tool reads odometry.source and the scales from
controller_node. It stops when they differ from the files, because the
estimates follow the values the controller runs.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import math
from pathlib import Path
import sys
import threading
import time
from typing import Any

from nav_msgs.msg import Odometry
import numpy as np
from neoracer_ros2_driver.frames import laser_mount, load_frames
from neoracer_ros2_driver.geometry import stamp_sec, yaw_of
from neoracer_ros2_driver.odometry import OdomIntegrator
import progress
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import Imu, LaserScan

sys.path.insert(0, str(Path(__file__).resolve().parent))

from calibrate_common import (  # noqa: E402, I100
    action_lines,
    backup_reminder,
    CalibratorNode,
    Criterion,
    finish_check,
    log_block,
    node_params,
    read_prompt,
    result_lines,
    run_calibrator,
    run_sequence,
    stack_config_dir,
    status_line,
    step_header,
    write_local_yaml,
)
from scan_match import (  # noqa: E402, I100
    base_motion,
    compose,
    invert,
    laser_motion,
    match_scans,
    MatchResult,
    median_ranges,
    Pose,
    scan_points,
)

CAL_NAME = 'odom'
NODE = 'controller_node'
TOOL = 'calibrate_odom.py'
REST_SECONDS = 2.0
STILL_SECONDS = 0.5
STILL_MAX_RATE = math.radians(2.0)
SETTLE_TIMEOUT = 20.0
SCALE_LIMITS = (0.8, 1.25)
SPIN_TURNS = 3
CHECK_TURNS = 2
# A spin short of this share of the circles asked for, or a drive short of
# MIN_DRIVE_M, was not driven as asked (often Enter pressed before driving);
# it is offered again rather than measured.
MIN_TURN_SHARE = 0.75
# The gyro picks the whole-turn count; beyond this from the lidar it cannot.
UNWRAP_LIMIT_DEG = 90.0
MIN_DRIVE_M = 2.0
# Scan match quality: a moved scene or a featureless corridor fails these.
MATCH_MAX_RMS_M = 0.03
# A 2.3 m drive or an 80 deg turn changes what the lidar sees: 40 to 45% of the
# points matching is normal there.
MATCH_MIN_INLIERS = 0.3
SPIN_PASS, SPIN_WARN = 0.01, 0.03
DRIVE_PASS, DRIVE_WARN = 0.02, 0.05
SCALE_KEYS = ('odometry.yaw_rate_scale', 'odometry.speed_scale')
# Read from controller_node before a run: the pose under test follows them.
LIVE_KEYS = ('odometry.source', *SCALE_KEYS)
# The gyro the integrator reads: /imu/fused after the profile's axis remap.
GYRO_TOPIC = '/imu/fused'
# The ESP32's own pose and the frame's body speed, whatever the source.
FIRMWARE_TOPIC = '/odom'
PARAM_TIMEOUT = 3.0

HANDS_OFF = f'Press Enter, then keep your hands off the car for {REST_SECONDS:.0f} seconds...'
STOPPED = 'Press Enter only when the car has stopped, then keep your hands off it...'
SPIN_PLACE = 'Place the car on the floor in the middle of the clear space.'
DRIVE_PLACE = 'Place the car on the floor facing a wall or furniture 3 to 5 meters away.'
HOW_TO_DRIVE = [
    'Drive with the handset, mode switch UP (manual).',
    'Keep the speed switch UP (slow).',
]
# On the firmware source a recalibration does not change the pose under test.
FIRMWARE_ADVICE = (
    "the driver's scales do not act on the firmware pose; "
    'odometry.source: integrated in params/odom.yaml uses them'
)
UNUSED_ON_FIRMWARE = (
    'These scales take effect only with odometry.source: integrated. '
    'The firmware pose does not change.'
)


def spin_lines(turns: int) -> list[str]:
    return [
        f'Drive the car in a circle (fully right or fully left) {turns} times.',
        'Stop the car close to where it started.',
    ]


DRIVE_LINES = [
    'Drive straight toward the wall at a steady speed.',
    'Stop at least 0.5 meters before the wall.',
]


def integrate_rate(samples: list[tuple[float, float]], bias: float = 0.0) -> float:
    """Integrate (time s, rate rad/s) samples, minus `bias`, by the trapezoid rule."""
    if len(samples) < 2:
        return 0.0
    data = np.asarray(samples, float)
    rate = data[:, 1] - bias
    return float(np.sum(0.5 * (rate[1:] + rate[:-1]) * np.diff(data[:, 0])))


def resolve_turns(lidar_rad: float, gyro_rad: float) -> float | None:
    """
    Return the true heading change: the lidar's, plus the whole turns the gyro counted.

    None when the gyro is more than UNWRAP_LIMIT_DEG from every candidate.
    """
    turn = 2 * math.pi
    true = lidar_rad + turn * round((gyro_rad - lidar_rad) / turn)
    return true if abs(true - gyro_rad) <= math.radians(UNWRAP_LIMIT_DEG) else None


def turned_enough(gyro_rad: float, turns: int) -> bool:
    """Return whether a spin turned at least MIN_TURN_SHARE of the circles asked for."""
    return abs(gyro_rad) >= MIN_TURN_SHARE * turns * 2 * math.pi


def scale_ok(scale: float) -> bool:
    return SCALE_LIMITS[0] <= scale <= SCALE_LIMITS[1]


def speed_ratio(lidar_m: float, integrated_m: float) -> float:
    """Return lidar / integrated distance: the factor the speed scale moves by."""
    return lidar_m / integrated_m if integrated_m > 0 else math.inf


def graded(error: float, passing: float, warning: float) -> str:
    return 'PASS' if abs(error) <= passing else 'WARN' if abs(error) <= warning else 'FAIL'


def source_advice(scale: str, source: str) -> str:
    """Return what to do about a pose off the lidar: only the integrated source has scales."""
    if source == 'integrated':
        return f'recalibrate the {scale} scale: racecar calibrate odom'
    return FIRMWARE_ADVICE


def spin_criterion(
    odom_deg: float, lidar_deg: float, source: str = 'integrated', judged: bool = True
) -> Criterion:
    """Grade one source's heading against the lidar; a source not in use is INFO."""
    error = odom_deg / lidar_deg - 1.0
    return Criterion(
        f'spin {source}',
        f'{odom_deg:+.1f} deg ({error:+.2%})',
        f'lidar {lidar_deg:+.1f} within {SPIN_PASS:.0%} (warn to {SPIN_WARN:.0%})',
        graded(error, SPIN_PASS, SPIN_WARN) if judged else 'INFO',
        source_advice('yaw', source) if judged else '',
    )


def drive_criterion(
    odom_m: float, lidar_m: float, source: str = 'integrated', judged: bool = True
) -> Criterion:
    """Grade one source's distance against the lidar; a source not in use is INFO."""
    error = odom_m / lidar_m - 1.0
    return Criterion(
        f'drive {source}',
        f'{odom_m:.3f} m ({error:+.2%})',
        f'lidar {lidar_m:.3f} m within {DRIVE_PASS:.0%} (warn to {DRIVE_WARN:.0%})',
        graded(error, DRIVE_PASS, DRIVE_WARN) if judged else 'INFO',
        source_advice('speed', source) if judged else '',
    )


def match_criterion(name: str, match: MatchResult) -> Criterion:
    ok = match.rms_m <= MATCH_MAX_RMS_M and match.inliers >= MATCH_MIN_INLIERS
    return Criterion(
        name,
        f'{match.rms_m * 1e3:.1f} mm RMS, {match.inliers:.0%} matched',
        f'under {MATCH_MAX_RMS_M * 1e3:.0f} mm, at least {MATCH_MIN_INLIERS:.0%}',
        'PASS' if ok else 'FAIL',
        'keep people and objects still during the run, and use a room, not a corridor',
    )


def scales_criterion(
    file_scales: tuple[float, float],
    live: tuple[float, float] | None,
    source: str = 'integrated',
) -> Criterion:
    """
    Compare the scales in params/odom.yaml with the ones controller_node is running.

    On the firmware source the scales do not act on the pose under test, so a
    difference is reported without a verdict.
    """
    yaw, speed = file_scales
    if live is None:
        return Criterion(
            'scales in use',
            f'file: yaw {yaw:g}, speed {speed:g}',
            'controller_node not reachable',
            'INFO',
        )
    if not all(math.isclose(a, b, rel_tol=1e-6) for a, b in zip(file_scales, live, strict=True)):
        measured = (
            f'controller_node: yaw {live[0]:g}, speed {live[1]:g}; '
            f'file: yaw {yaw:g}, speed {speed:g}'
        )
        if source != 'integrated':
            return Criterion('scales in use', measured, f'not used by the {source} source', 'INFO')
        return Criterion(
            'scales in use',
            measured,
            'controller_node matches the file',
            'FAIL',
            'restart teleop to load the file: racecar service restart teleop',
        )
    return Criterion('scales in use', f'yaw {yaw:g}, speed {speed:g}', '', 'INFO')


def source_note(source: str) -> str:
    """Say which pose /odom/integrated carries and where the scales act."""
    if source == 'integrated':
        return (
            '/odom/integrated comes from the integrated source, '
            'which applies the scales written here.'
        )
    return (
        f'/odom/integrated comes from the {source} pose. The scales written here act '
        'only on the integrated source (odometry.source: integrated).'
    )


def parameter_number(value: Any) -> float | None:
    """Return a double or integer ROS parameter value as a float, else None."""
    if value.type == ParameterType.PARAMETER_DOUBLE:
        return float(value.double_value)
    if value.type == ParameterType.PARAMETER_INTEGER:
        return float(value.integer_value)
    return None


def stale_files(
    live: dict[str, Any], source: str, scales: tuple[float, float], with_scales: bool
) -> str:
    """
    Return how the running controller_node differs from the files, or ''.

    The source always counts. With `with_scales` the scales count too, on the
    integrated source, where the speed scale is measured against the pose they
    produce.
    """
    running = live['odometry.source']
    if running != source:
        return f'{NODE} runs odometry.source {running}, and the files say {source}.'
    if with_scales and source == 'integrated':
        now = (float(live[SCALE_KEYS[0]]), float(live[SCALE_KEYS[1]]))
        if not all(math.isclose(a, b, rel_tol=1e-6) for a, b in zip(scales, now, strict=True)):
            return (
                f'{NODE} runs yaw scale {now[0]:g} and speed scale {now[1]:g}, '
                f'and the files say {scales[0]:g} and {scales[1]:g}.'
            )
    return ''


def pose_line(source: str, what: str, odom: float, lidar: float, passing: float) -> str:
    """Say how far one source's pose is from the lidar, beside the --check pass limit."""
    error = odom / lidar - 1.0 if lidar else math.inf
    return (
        f'{source.capitalize()} {what}: {error:+.2%} against the lidar '
        f'(the check passes within {passing:.0%}).'
    )


@dataclass(frozen=True)
class Integration:
    """The controller's odometry.* settings for the integrated source (config/odom.yaml)."""

    speed_scale: float = 1.0
    yaw_scale: float = 1.0
    zero_hold_sec: float = 1.0
    zero_max_rate_dps: float = 2.0
    bias_tau_sec: float = 30.0
    stale_sec: float = 0.25
    turn_gain: float = 0.0
    wheelbase_m: float = 0.28764
    max_steer_deg: float = 30.0


def integration_from_params(params: dict[str, Any]) -> Integration:
    """Return the integrated source's settings from controller_node's odometry.* values."""
    return Integration(
        speed_scale=float(params.get('odometry.speed_scale', 1.0)),
        yaw_scale=float(params.get('odometry.yaw_rate_scale', 1.0)),
        zero_hold_sec=float(params.get('odometry.zero_hold_sec', 1.0)),
        zero_max_rate_dps=float(params.get('odometry.zero_max_rate_dps', 2.0)),
        bias_tau_sec=float(params.get('odometry.bias_tau_sec', 30.0)),
        stale_sec=float(params.get('odometry.stale_input_sec', 0.25)),
        turn_gain=float(params.get('odometry.turn_gain', 0.0)),
        wheelbase_m=float(params.get('odometry.wheelbase_m', 0.28764)),
        max_steer_deg=float(params.get('odometry.max_steer_deg', 30.0)),
    )


def integrated_track(
    odom: list[list[float]], gyro: list[tuple[float, float]], bias: float, cfg: Integration
) -> list[tuple[float, float, float, float, float, float]]:
    """
    Replay a run through the driver's integrator, as the integrated source would run it.

    odom holds [t, x, y, yaw, v] samples from /odom, where v is the frame's
    body speed; gyro holds (t, rate) from /imu/fused with the yaw axis and
    sign applied. Each /odom sample is one step, as each `s` frame is in the
    controller, with the gyro rate at its time and the controller's scales.
    The bias estimate starts from `bias`, the first rest's mean, where the
    controller's has had time to settle. Returns (t, x, y, heading, v, omega)
    after each step, in the start frame with the heading unwrapped; empty
    without samples.
    """
    if len(odom) < 2 or len(gyro) < 2:
        return []
    rates = np.asarray(gyro, float)
    integrator = OdomIntegrator(
        zero_hold_sec=cfg.zero_hold_sec,
        zero_max_rate=math.radians(cfg.zero_max_rate_dps),
        bias_tau_sec=cfg.bias_tau_sec,
        stale_sec=cfg.stale_sec,
        turn_gain=cfg.turn_gain,
        wheelbase=cfg.wheelbase_m,
        max_steer=math.radians(cfg.max_steer_deg),
    )
    integrator.bias = bias * cfg.yaw_scale
    heading = 0.0
    track = []
    for t, _x, _y, _yaw, v in odom:
        before = integrator.state.theta
        rate = float(np.interp(t, rates[:, 0], rates[:, 1]))
        integrator.step(t, v * cfg.speed_scale, rate * cfg.yaw_scale)
        turn = integrator.state.theta - before
        heading += math.atan2(math.sin(turn), math.cos(turn))
        state = integrator.state
        track.append((t, state.x, state.y, heading, state.v, state.omega))
    return track


def integrated_motion(
    odom: list[list[float]], gyro: list[tuple[float, float]], bias: float, cfg: Integration
) -> Pose | None:
    """Return base_link's motion over a replayed run (integrated_track); None without samples."""
    track = integrated_track(odom, gyro, bias, cfg)
    if not track:
        return None
    _t, x, y, heading, _v, _w = track[-1]
    return x, y, heading


def odom_motion(poses: list[list[float]]) -> Pose:
    """Return base_link's motion from the first to the last [t, x, y, yaw, v] pose."""
    start, end = poses[0], poses[-1]
    heading = float(np.unwrap([p[3] for p in poses])[-1] - start[3])
    rel = compose(invert((start[1], start[2], start[3])), (end[1], end[2], end[3]))
    return rel[0], rel[1], heading


def path_plot(poses: list[list[float]], lidar: Pose) -> None:
    """Plot the odometry's path from the start, and where the lidar says the car ended."""
    if not progress.enabled() or not poses:
        return
    start = invert((poses[0][1], poses[0][2], poses[0][3]))
    path = [compose(start, (p[1], p[2], p[3])) for p in poses]
    progress.plot(
        'Path from the start',
        [{'name': 'odometry', 'points': [[round(x, 3), round(y, 3)] for x, y, _ in path]},
         {'name': 'lidar end', 'points': [[round(lidar[0], 3), round(lidar[1], 3)]]}],
        x='ahead (m)', y='left (m)', equal_axes=True,
    )  # fmt: skip


@dataclass(frozen=True)
class Run:
    """One run between two rest scans: the lidar's account and the odometry's."""

    lidar: Pose  # base_link motion from the scan match; heading modulo 2 pi
    match: MatchResult
    odom: Pose  # from /odom/integrated, the source in use; heading unwrapped
    gyro_rad: float  # yaw from the gyro, current scale, bias from the first rest
    firmware: Pose  # the ESP32's own pose, from /odom
    integrated: Pose  # the integrated source's estimate with the scales in use

    def poses(self) -> tuple[tuple[str, Pose], tuple[str, Pose]]:
        """Return both sources' accounts of the run, firmware first."""
        return ('firmware', self.firmware), ('integrated', self.integrated)


# Heading offsets tried around the gyro's guess. ICP converges from about
# 10 deg; a gyro scale 3% off is 32 deg after 3 turns.
GUESS_OFFSETS_DEG = tuple(range(-45, 50, 5))


# A match whose distance differs from the odometry's by more than this is a
# wrong alignment (a repeated or symmetric scene), not an odometry error: the
# check limits (2%, 5%) sit far inside it.
CONSISTENT_FRACTION, CONSISTENT_MIN_M = 0.3, 0.4


def consistent(result: MatchResult, expected: Pose) -> bool:
    """Return whether a match's translation agrees with the expected (odometry) one."""
    gap = math.hypot(result.pose[0] - expected[0], result.pose[1] - expected[1])
    return gap <= max(CONSISTENT_MIN_M, CONSISTENT_FRACTION * math.hypot(*expected[:2]))


def best_match(reference: np.ndarray, scan: np.ndarray, guesses: list[Pose]) -> MatchResult:
    """
    Return the best-quality match over the guesses, each fanned out in heading.

    guesses[0] is the odometry's motion; matches far from its translation are
    passed over while any consistent one exists.
    """
    expected = guesses[0]
    results = []
    for x, y, th in guesses:
        for offset in GUESS_OFFSETS_DEG:
            result = match_scans(reference, scan, (x, y, th + math.radians(offset)))
            results.append(result)
            good = result.inliers >= 0.95 and result.rms_m <= MATCH_MAX_RMS_M / 3
            if good and consistent(result, expected):
                return result
    pool = [r for r in results if consistent(r, expected)] or results
    return max(pool, key=lambda r: (r.inliers, -r.rms_m))


class OdomCalibrator(CalibratorNode):
    """/odom/integrated, the gyro the odometry uses, and /scan at rest."""

    def __init__(self, check: bool, report: str | None) -> None:
        super().__init__('odom_calibrator', Odometry, '/odom/integrated')
        self.check = check
        self.report = report
        params = node_params(CAL_NAME, NODE)
        self.source = str(params.get('odometry.source', 'firmware'))
        self.axis = int(params.get('odometry.yaw_rate_axis', 2))
        self.sign = float(params.get('odometry.yaw_rate_sign', 1.0))
        self.yaw_scale = float(params.get('odometry.yaw_rate_scale', 1.0))
        self.speed_scale = float(params.get('odometry.speed_scale', 1.0))
        self.integration = integration_from_params(params)
        self.laser: Pose = laser_mount(load_frames(stack_config_dir()))
        self._gyro: list[tuple[float, float]] = []
        self._firmware: list[list[float]] = []
        self._gyro_on = False
        self._last_rate = 0.0
        self._last_speed: float | None = None
        self._scans: list[list[float]] = []
        self._scan_on = False
        self._scan_meta: tuple[float, float, float, float] | None = None
        self._aux_lock = threading.Lock()
        self.create_subscription(Imu, GYRO_TOPIC, self._gyro_cb, qos_profile_sensor_data)
        self.create_subscription(
            Odometry, FIRMWARE_TOPIC, self._firmware_cb, qos_profile_sensor_data
        )
        self.create_subscription(LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data)

    def extract(self, msg: Any) -> list[float]:
        q = msg.pose.pose.orientation
        stamp = stamp_sec(msg.header.stamp)
        return [
            stamp,
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            yaw_of(q),
            msg.twist.twist.linear.x,
        ]

    def _callback(self, msg: Any) -> None:
        self._last_speed = msg.twist.twist.linear.x
        super()._callback(msg)

    def _gyro_cb(self, msg: Any) -> None:
        rate = self.sign * float(getattr(msg.angular_velocity, 'xyz'[self.axis]))
        self._last_rate = rate
        if self._gyro_on:
            stamp = stamp_sec(msg.header.stamp)
            with self._aux_lock:
                self._gyro.append((stamp, rate))

    def _firmware_cb(self, msg: Any) -> None:
        if self._gyro_on:
            sample = self.extract(msg)
            with self._aux_lock:
                self._firmware.append(sample)

    def _scan_cb(self, msg: Any) -> None:
        if self._scan_on:
            with self._aux_lock:
                self._scan_meta = (
                    msg.angle_min,
                    msg.angle_increment,
                    msg.range_min,
                    msg.range_max,
                )
                self._scans.append(list(msg.ranges))

    def _rest_scan(self) -> np.ndarray | None:
        """Return the median scan over REST_SECONDS as laser-frame points."""
        with self._aux_lock:
            self._scans = []
        self._scan_on = True
        time.sleep(REST_SECONDS)
        self._scan_on = False
        with self._aux_lock:
            ranges, meta = median_ranges(self._scans), self._scan_meta
        if ranges is None or meta is None:
            return None
        return scan_points(ranges, *meta)

    def _wait_still(self) -> bool:
        """Wait until the wheels and the gyro have been still for STILL_SECONDS."""
        deadline = time.monotonic() + SETTLE_TIMEOUT
        still_since: float | None = None
        while (now := time.monotonic()) < deadline:
            if self._last_speed == 0.0 and abs(self._last_rate) < STILL_MAX_RATE:
                still_since = still_since or now
                if now - still_since >= STILL_SECONDS:
                    return True
            else:
                still_since = None
            time.sleep(0.05)
        return False

    def measure(self, place: str, drive: list[str]) -> Run | None:
        """Run one rest scan, drive, rest scan sequence; return both accounts of it."""
        log = self.get_logger()
        log_block(log, action_lines(1, [place]))
        read_prompt(HANDS_OFF)
        with self._lock:
            self._samples = []
        with self._aux_lock:
            self._gyro = []
            self._firmware = []
        self._collecting = True
        self._gyro_on = True
        start_scan = self._rest_scan()
        with self._aux_lock:
            rest = [r for _, r in self._gyro]
        bias = float(np.mean(rest)) if rest else 0.0
        log.info(status_line('Done. You can drive now.'))
        log_block(log, action_lines(2, HOW_TO_DRIVE + drive))
        read_prompt(STOPPED)
        if not self._wait_still():
            self._collecting = self._gyro_on = False
            log.error('The car did not stop. Nothing measured.')
            return None
        end_scan = self._rest_scan()
        self._collecting = self._gyro_on = False
        log.info(status_line('Done. You can move the car now.'))
        with self._lock:
            poses = list(self._samples)
        with self._aux_lock:
            gyro = list(self._gyro)
            firmware = list(self._firmware)
        if start_scan is None or end_scan is None or len(start_scan) < 50 or len(end_scan) < 50:
            log.error('No lidar scans received. Check that teleop is running.')
            return None
        if len(poses) < 2 or len(firmware) < 2:
            log.error('No odometry received. Check that teleop is running.')
            return None
        odom = odom_motion(poses)
        integrated = (
            odom
            if self.source == 'integrated'
            else integrated_motion(firmware, gyro, bias, self.integration)
        )
        if integrated is None:
            log.error('No gyro received. Check that teleop is running.')
            return None
        gyro_rad = integrate_rate(gyro, bias) * self.yaw_scale
        # The gyro guesses the heading: it is what the scale corrects, and
        # /odom/integrated is what is under test.
        guesses = [
            laser_motion((odom[0], odom[1], gyro_rad), self.laser),
            laser_motion((0.0, 0.0, gyro_rad), self.laser),
        ]
        match = best_match(start_scan, end_scan, guesses)
        lidar = base_motion(match.pose, self.laser)
        path_plot(poses, lidar)
        return Run(lidar, match, odom, gyro_rad, odom_motion(firmware), integrated)

    def spin(self, turns: int) -> tuple[Run, float] | None:
        """Return the spin run and its true heading change (rad), or None."""
        run = self.measure(SPIN_PLACE, spin_lines(turns))
        if run is None:
            return None
        if not turned_enough(run.gyro_rad, turns):
            self.get_logger().error(
                f'The car turned {abs(math.degrees(run.gyro_rad)):.0f} deg. '
                f'Drive {turns} full circles, then stop and press Enter.'
            )
            return None
        true = resolve_turns(run.lidar[2], run.gyro_rad)
        if true is None:
            self.get_logger().error(
                f'The gyro measured {math.degrees(run.gyro_rad):+.1f} deg, more than '
                f'{UNWRAP_LIMIT_DEG:.0f} deg from the lidar. Nothing measured.'
            )
            return None
        return run, true

    def drive(self) -> Run | None:
        return self.measure(DRIVE_PLACE, DRIVE_LINES)

    def _match_ok(self, run: Run) -> bool:
        c = match_criterion('scan match', run.match)
        if c.status != 'PASS':
            advice = c.advice[:1].upper() + c.advice[1:]
            self.get_logger().error(f'Scan match too poor ({c.measured}). {advice}.')
            return False
        return True

    def run(self) -> int:
        log = self.get_logger()
        if not self.wait_for_first_message():
            return 1
        if not self._files_match_controller():
            return 1
        log.info(status_line(source_note(self.source)))
        if self.check:
            return self._run_check()
        titles = ('Step 1 of 2: gyro scale', 'Step 2 of 2: speed scale')
        steps = run_sequence(
            2,
            lambda i: log_block(log, [step_header(titles[i])]),
            lambda i: self._gyro_step() if i == 0 else self._speed_step(),
        )
        params = dict(steps.values())

        if not params:
            log.info(status_line('Nothing calibrated.'))
            return 0
        written = write_local_yaml(CAL_NAME, NODE, params, TOOL, merge=True)
        log_block(log, result_lines([f'{key}: {value}' for key, value in params.items()]))
        log.info(status_line(backup_reminder(written)))
        if self.source != 'integrated':
            log.info(status_line(UNUSED_ON_FIRMWARE))
        return 0

    def _files_match_controller(self) -> bool:
        """Return False, after saying why, when controller_node runs other values."""
        log = self.get_logger()
        live = self.live_params()
        if live is None:
            log.warning(f'{NODE} did not answer. The source and scales come from the files.')
            return True
        scales = (self.yaw_scale, self.speed_scale)
        stale = stale_files(live, self.source, scales, with_scales=not self.check)
        if stale:
            log.error(stale)
            log.error('Restart teleop so it loads the files: racecar service restart teleop')
            return False
        return True

    def _gyro_step(self) -> tuple[str, float] | None:
        """Run the spin; return the new yaw scale, or None to offer the step again."""
        log = self.get_logger()
        spun = self.spin(SPIN_TURNS)
        if spun is None or not self._match_ok(spun[0]):
            return None
        run, true = spun
        scale = true / run.gyro_rad
        rows = [
            f'Lidar {math.degrees(true):+.1f} deg, gyro {math.degrees(run.gyro_rad):+.1f} deg, '
            f'firmware {math.degrees(run.firmware[2]):+.1f} deg, '
            f'integrated {math.degrees(run.integrated[2]):+.1f} deg'
        ]
        rows += [
            pose_line(source, 'heading', pose[2], true, SPIN_PASS) for source, pose in run.poses()
        ]
        log_block(log, result_lines(rows))
        if not scale_ok(scale):
            log.error(
                f'Gyro scale {scale:.3f} is outside 0.8 to 1.25. Check imu.accel_gyro_axis_order, '
                'imu.accel_gyro_axis_sign and odometry.yaw_rate_axis, and that the car turned '
                'as many times as asked.'
            )
            return None
        if self.source == 'integrated':
            self._warn_odom_mismatch(run.odom[2], run.gyro_rad, 'heading')
        return 'odometry.yaw_rate_scale', round(self.yaw_scale * scale, 5)

    def _speed_step(self) -> tuple[str, float] | None:
        """Run the straight drive; return the new speed scale, or None to offer it again."""
        log = self.get_logger()
        run = self.drive()
        if run is None or not self._match_ok(run):
            return None
        lidar_m = math.hypot(run.lidar[0], run.lidar[1])
        firmware_m = math.hypot(run.firmware[0], run.firmware[1])
        integrated_m = math.hypot(run.integrated[0], run.integrated[1])
        rows = [
            f'Lidar {lidar_m:.3f} m, firmware {firmware_m:.3f} m, integrated {integrated_m:.3f} m'
        ]
        if lidar_m < MIN_DRIVE_M:
            log_block(log, result_lines(rows))
            log.error(
                f'The car drove {lidar_m:.2f} meters. Drive at least {MIN_DRIVE_M:g} meters.'
            )
            return None
        rows += [
            pose_line('firmware', 'distance', firmware_m, lidar_m, DRIVE_PASS),
            pose_line('integrated', 'distance', integrated_m, lidar_m, DRIVE_PASS),
        ]
        log_block(log, result_lines(rows))
        ratio = speed_ratio(lidar_m, integrated_m)
        if not scale_ok(ratio):
            log.error(
                f'The integrated estimate is off by more than 20% ({integrated_m:.3f} m '
                f'against {lidar_m:.3f} m).'
            )
            return None
        # The integrated estimate already carries the current scale.
        return 'odometry.speed_scale', round(self.speed_scale * ratio, 5)

    def _warn_odom_mismatch(self, odom_rad: float, gyro_rad: float, what: str) -> None:
        """Warn when the integrated /odom/integrated disagrees with the gyro it integrates."""
        if gyro_rad and abs(odom_rad / gyro_rad - 1.0) > SPIN_PASS:
            self.get_logger().warning(
                f'Odometry {what} {math.degrees(odom_rad):+.1f} deg differs from the gyro '
                f"{math.degrees(gyro_rad):+.1f} deg: a fault in the controller's integration, "
                'not the scale.'
            )

    def _run_check(self) -> int:
        log = self.get_logger()
        titles = (f'Step 1 of 2: spin, {CHECK_TURNS} circles', 'Step 2 of 2: straight drive')
        steps = run_sequence(
            2,
            lambda i: log_block(log, [step_header(titles[i])]),
            lambda i: self._check_spin() if i == 0 else self._check_drive(),
        )
        criteria = [c for i in sorted(steps) for c in steps[i]]
        file_scales = (self.yaw_scale, self.speed_scale)
        criteria.append(scales_criterion(file_scales, self.live_scales(), self.source))
        return finish_check(log, criteria, self.report)

    def _check_spin(self) -> list[Criterion] | None:
        spun = self.spin(CHECK_TURNS)
        if spun is None:
            return None
        run, true = spun
        return [
            match_criterion('spin scan match', run.match),
            *(
                spin_criterion(
                    math.degrees(pose[2]), math.degrees(true), source, source == self.source
                )
                for source, pose in run.poses()
            ),
            Criterion('gyro', f'{math.degrees(run.gyro_rad):+.1f} deg', '', 'INFO'),
        ]

    def _check_drive(self) -> list[Criterion] | None:
        run = self.drive()
        if run is None:
            return None
        lidar_m = math.hypot(run.lidar[0], run.lidar[1])
        if lidar_m < MIN_DRIVE_M:
            self.get_logger().error(
                f'The car drove {lidar_m:.2f} meters. Drive at least {MIN_DRIVE_M:g} meters.'
            )
            return None
        odom_m = math.hypot(run.odom[0], run.odom[1])
        if abs(lidar_m - odom_m) > max(CONSISTENT_MIN_M, CONSISTENT_FRACTION * odom_m):
            return [
                Criterion(
                    'drive distance',
                    f'lidar {lidar_m:.3f} m, odometry {odom_m:.3f} m',
                    f'within {CONSISTENT_FRACTION:.0%} of each other',
                    'FAIL',
                    'the scan match found no alignment near the odometry: run the check again '
                    'with walls or furniture in view from both ends',
                )
            ]
        return [
            match_criterion('drive scan match', run.match),
            *(
                drive_criterion(
                    math.hypot(pose[0], pose[1]), lidar_m, source, source == self.source
                )
                for source, pose in run.poses()
            ),
        ]

    def live_params(self) -> dict[str, Any] | None:
        """Return controller_node's LIVE_KEYS values, or None when it does not answer."""
        client = self.create_client(GetParameters, f'/{NODE}/get_parameters')
        if not client.wait_for_service(timeout_sec=PARAM_TIMEOUT):
            return None
        future = client.call_async(GetParameters.Request(names=list(LIVE_KEYS)))
        deadline = time.monotonic() + PARAM_TIMEOUT
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.05)
        if not future.done() or future.exception() is not None or future.result() is None:
            return None
        values = future.result().values
        if len(values) != len(LIVE_KEYS):
            return None
        source = values[0]
        if source.type != ParameterType.PARAMETER_STRING:
            return None
        # The controller declares its floats dynamically typed, so a hand-written
        # 1 in the YAML arrives as an integer.
        yaw, speed = (parameter_number(v) for v in values[1:])
        if yaw is None or speed is None:
            return None
        return {LIVE_KEYS[0]: str(source.string_value), SCALE_KEYS[0]: yaw, SCALE_KEYS[1]: speed}

    def live_scales(self) -> tuple[float, float] | None:
        """Return controller_node's (yaw, speed) scales, or None when it does not answer."""
        live = self.live_params()
        if live is None:
            return None
        return float(live[SCALE_KEYS[0]]), float(live[SCALE_KEYS[1]])


def main() -> int:
    parser = argparse.ArgumentParser(description='Odometry scale calibration against the lidar.')
    parser.add_argument('--check', action='store_true', help='check the scales in use')
    parser.add_argument('--report', help='with --check: write the result as JSON to this file')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    return run_calibrator(lambda: OdomCalibrator(args.check, args.report))


if __name__ == '__main__':
    sys.exit(main())
