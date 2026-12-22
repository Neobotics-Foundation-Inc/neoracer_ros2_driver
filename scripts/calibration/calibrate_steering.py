#!/usr/bin/env python3
"""
Steering trim and command-to-curvature table, referenced to the lidar.

The `steering` step of `racecar calibrate`. The car drives itself while the
handset's mode switch is DOWN (autonomy); flipping it UP (manual) stops the
car. One pair of legs per steering command: with the wheels set and the car
still, it drives forward at DRIVE_MPS and stops, then backs up about the same
distance at the same steering, so it ends near where it started. Straight
first, then every left command in rising amplitude, then every right one,
then a second set at FAST_MPS that checks the table at speed. The straight
pair is driven STRAIGHT_RUNS times and the run in the middle by drift stands
for it (with two runs, the one nearer straight): on the NeoRacer test car the
straight drift at one trim spread over 6 deg/m between runs, twice the
reference car's drift spread. Every run is driven first; between runs the
operator may drive the car back to its mark with the handset, mode switch UP
(manual). Then every run is analyzed, and
the runs that could not be measured are offered to drive again. Lidar scans
at rest before and after each leg give its chord and heading change;
curvature = 2 sin(heading / 2) / chord per meter traveled, positive to the
left in both directions. No encoder distance is used.

The speeds are stated in m/s and go out as /drive values through
drive_speed.py, with this car's max_speed_mps and throttle caps. They are
upstream's intended speeds: its legs at /drive 0.25 and its speed check at 0.5
reach about 0.62 and 0.75 m/s on its firmware.

The forward legs give the table written to the car profile's
params/steering_table.yaml (neoracer_ros2_driver/steering.py reads it); the
reverse legs are written as a second table only when they differ from
forward by more than REVERSE_MATCH. The table's speed field holds the /drive
value the legs were sent for DRIVE_MPS, its trim field the board's trim in
degrees once the step has written it, and its commands are in the terms of
that trim.

The trim is the drift at command 0 divided by the slope near center (from
+/-0.25; at +/-0.5 the curvature already flattens toward full lock and
differs by side). The trim is measured in /drive steering units and applied
in the ESP32 firmware in degrees: one /drive unit is max_steering times
max_steering_angle_deg on this car (0.625 x 30 = 18.75 deg). The runs measure
with the board's trim in use, so the new trim is the board's present trim
plus the correction. A change smaller than MIN_TRIM_STEP_DEG is not written.
The trim is written through controller_node's board.steering_trim_deg, which
sends `trim set` and confirms it with `trim get`; the firmware saves it and
applies it to manual driving too. The board's trim before the write is kept
in the car profile's params/steering.yaml (trim_deg, then previous_trim_deg),
whose earlier copy goes to the profile's history. A non-zero driver
steering_trim_deg is folded into the board's trim and set to 0 in the profile.
The curved runs also report the encoder's over-read in turns as a gain for
odometry.turn_gain, which is not written.

--check drives the pair at 0 three times and the pairs at +/-0.5: the middle
heading drift at 0 within 1 deg/m passes; up to 8 deg/m warns, naming servo
and linkage play (6 deg/m between runs on the NeoRacer test car, 3 on the
reference car); beyond is a mechanical fault. The +/-0.5 legs must match the
stored table within TABLE_TOLERANCE. The board's trim must match the profile
copy; a board swap or a full flash shows as a mismatch.

--bags BAG ... analyzes recorded runs (steer_* bag folders) without driving;
a run given more than once is reduced to its middle the same way. Not with
--check, which drives.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from datetime import datetime
import math
from pathlib import Path
import sys
from typing import Any

import numpy as np
from neoracer_ros2_driver import car_profile, steering
import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))

from calibrate_common import (  # noqa: E402, I100
    action_lines,
    Criterion,
    DEADMAN,
    finish_check,
    log_block,
    node_params,
    read_prompt,
    result_lines,
    status_line,
    step_header,
    update_local_values,
    write_local_yaml,
)
from calibrate_dynamics import (  # noqa: E402
    analysis_error,
    ArmTimeout,
    Bag,
    command_edges,
    Driver,
    file_limits,
    laser_pose,
    limit_problems,
    LIMITS_ADVICE,
    PARAM_TIMEOUT_SEC,
    parameter_float,
    read_bag,
    rest_scan,
    speed_tag,
    STRAIGHT_MPS,
    TIMEOUT_ADVICE,
    WHEELBASE_M,
)
from calibrate_odom import best_match, match_criterion, resolve_turns  # noqa: E402
from drive_speed import drive_limits, drive_segments, DriveLimits, speed_command  # noqa: E402
import expected  # noqa: E402
import progress  # noqa: E402
from scan_match import (  # noqa: E402
    base_motion,
    compose,
    invert,
    laser_motion,
    MatchResult,
)

CAL_NAME = 'steering'  # the profile copy, params/steering.yaml; no node loads it
NODE = 'controller_node'
BOARD_PARAM = 'board.steering_trim_deg'
DRIVER_TRIM_PARAM = 'steering_trim_deg'
TOOL = 'calibrate_steering.py'
# Upstream drives its legs at a /drive speed of 0.25 and its speed check at 0.5,
# about 0.62 and 0.75 m/s on its indoor firmware, as in calibrate_dynamics.py.
DRIVE_MPS = 0.62
# Denser near center and around 0.5, where the curvature bends toward full lock.
COMMANDS = (0.0, 0.125, -0.125, 0.25, -0.25, 0.375, -0.375, 0.5, -0.5, 0.75, -0.75, 1.0, -1.0)
# The speed check: the same pairs at this speed for these commands.
FAST_MPS = 0.75
FAST_COMMANDS = (0.5, -0.5, 1.0, -1.0)
# Reverse is written as its own table past this difference from forward; the
# speed check reports past the same fraction.
REVERSE_MATCH = 0.10
SPEED_MATCH = 0.10
# Below this curvature (1/m) the comparison is absolute, not relative.
MATCH_FLOOR = 0.2
# --check: the +/-0.5 legs against the stored table.
TABLE_CHECK_COMMANDS = (0.0, 0.5, -0.5)
TABLE_TOLERANCE = 0.10
STEERING_TABLE = steering.NAME
# Commands used for the trim fit; full lock is past where curvature is linear.
# The trim comes from the drift at 0 and the slope from +/-CENTER_COMMAND: past
# that the curvature flattens toward full lock and differs by side.
CENTER_COMMAND = 0.25
# Smallest board trim change worth writing. The servo pulse moves in 1 us
# steps, about 0.06 deg; 0.1 deg moves the straight drift by about 0.35 deg/m
# on this wheelbase, a third of the 1 deg/m pass.
MIN_TRIM_STEP_DEG = 0.1
# Fit of the encoder over-read in turns, k x (1/cos(delta) - 1): only runs with
# enough steering to carry it.
TURN_FIT_MIN_X = 0.05
# The board's trim range; a trim past it means the servo horn or the linkage moved.
TRIM_LIMIT_DEG = 5.0
# The board prints its trim with two decimals.
TRIM_TOL_DEG = 0.01
# Straight drift at a fixed trim varied from -2.7 to +0.4 deg/m between runs on
# the reference car (servo and linkage play) and from -4.0 to +2.1 deg/m over
# eight runs on the NeoRacer test car (2026-12-22), so one straight run can set
# the trim about 1 deg off. The straight pair is driven STRAIGHT_RUNS times, in
# the calibration and in the check, and the run in the middle by forward
# curvature stands for it. Drift past DRIFT_PASS still warns, naming that play;
# past DRIFT_WARN it is beyond play.
STRAIGHT_RUNS = 3
DRIFT_PASS, DRIFT_WARN = 1.0, 8.0  # deg/m
PARAM_TIMEOUT = PARAM_TIMEOUT_SEC

PLACE = 'Place the car in the middle of the clear area. Mark where it stands.'
PAIRS = 'Each run drives forward on an arc, then backs up along it.'
BACK_TO_MARK = (
    'Between runs, you can drive the car back to its mark with the handset, '
    'mode switch UP (manual).'
)
ON_MARK = 'Set the car on its mark.'


def drive_seconds(command: float) -> float:
    # Long enough to measure, short enough that the two rest scans still
    # overlap: a turn stays under about 100 deg, and a straight leg under
    # about 1.3 m. Upstream drives its straight leg for 3.0 s on a 360 degree
    # lidar; on the NeoRacer's 270 degree lidar the 2.2 m reverse leg that
    # followed matched only 28 % of its points, under the 30 % the scan match
    # needs (the test car, 2026-12-22), so the straight leg runs 2.0 s like
    # the legs at +/-0.25.
    return 2.0 if abs(command) <= 0.25 else 1.3


def segments(command: float) -> list[tuple[float, float, float]]:
    """Return a run in m/s: wheels set while still, one drive, stop; the steering never changes."""
    return [
        (0.0, command, 2.0),
        (DRIVE_MPS, command, drive_seconds(command)),
        (0.0, command, 3.0),
    ]


# Backing up from rest, the car covers next to nothing for about this long
# (0.48 s at /drive 0.25 on upstream's reference car); the dynamics' reverse
# rise time can read far shorter. The reverse stretch learned run by run
# (next_reverse_scale) corrects the leg's length for this car.
REVERSE_START_SEC = 0.48


def reverse_seconds(forward_sec: float, speed: float, dynamics: dict[str, Any]) -> float:
    """
    Return how long to back up to cover the forward leg's distance.

    From the car's dynamics (steady speed and the time to 90% of it, each
    way, under the keys of the straight run at `speed` m/s), with at least
    REVERSE_START_SEC to get moving backward; the forward time when they are
    missing.
    """
    try:
        v_f = float(dynamics[f'steady_speed_mps_{speed_tag(speed)}'])
        v_r = abs(float(dynamics[f'steady_speed_mps_{speed_tag(-speed)}']))
        r_f = float(dynamics[f'rise_90_s_{speed_tag(speed)}'])
        r_r = float(dynamics[f'rise_90_s_{speed_tag(-speed)}'])
    except (KeyError, TypeError, ValueError):
        return forward_sec
    if v_f <= 0 or v_r <= 0:
        return forward_sec
    distance = v_f * max(forward_sec - r_f / 2.0, 0.0)
    return round(max(distance / v_r + max(r_r / 2.0, REVERSE_START_SEC), 0.5), 2)


def pair_segments(
    command: float, speed: float, dynamics: dict[str, Any], reverse_scale: float = 1.0
) -> list[tuple[float, float, float]]:
    """
    Return a pair in m/s: wheels set while still, forward, stop, back up the same way, stop.

    `reverse_scale` stretches the reverse leg; the run learns it from the
    legs it has measured (next_reverse_scale). drive_segments turns the
    speeds into /drive values for this car.
    """
    forward = drive_seconds(command)
    back = round(reverse_seconds(forward, speed, dynamics) * reverse_scale, 2)
    return [
        (0.0, command, 2.0),
        (speed, command, forward),
        (0.0, command, 3.0),
        (-speed, command, back),
        (0.0, command, 3.0),
    ]


def check_speeds(limits: DriveLimits) -> DriveLimits:
    """Return `limits` once they give every speed the runs use, each way; ValueError if not."""
    for mps in (DRIVE_MPS, FAST_MPS):
        speed_command(mps, limits)
        speed_command(-mps, limits)
    return limits


def run_name(command: float) -> str:
    """Return a bag-safe name: 0.25 -> 'l025', -0.125 -> 'r0125', 0 -> 'c0'."""
    if command == 0.0:
        return 'c0'
    tag = f'{abs(command):.3f}'.replace('.', '').rstrip('0').ljust(2, '0')
    return ('l' if command > 0 else 'r') + tag


def describe(command: float) -> str:
    side = 'straight' if command == 0.0 else 'left' if command > 0 else 'right'
    return f'steering {command:+g} ({side})'


# The learned reverse stretch stays within these bounds.
REVERSE_SCALE_LIMITS = (0.7, 2.0)


def next_reverse_scale(scale: float, forward: Arc, reverse: Arc) -> float:
    """Return the reverse stretch that would have made the last reverse leg match its forward."""
    if not forward.lidar_arc_m > 0 or not reverse.lidar_arc_m > 0:
        return scale
    lo, hi = REVERSE_SCALE_LIMITS
    return round(min(hi, max(lo, scale * forward.lidar_arc_m / reverse.lidar_arc_m)), 3)


def plan_order(commands: tuple[float, ...], speed: float) -> list[tuple[float, float]]:
    """Return straight first, then the left commands rising, then the right ones."""
    left = sorted(c for c in commands if c > 0)
    right = sorted((c for c in commands if c < 0), reverse=True)
    straight = [0.0] if 0.0 in commands else []
    return [(c, speed) for c in straight + left + right]


def parse_pair_name(name: str) -> tuple[float, float] | None:
    """Return (command, m/s) from a bag folder name ending in pair_name(), or None."""
    import re

    m = re.search(r'steer_(c0|[lr]\d+)_s(\d+)$', name)
    if not m:
        return None

    def value(digits: str) -> float:
        return int(digits) / 10 ** (len(digits) - 1)

    run, tag = m.groups()
    # The speed tag names the straight run of calibrate_dynamics.py that
    # drives at the same speed: 025 is 0.62 m/s.
    speed = STRAIGHT_MPS.get(tag)
    if speed is None:
        return None
    command = 0.0 if run == 'c0' else value(run[1:]) * (1 if run[0] == 'l' else -1)
    return command, speed


def pair_name(command: float, speed: float) -> str:
    """Return a bag-safe name for a pair at `speed` m/s: 'l025_s025', 'c0_s05'."""
    return f'{run_name(command)}_s{speed_tag(speed)}'


def arc_curvature(heading_rad: float, chord_m: float) -> float:
    """Return the curvature (1/m, + left) of an arc with this heading change and chord."""
    if chord_m <= 0.0:
        return math.nan
    return 2.0 * math.sin(heading_rad / 2.0) / chord_m


def curvature_plot(done: dict[tuple[float, float], tuple[Arc, Arc]]) -> None:
    """Plot curvature by steering command, forward and reverse, with the stored table."""
    if not progress.enabled() or not done:
        return
    series = []
    for leg, name in ((0, 'forward'), (1, 'reverse')):
        for speed in sorted({sp for _, sp in done}):
            pts = sorted(
                [c, round(pair[leg].curvature, 4)] for (c, sp), pair in done.items() if sp == speed
            )
            series.append({'name': f'{name} at {speed:g} m/s', 'points': pts})
    stored = steering.load()
    if stored is not None:
        table = zip(stored.command, stored.curvature, strict=True)
        series.append({'name': 'stored table', 'points': [[c, k] for c, k in table]})
    progress.plot(
        'Curvature by steering command',
        series,
        x='steering command',
        y='curvature (1/m)',
        kind='scatter',
    )


def degrees_per_command(limits: dict[str, dict[str, float]]) -> float:
    """
    Return the degrees on the board's steering command for one /drive steering unit.

    The throttle node scales /drive by max_steering onto /motor, and the
    controller sends /motor times max_steering_angle_deg to the board, which
    adds its trim in the same degrees.
    """
    return (
        limits['throttle_node']['max_steering']
        * limits['controller_node']['max_steering_angle_deg']
    )


def new_board_trim(board_deg: float, driver_deg: float, correction_deg: float) -> float:
    """
    Return the board trim that drives straight, the driver's trim folded in.

    The runs measure with both trims in use; the driver's goes to 0 afterwards.
    """
    return board_deg + driver_deg + correction_deg


@dataclass(frozen=True)
class Arc:
    command: float
    curvature: float  # 1/m, + left
    heading_deg: float
    chord_m: float
    match: MatchResult
    odom_heading_deg: float = math.nan  # /odom/integrated over the same run
    odom_chord_m: float = math.nan
    encoder_m: float = math.nan  # /odom/integrated path length over the run
    lidar_arc_m: float = math.nan  # arc length from the lidar chord and heading
    speed: float = DRIVE_MPS  # the leg's speed as /motor recorded it; negative backs up
    motion: tuple[float, float, float] = (0.0, 0.0, 0.0)  # base_link start -> end


@dataclass(frozen=True)
class TrimFit:
    trim_delta: float  # command that drives straight, in the current trim's terms
    drift_deg_per_m: float  # curvature at command 0, deg/m
    gain_left: float  # curvature per unit command near center, 1/m
    gain_right: float


def fit_trim(arcs: list[Arc]) -> TrimFit | None:
    """
    Return the trim from the drift at 0 and the center slope; None without them.

    Needs the run at 0 and at least one of +/-CENTER_COMMAND.
    """
    by = {a.command: a.curvature for a in arcs}
    if 0.0 not in by:
        return None
    k0 = by[0.0]
    left = (by[CENTER_COMMAND] - k0) / CENTER_COMMAND if CENTER_COMMAND in by else math.nan
    right = (k0 - by[-CENTER_COMMAND]) / CENTER_COMMAND if -CENTER_COMMAND in by else math.nan
    slopes = [g for g in (left, right) if math.isfinite(g) and g > 0]
    if not slopes:
        return None
    return TrimFit(
        trim_delta=float(-k0 / np.mean(slopes)),
        drift_deg_per_m=math.degrees(k0),
        gain_left=float(left),
        gain_right=float(right),
    )


Key = tuple[float, float]
Pair = tuple[Arc, Arc]


def with_repeats(plan: list[Key]) -> list[Key]:
    """Return `plan` with its straight run repeated STRAIGHT_RUNS times, in place."""
    return [key for key in plan for _ in range(STRAIGHT_RUNS if key[0] == 0.0 else 1)]


def middle_pair(pairs: list[Pair]) -> Pair:
    """
    Return the pair whose forward curvature is the middle of `pairs`.

    With an even count, the one nearer straight of the two middle ones: the
    trim then moves only on the clearer evidence.
    """
    ranked = sorted(pairs, key=lambda pair: pair[0].curvature)
    half = len(ranked) // 2
    if len(ranked) % 2:
        return ranked[half]
    return min((ranked[half - 1], ranked[half]), key=lambda pair: abs(pair[0].curvature))


def reduce_runs(measured: list[tuple[Key, Pair]]) -> dict[Key, Pair]:
    """Return one pair per run: the middle one where a run was measured more than once."""
    by_key: dict[Key, list[Pair]] = {}
    for key, pair in measured:
        by_key.setdefault(key, []).append(pair)
    return {
        key: middle_pair(pairs) if len(pairs) > 1 else pairs[0] for key, pairs in by_key.items()
    }


def repeats_line(key: Key, pairs: list[Pair], chosen: Pair) -> str:
    """Describe the runs measured for `key` and the one that stands for them."""
    command, speed = key
    if command == 0.0:
        values = ', '.join(f'{math.degrees(pair[0].curvature):+.2f}' for pair in pairs)
        picked = f'{math.degrees(chosen[0].curvature):+.2f} deg/m'
    else:
        values = ', '.join(f'{pair[0].curvature:+.3f}' for pair in pairs)
        picked = f'{chosen[0].curvature:+.3f}/m'
    picked_how = 'the middle one' if len(pairs) % 2 else 'the one nearer straight'
    return (
        f'{describe(command)} at {speed:g} m/s: {len(pairs)} runs measured ({values}); '
        f'{picked_how}, {picked}, stands for them.'
    )


def runs_text(keys: list[Key]) -> str:
    """Name the runs in `keys`, a repeated one once with its count."""
    counts: dict[Key, int] = {}
    for key in keys:
        counts[key] = counts.get(key, 0) + 1
    return ', '.join(
        f'{c:+g} at {sp:g} m/s' + (f' ({n} runs)' if n > 1 else '')
        for (c, sp), n in counts.items()
    )


def measure_arc(bag: Bag, laser: Any, command: float) -> Arc | None:
    """
    Return the arc of one constant-steering run, from its two rest scans.

    `command` is the steering sent on /drive; the board adds its own trim.
    """
    # The run's own drive is the last motion: the operator may have driven the
    # car into place with the handset while the recording waited for the flip.
    edges = command_edges(bag)
    launch = next((e for e in reversed(edges) if e[1] != 0.0), None)
    if launch is None:
        return None
    end = float(bag.odom_t[-1])
    return measure_leg(bag, laser, command, launch[0], launch[1], (end - 2.0, end))


def measure_pair(bag: Bag, laser: Any, command: float) -> tuple[Arc | None, Arc | None]:
    """Return the forward and reverse arcs of a pair run (pair_segments)."""
    # The pair is the last motion in the bag (see measure_arc): the last
    # reverse launch, and the last forward launch before it.
    edges = command_edges(bag)
    starts = [
        e for prev, e in zip(edges, edges[1:], strict=False) if prev[1] == 0.0 and e[1] != 0.0
    ]
    rev = next((e for e in reversed(starts) if e[1] < 0.0), None)
    fwd = next((e for e in reversed(starts) if e[1] > 0.0 and rev and e[0] < rev[0]), None)
    if fwd is None or rev is None:
        return None, None
    end = float(bag.odom_t[-1])
    return (
        measure_leg(bag, laser, command, fwd[0], fwd[1], (rev[0] - 1.5, rev[0] - 0.1)),
        measure_leg(bag, laser, command, rev[0], rev[1], (end - 2.0, end)),
    )


def measure_leg(
    bag: Bag,
    laser: Any,
    command: float,
    launch_t: float,
    speed: float,
    end_window: tuple[float, float],
) -> Arc | None:
    """Return one leg's arc: rest scans just before launch_t and in end_window."""
    start = rest_scan(bag, launch_t - 1.5, launch_t - 0.1)
    end = rest_scan(bag, *end_window)
    if len(start) < 50 or len(end) < 50:
        return None
    i0 = int(np.searchsorted(bag.odom_t, launch_t - 0.1))
    i1 = min(int(np.searchsorted(bag.odom_t, end_window[1], side='right')), len(bag.odom_t)) - 1
    if i1 <= i0:
        return None
    a, b = tuple(bag.odom[i0]), tuple(bag.odom[i1])
    rel = compose(invert(a), b)
    heading = float(bag.odom[i1, 2] - bag.odom[i0, 2])
    guesses = [
        laser_motion((rel[0], rel[1], heading), laser),
        laser_motion((0, 0, heading), laser),
    ]
    match = best_match(start, end, guesses)
    motion = base_motion(match.pose, laser)
    true = resolve_turns(motion[2], heading)
    if true is None:
        return None
    chord = math.hypot(motion[0], motion[1])
    half = true / 2.0
    arc_m = chord * (half / math.sin(half)) if abs(half) > 1e-6 else chord
    # Per meter traveled: backing up turns the heading the other way.
    direction = 1.0 if speed > 0 else -1.0
    return Arc(
        command,
        direction * arc_curvature(true, chord),
        math.degrees(true),
        chord,
        match,
        math.degrees(heading),
        math.hypot(rel[0], rel[1]),
        float(bag.path_m[i1] - bag.path_m[i0]),
        abs(arc_m),
        speed,
        (float(motion[0]), float(motion[1]), float(true)),
    )


@dataclass(frozen=True)
class TurnFit:
    gain: float  # k for odometry.turn_gain
    straight_ratio: float  # encoder / lidar on the straight runs (the session's baseline)
    runs: int


def fit_turn_gain(arcs: list[Arc], current_gain: float, wheelbase: float) -> TurnFit | None:
    """
    Fit k in encoder / lidar = baseline (1 + k (1/cos(delta) - 1)) over the curved runs.

    The baseline is the straight runs of the same session, so a speed_scale
    error cancels. /odom/integrated already divides by the current gain's
    factor, which is put back first. None without a straight run and two
    curved runs that carry the fit.
    """
    straight = [
        a.encoder_m / a.lidar_arc_m for a in arcs if a.command == 0.0 and a.lidar_arc_m > 0
    ]
    if not straight:
        return None
    base = float(np.mean(straight))
    xs, ys = [], []
    for a in arcs:
        if a.command == 0.0 or not a.lidar_arc_m > 0:
            continue
        x = 1.0 / math.cos(math.atan(wheelbase * abs(a.curvature))) - 1.0
        if x < TURN_FIT_MIN_X:
            continue
        ratio = (a.encoder_m / a.lidar_arc_m) / base * (1.0 + current_gain * x)
        xs.append(x)
        ys.append(ratio - 1.0)
    if len(xs) < 2:
        return None
    xa, ya = np.array(xs), np.array(ys)
    return TurnFit(float(xa @ ya / (xa @ xa)), base, len(xs))


# The odometry heading is calibrated to well under 1%; a scan match further
# off than this has locked onto the wrong alignment.
MAX_HEADING_DISAGREEMENT_DEG = 10.0
# The encoder reads up to about 4% high in turns; beyond this the match is wrong.
MAX_CHORD_DISAGREEMENT = 0.15
# Backing up at tight steering the wheels slip at the start and the encoder
# read up to twice the lidar's distance, so a reverse leg's lidar chord may be
# this short a share of the odometry's (a wrong match in a forward leg once
# read a third).
MIN_REVERSE_CHORD_SHARE = 0.4


def arc_problem(arc: Arc) -> str:
    """Return why an arc's measurement cannot be trusted, or '' when it can."""
    gate = match_criterion('scan match', arc.match)
    if gate.status != 'PASS':
        return f'Scan match too poor ({gate.measured}).'
    gap = abs(arc.heading_deg - arc.odom_heading_deg)
    if gap > MAX_HEADING_DISAGREEMENT_DEG:
        return (
            f'The lidar measured {arc.heading_deg:+.1f} deg and the odometry '
            f'{arc.odom_heading_deg:+.1f} deg.'
        )
    ratio = arc.chord_m / arc.odom_chord_m
    low = MIN_REVERSE_CHORD_SHARE if arc.speed < 0 else 1.0 - MAX_CHORD_DISAGREEMENT
    if ratio > 1.0 + MAX_CHORD_DISAGREEMENT or ratio < low:
        return (
            f'The lidar measured a {arc.chord_m:.2f} m chord and the odometry '
            f'{arc.odom_chord_m:.2f} m.'
        )
    return ''


def drift_criterion(drift: float, runs: tuple[float, ...] = ()) -> Criterion:
    """Grade the straight drift in deg/m; `runs` are the drifts it is the middle of."""
    status = 'PASS' if abs(drift) <= DRIFT_PASS else 'WARN' if abs(drift) <= DRIFT_WARN else 'FAIL'
    measured = f'{drift:+.2f} deg/m ({"left" if drift > 0 else "right"})'
    if len(runs) > 1:
        how = 'the middle of' if len(runs) % 2 else 'the one nearer straight of'
        measured += f', {how} ' + ', '.join(f'{run:+.2f}' for run in runs)
    return Criterion(
        'straight drift',
        measured,
        f'within {DRIFT_PASS} deg/m (warn to {DRIFT_WARN})',
        status,
        (
            'Run the check again. If the drift stays, run racecar calibrate steering'
            if status == 'WARN'
            else 'beyond servo and linkage play: check the servo horn and the steering '
            'linkage, then racecar calibrate steering'
        ),
    )


def trim_criterion(copy_deg: float | None, board_deg: float | None) -> Criterion:
    """Compare the board's trim, read live, with the car profile's copy."""
    if board_deg is None:
        shown = 'no profile copy' if copy_deg is None else f'profile copy {copy_deg:+.2f} deg'
        return Criterion('board trim', shown, f'{NODE} not reachable', 'INFO')
    if not math.isfinite(board_deg):
        return Criterion(
            'board trim',
            'unknown',
            "the controller reads the board's trim",
            'FAIL',
            "the controller did not read the board's trim at start: check the ESP32 "
            'link, then racecar service restart teleop',
        )
    if copy_deg is None:
        return Criterion('board trim', f'{board_deg:+.2f} deg; no profile copy yet', '', 'INFO')
    if abs(board_deg - copy_deg) > TRIM_TOL_DEG:
        return Criterion(
            'board trim',
            f'board {board_deg:+.2f} deg; profile copy {copy_deg:+.2f} deg',
            'the board matches the profile copy',
            'FAIL',
            'a new board or a full flash: set it back with ros2 param set '
            f'/{NODE} {BOARD_PARAM} {copy_deg:.2f}, or recalibrate: racecar calibrate steering',
        )
    return Criterion('board trim', f'{board_deg:+.2f} deg, as the profile copy', '', 'INFO')


def driver_trim_criterion(driver_deg: float) -> Criterion | None:
    """Warn when the driver adds its own trim on top of the board's; None when it is 0."""
    if abs(driver_deg) < 1e-9:
        return None
    return Criterion(
        'driver trim',
        f'{DRIVER_TRIM_PARAM} {driver_deg:+.2f} deg',
        '0, with the trim on the board',
        'WARN',
        "it adds to the board's trim; racecar calibrate steering folds it into the board",
    )


def profile_copy() -> float | None:
    """Return the trim_deg of the profile's params/steering.yaml, or None."""
    try:
        data = yaml.safe_load(car_profile.param_path(CAL_NAME).read_text()) or {}
    except (OSError, yaml.YAMLError):
        return None
    value = data.get('trim_deg') if isinstance(data, dict) else None
    return float(value) if isinstance(value, (int, float)) else None


def table_lines(arcs: list[Arc]) -> list[str]:
    lines = ['Command  Curvature   Radius    Wheel angle (bicycle)']
    for a in sorted(arcs, key=lambda a: a.command):
        radius = 1.0 / a.curvature if a.curvature else math.inf
        angle = math.degrees(math.atan(WHEELBASE_M * a.curvature))
        lines.append(
            f'{a.command:+6.2f}  {a.curvature:+7.3f}/m  {radius:+7.3f} m  {angle:+6.1f} deg'
        )
    return lines


def differs(a: float, b: float, fraction: float) -> bool:
    """Return True when two curvatures differ by more than `fraction` (absolute near zero)."""
    return abs(a - b) > fraction * max(abs(a), abs(b), MATCH_FLOOR)


def compare_lines(
    title: str, base: dict[float, float], other: dict[float, float], fraction: float
) -> tuple[list[str], bool]:
    """Return lines comparing two {command: curvature} sets and whether any differs."""
    lines, any_off = [title], False
    for c in sorted(set(base) & set(other)):
        off = differs(base[c], other[c], fraction)
        any_off |= off
        lines.append(
            f'{c:+6.3f}  {base[c]:+7.3f}/m  {other[c]:+7.3f}/m'
            + (f'  differs by more than {fraction:.0%}' if off else '')
        )
    return lines, any_off


# At full lock the curvature is flat; a later command reading lower by up to
# this share of the flat value is measurement scatter and is pooled.
SATURATION_TOL = 0.08


def pool_flat(commands: list[float], curvature: list[float]) -> tuple[list[float], list[str], str]:
    """
    Make the curvature non-decreasing by pooling neighbors that fall.

    Returns the pooled curvature, one line per pooled stretch, and a problem
    when a fall is past SATURATION_TOL (the table is then not written).
    """
    blocks: list[list[float]] = []  # [sum, count, first index]
    for i, k in enumerate(curvature):
        blocks.append([k, 1, i])
        while len(blocks) > 1 and blocks[-2][0] / blocks[-2][1] > blocks[-1][0] / blocks[-1][1]:
            k2, n2, _ = blocks.pop()
            blocks[-1][0] += k2
            blocks[-1][1] += n2
    out: list[float] = []
    notes: list[str] = []
    for total, count, first in blocks:
        mean = total / count
        out += [round(mean, 4)] * int(count)
        if count == 1:
            continue
        idx = range(int(first), int(first) + int(count))
        spread = max(abs(curvature[j] - mean) for j in idx)
        names = ', '.join(f'{commands[j]:+g} ({curvature[j]:+.3f})' for j in idx)
        if spread > SATURATION_TOL * max(abs(mean), MATCH_FLOOR):
            return out, notes, f'curvature falls across {names} by more than {SATURATION_TOL:.0%}'
        notes.append(f'Flat at {mean:+.3f}/m (full lock): {names}')
    return out, notes, ''


def build_table(
    forward: dict[float, float],
    reverse: dict[float, float] | None,
    trim_deg: float,
    shift: float,
    speed: float,
    measured: str,
) -> steering.SteeringTable:
    """
    Return the table in the terms of the trim that will be in use.

    A command c sent with the old trim gives the wheels the same angle as
    c - shift with the new one, where `shift` is the trim change in /drive
    units. `trim_deg` is the board's trim the table is written with, and
    `speed` the /drive value the legs were sent.
    """
    cmds = sorted(forward)
    return steering.SteeringTable(
        tuple(round(c - shift, 4) for c in cmds),
        tuple(forward[c] for c in cmds),
        tuple(reverse[c] for c in cmds) if reverse else None,
        round(speed, 4),
        round(trim_deg, 2),
        measured,
    )


def table_written_line(table: steering.SteeringTable) -> str:
    """Return the line that reports a written table: the full lock radii and the reverse."""
    right, left = table.max_curvature()
    reverse = 'has its own table' if table.curvature_reverse else 'uses the same table'
    return (
        f'Steering table written: full lock {1 / left:.3f} m left, {-1 / right:.3f} m right '
        f'radius; reverse {reverse}.'
    )


def table_criteria(
    stored: steering.SteeringTable | None,
    results: dict[tuple[float, float], tuple[Arc, Arc]],
    trim_deg: float | None,
    deg_per_command: float,
) -> list[Criterion]:
    """Compare the measured legs at +/-0.5 with the stored table."""
    if stored is None:
        return [
            Criterion('steering table', 'not measured', '', 'FAIL', 'racecar calibrate steering')
        ]
    # The stored commands are in the terms of the board trim it was written
    # with; a trim changed since then moves the wheels by the difference, in
    # /drive units. An unknown trim reads as unchanged.
    shift = (trim_deg - stored.trim) / deg_per_command if trim_deg is not None else 0.0
    out = []
    for (command, _speed), arcs in sorted(results.items()):
        if command == 0.0:
            continue
        wheel = command + shift
        for arc, reverse in ((arcs[0], False), (arcs[1], True)):
            want = stored.curvature_for(wheel, reverse=reverse)
            off = differs(arc.curvature, want, TABLE_TOLERANCE)
            out.append(
                Criterion(
                    f'table {command:+g} {"reverse" if reverse else "forward"}',
                    f'{arc.curvature:+.3f}/m (table {want:+.3f}/m)',
                    f'within {TABLE_TOLERANCE:.0%}',
                    'FAIL' if off else 'PASS',
                    'the steering changed: racecar calibrate steering',
                )
            )
    return out


class SteeringCalibrator:
    def __init__(self, check: bool, report: str | None, bags: list[Path] | None = None) -> None:
        # Before the node starts: limits that cannot give the speeds raise here.
        self.limits = check_speeds(drive_limits())
        self.deg_per_command = degrees_per_command(file_limits())
        self.check = check
        self.report = report
        self.bags = bags or []
        self.driver = Driver()
        self.log = self.driver.log
        self.laser = laser_pose()
        self.dynamics = car_profile.read_yaml(car_profile.param_path('dynamics'))
        # Per run: how much longer the reverse leg must run to come back,
        # learned from that run's last analysis.
        self.reverse_scale: dict[tuple[float, float], float] = {}
        # Every pair measured, in order, before a repeated run is reduced to its middle.
        self.measured: list[tuple[Key, Pair]] = []

    def drive_pairs(self, plan: list[Key]) -> list[tuple[Key, Path]]:
        """Drive every (command, m/s) run in order; return each run's bag, in order."""
        log = self.log
        bags: list[tuple[Key, Path]] = []
        for i, key in enumerate(plan):
            command, speed = key
            while True:
                title = f'Run {i + 1} of {len(plan)}: {describe(command)}, {speed:g} m/s'
                log_block(log, [step_header(title)])
                log_block(log, action_lines(1, [ON_MARK]))
                plan_mps = pair_segments(
                    command, speed, self.dynamics, self.reverse_scale.get(key, 1.0)
                )
                segments_out = drive_segments(plan_mps, self.limits)
                bag = self.driver.drive(pair_name(command, speed), segments_out, prefix='steer')
                if bag is not None:
                    bags.append((key, bag))
                    break
                # Something else held the car: the operator says when to run it again.
                if self.driver.refused:
                    read_prompt('Press Enter to run it again: ')
                    continue
                # No flip within the wait ends the step; a stop runs the pair again.
                if self.driver.timed_out:
                    raise ArmTimeout
                log.info(status_line('The run stopped before the end. It runs again.'))
        return bags

    def analyze(self, bags: list[tuple[Key, Path]]) -> tuple[list[tuple[Key, Pair]], list[Key]]:
        """Measure every run's two legs; return the measured runs and the failed ones."""
        log = self.log
        done: list[tuple[Key, Pair]] = []
        failed: list[Key] = []
        # The stretch each run was driven with. A run driven more than once
        # learns from that stretch, not from the repeat analyzed before it.
        driven_with = dict(self.reverse_scale)
        log.info(status_line(f'Analyzing {len(bags)} runs...'))
        for i, (key, path) in enumerate(bags):
            command, speed = key
            label = f'{i + 1} of {len(bags)}, {describe(command)}, {speed:g} m/s'
            try:
                fwd, rev = measure_pair(read_bag(path), self.laser, command)
            except (ValueError, StopIteration) as exc:
                log.error(f'{label}: {analysis_error(exc)}. Its bag is {path}.')
                failed.append(key)
                continue
            problems = [
                f'{leg} leg: ' + (arc_problem(arc) if arc else 'the lidar could not measure it')
                for leg, arc in (('forward', fwd), ('reverse', rev))
                if arc is None or arc_problem(arc)
            ]
            if problems or fwd is None or rev is None:
                log.error(f'{label}: ' + ' '.join(problems))
                failed.append(key)
                continue
            self.reverse_scale[key] = next_reverse_scale(driven_with.get(key, 1.0), fwd, rev)
            slip = rev.chord_m / rev.odom_chord_m
            log.info(
                status_line(
                    f'{label}: forward {fwd.curvature:+.3f}/m, reverse {rev.curvature:+.3f}/m'
                    + (f' (wheels slipped backing up: {1 - slip:.0%})' if slip < 0.85 else '')
                )
            )
            done.append((key, (fwd, rev)))
        curvature_plot(reduce_runs(done))
        return done, failed

    def recorded_pairs(self) -> dict[Key, Pair]:
        """Analyze every bag given with --bags, oldest first; nothing is driven."""
        bags: list[tuple[Key, Path]] = []
        for path in sorted(self.bags):
            key = parse_pair_name(path.name)
            if key is None:
                self.log.error(f'{path.name}: not a steering run; skipped.')
                continue
            bags.append((key, path))
        measured, failed = self.analyze(bags)
        if failed:
            self.log.info(status_line(f'Not measured: {runs_text(failed)}.'))
        return self._reduce(measured)

    def _reduce(self, measured: list[tuple[Key, Pair]]) -> dict[Key, Pair]:
        """Keep every measured pair; return one per run, naming the one standing for repeats."""
        self.measured = measured
        results = reduce_runs(measured)
        for key, chosen in results.items():
            pairs = [pair for k, pair in measured if k == key]
            if len(pairs) > 1:
                self.log.info(status_line(repeats_line(key, pairs, chosen)))
        return results

    def _straight_drifts(self) -> tuple[float, ...]:
        """Return the drift in deg/m of every straight pair measured at DRIVE_MPS."""
        return tuple(
            math.degrees(pair[0].curvature)
            for key, pair in self.measured
            if key == (0.0, DRIVE_MPS)
        )

    def run_pairs(self, plan: list[Key]) -> dict[Key, Pair]:
        """
        Drive every run, then analyze them all, then offer the failed ones again.

        The operator may finish without the failed runs (s at the prompt). A
        run the plan holds more than once ends as the middle of its pairs.
        """
        log = self.log
        log_block(log, action_lines(1, [PLACE, PAIRS, BACK_TO_MARK, *DEADMAN.split('\n')]))
        read_prompt('Press Enter when the car is in place. ')
        measured, failed = self.analyze(self.drive_pairs(plan))
        while failed:
            names = runs_text(failed)
            log.info(status_line(f'{len(failed)} runs need to be driven again: steering {names}.'))
            answer = read_prompt('Press Enter to drive them again, and s to skip them: ')
            if answer.strip().lower() == 's':
                break
            again, failed = self.analyze(self.drive_pairs(failed))
            measured += again
        return self._reduce(measured)

    def live_values(self) -> dict[str, float | None] | None:
        """Return the board's and the driver's trims from controller_node; None if it is silent."""
        from rcl_interfaces.srv import GetParameters

        node = self.driver.node
        names = [BOARD_PARAM, DRIVER_TRIM_PARAM]
        client = node.create_client(GetParameters, f'/{NODE}/get_parameters')
        try:
            if not client.wait_for_service(timeout_sec=PARAM_TIMEOUT):
                return None
            future = client.call_async(GetParameters.Request(names=names))
            self.driver.rclpy.spin_until_future_complete(node, future, timeout_sec=PARAM_TIMEOUT)
            result = future.result() if future.done() else None
        finally:
            node.destroy_client(client)
        if result is None or len(result.values) != len(names):
            return None
        return {n: parameter_float(v) for n, v in zip(names, result.values, strict=True)}

    def write_board(self, trim_deg: float) -> tuple[bool, str]:
        """Set board.steering_trim_deg; return (accepted, the controller's reason)."""
        from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
        from rcl_interfaces.srv import SetParameters

        node = self.driver.node
        client = node.create_client(SetParameters, f'/{NODE}/set_parameters')
        try:
            if not client.wait_for_service(timeout_sec=PARAM_TIMEOUT):
                return False, f'{NODE} did not answer'
            value = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=trim_deg)
            request = SetParameters.Request(parameters=[Parameter(name=BOARD_PARAM, value=value)])
            future = client.call_async(request)
            self.driver.rclpy.spin_until_future_complete(node, future, timeout_sec=PARAM_TIMEOUT)
            result = future.result() if future.done() else None
        finally:
            node.destroy_client(client)
        if result is None or not result.results:
            return False, f'{NODE} did not answer'
        outcome = result.results[0]
        return bool(outcome.successful), str(outcome.reason)

    def run(self) -> int:
        try:
            if not self.bags:
                problems = limit_problems(self.driver.live_limits(), file_limits())
                if problems:
                    for problem in problems:
                        self.log.error(problem)
                    self.log.error(LIMITS_ADVICE)
                    return 1
            return self._check() if self.check else self._calibrate()
        except ArmTimeout:
            self.log.error(TIMEOUT_ADVICE)
            return 1
        finally:
            self.driver.close()

    def _board_now(self) -> tuple[float, float] | None:
        """Return the board's and the driver's trims, after saying why when they are missing."""
        live = self.live_values()
        if live is None:
            self.log.error(f'{NODE} did not answer with its parameters. Is teleop running?')
            return None
        board = live[BOARD_PARAM]
        if board is None or not math.isfinite(board):
            self.log.error(
                f"The controller has not read the board's trim ({BOARD_PARAM} is unknown). "
                'Check the ESP32 link, then racecar service restart teleop.'
            )
            return None
        return board, live[DRIVER_TRIM_PARAM] or 0.0

    def _keep_copy(self, board: float) -> list[Path]:
        """Save the board's present trim in the profile before it changes, when not saved yet."""
        copy = profile_copy()
        if copy is not None and abs(copy - board) <= TRIM_TOL_DEG:
            return []
        self.log.info(
            status_line(
                f"Saving the board's present trim, {board:+.2f} deg, in the car profile "
                'before changing it.'
            )
        )
        return update_local_values(CAL_NAME, {'trim_deg': round(board, 2)}, TOOL)

    def _calibrate(self) -> int:
        log = self.log
        now = self._board_now()
        if now is None:
            return 1
        board, driver_trim = now
        log.info(status_line(f"The board's steering trim is {board:+.2f} deg now."))
        plan = with_repeats(plan_order(COMMANDS, DRIVE_MPS) + plan_order(FAST_COMMANDS, FAST_MPS))
        results = self.recorded_pairs() if self.bags else self.run_pairs(plan)
        base = {c: arcs for (c, sp), arcs in results.items() if sp == DRIVE_MPS}
        if not base:
            log.info(status_line('Nothing measured.'))
            return 0
        forward = {c: arcs[0].curvature for c, arcs in base.items()}
        reverse = {c: arcs[1].curvature for c, arcs in base.items()}
        rows = table_lines([arcs[0] for arcs in base.values()])
        rev_lines, reverse_differs = compare_lines(
            'Command  Forward    Reverse', forward, reverse, REVERSE_MATCH
        )
        rows += rev_lines
        rows += self._speed_lines(results, forward, reverse)
        fit = fit_trim([arcs[0] for arcs in base.values()])
        if fit is None:
            log_block(log, result_lines(rows))
            log.error(
                f'The trim needs the pair at steering 0 and one at +/-{CENTER_COMMAND:g}. '
                'Nothing written.'
            )
            return 1
        correction = fit.trim_delta * self.deg_per_command
        rows += [
            f'Drift at steering 0: {fit.drift_deg_per_m:+.2f} deg/m. Gain near center: left '
            f'{fit.gain_left:.2f}/m, right {fit.gain_right:.2f}/m per unit command.',
            f'Correction: {fit.trim_delta:+.4f} on /drive, {correction:+.2f} deg on the board '
            f'({self.deg_per_command:g} deg per unit).',
        ]
        turn = self._turn_gain_line(
            [pair[0] for key, pair in self.measured if key[1] == DRIVE_MPS]
        )
        if turn:
            rows.append(turn)
        log_block(log, result_lines(rows))
        new = new_board_trim(board, driver_trim, correction)
        if not math.isfinite(new):
            log.error(f'The trim came out as {new}, not a number of degrees. Nothing written.')
            return 1
        unchanged = abs(new - board) < MIN_TRIM_STEP_DEG and abs(driver_trim) < 1e-9
        if unchanged:
            new = board
        elif abs(new) > TRIM_LIMIT_DEG:
            log.error(
                f'Trim {new:+.2f} deg is beyond +/-{TRIM_LIMIT_DEG:g} deg: check the servo horn '
                'and the steering linkage. Nothing written.'
            )
            return 1
        else:
            new = round(new, 2)
        table = self._table(forward, reverse if reverse_differs else None, new, board, driver_trim)
        if table is None:
            return 1
        if not unchanged:
            return self._write(board, driver_trim, new, table)
        log.info(
            status_line(
                f'The trim would change by {correction:+.2f} deg, below '
                f'{MIN_TRIM_STEP_DEG} deg. The board keeps {board:+.2f} deg.'
            )
        )
        written = self._keep_copy(board)
        written += write_local_yaml(STEERING_TABLE, '/**', steering.params_of(table), TOOL)
        log_block(log, result_lines([table_written_line(table), *(f'Wrote {p}' for p in written)]))
        return 0

    def _speed_lines(
        self,
        results: dict[tuple[float, float], tuple[Arc, Arc]],
        forward: dict[float, float],
        reverse: dict[float, float],
    ) -> list[str]:
        """Return the legs at FAST_MPS beside the table's speed; warn when a side differs."""
        fast = {
            (c, leg): arcs[leg].curvature
            for (c, sp), arcs in results.items()
            if sp == FAST_MPS
            for leg in (0, 1)
        }
        rows: list[str] = []
        for leg, name in ((0, 'forward'), (1, 'reverse')):
            at_speed = {c: k for (c, lg), k in fast.items() if lg == leg}
            slow = forward if leg == 0 else reverse
            lines, speed_differs = compare_lines(
                f'Command  {DRIVE_MPS:g} m/s   {FAST_MPS:g} m/s ({name})',
                slow,
                at_speed,
                SPEED_MATCH,
            )
            rows += lines
            if speed_differs:
                self.log.warning(
                    f'Steering {name} at {FAST_MPS:g} m/s differs from {DRIVE_MPS:g} m/s by '
                    f'more than {SPEED_MATCH:.0%}. The table is for {DRIVE_MPS:g} m/s.'
                )
        return rows

    def _table(
        self,
        forward: dict[float, float],
        reverse: dict[float, float] | None,
        trim_deg: float,
        board: float,
        driver_trim: float,
    ) -> steering.SteeringTable | None:
        """Pool and check the measured curvatures; return the table, or None after saying why."""
        log = self.log
        cmds = sorted(forward)
        problem = ''
        for series, name in ((forward, 'forward'), (reverse, 'reverse')):
            if series is None:
                continue
            pooled, notes, problem = pool_flat(cmds, [series[c] for c in cmds])
            for note in notes:
                log.info(status_line(f'{name.capitalize()}: {note}'))
            if problem:
                problem = f'{name}: {problem}'
                break
            series.update(zip(cmds, pooled, strict=True))
            problem = steering.table_problem(cmds, pooled)
            if problem:
                problem = f'{name}: {problem}'
                break
        if problem:
            log.error(f'Steering table: {problem}. Nothing written.')
            return None
        if not {-1.0, 1.0} <= set(cmds):
            log.error('Steering table: full lock on both sides is needed. Nothing written.')
            return None
        missing = sorted(set(COMMANDS) - set(cmds))
        if missing:
            log.warning('Steering table without ' + ', '.join(f'{c:+g}' for c in missing) + '.')
        # The runs measured with the board's and the driver's trims in use; the
        # table is written for the new board trim with the driver's at 0.
        shift = (trim_deg - board - driver_trim) / self.deg_per_command
        return build_table(
            forward,
            reverse,
            trim_deg,
            shift,
            speed_command(DRIVE_MPS, self.limits),
            datetime.now().strftime('%Y-%m-%d %H:%M'),
        )

    def _write(
        self,
        board: float,
        driver_trim: float,
        new: float,
        table: steering.SteeringTable | None = None,
    ) -> int:
        log = self.log
        # The runs measured with the trims read before them; a change since
        # then makes the correction wrong.
        now = self._board_now()
        if now is None:
            return 1
        if abs(now[0] - board) > TRIM_TOL_DEG or abs(now[1] - driver_trim) > 1e-9:
            log.error(
                f'The trims changed during the runs: board {board:+.2f} -> {now[0]:+.2f} deg, '
                f'driver {driver_trim:+.2f} -> {now[1]:+.2f} deg. Nothing written. Run the '
                'step again.'
            )
            return 1
        # The range check comes before the board write, as before a file write.
        try:
            expected.require({'trim_deg': new})
        except expected.NotSaved as exc:
            log.error(f'The board keeps {board:+.2f} deg: {exc}.')
            return 1
        written = self._keep_copy(board)
        accepted, reason = self.write_board(new)
        if not accepted:
            log.error(
                f'The board did not take the trim: {reason}. The board keeps {board:+.2f} deg.'
            )
            return 1
        # The controller accepts the write only after the board reads it back,
        # so a parameter read that does not answer still records the new trim.
        back = self.live_values()
        read = back.get(BOARD_PARAM) if back else None
        if read is not None and abs(read - new) > TRIM_TOL_DEG:
            log.error(
                f'The controller reads {read:+.2f} deg after writing {new:+.2f} deg. The '
                f'profile copy keeps {board:+.2f} deg. Check: racecar calibrate status'
            )
            return 1
        written += update_local_values(
            CAL_NAME, {'trim_deg': new, 'previous_trim_deg': round(board, 2)}, TOOL
        )
        lines = [
            f'{BOARD_PARAM}: {board:+.2f} -> {new:+.2f} deg, saved on the board. It also '
            'trims manual driving.'
        ]
        if abs(driver_trim) >= 1e-9:
            written += write_local_yaml('controller', NODE, {DRIVER_TRIM_PARAM: 0.0}, TOOL, True)
            lines.append(
                f'The driver trim {driver_trim:+.2f} deg is now on the board. Restart teleop so '
                f'{DRIVER_TRIM_PARAM} loads 0: racecar service restart teleop'
            )
        if table is not None:
            written += write_local_yaml(STEERING_TABLE, '/**', steering.params_of(table), TOOL)
            lines.append(table_written_line(table))
        # The copy kept before the write and the one after it are one file.
        lines += [f'Wrote {path}' for path in dict.fromkeys(written)]
        log_block(log, result_lines(lines))
        return 0

    def _turn_gain_line(self, arcs: list[Arc]) -> str:
        """Return the encoder over-read in turns as a gain for odometry.turn_gain; not written."""
        odom = node_params('odom', NODE)
        current = float(odom.get('odometry.turn_gain', 0.0))
        wheelbase = float(odom.get('odometry.wheelbase_m', WHEELBASE_M))
        fit = fit_turn_gain(arcs, current, wheelbase)
        if fit is None:
            return ''
        return (
            f'Encoder over-read in turns: gain {fit.gain:.3f} from {fit.runs} runs; '
            f'straight runs read {fit.straight_ratio - 1:+.2%}. '
            f'odometry.turn_gain stays at {current:.3f}.'
        )

    def _check(self) -> int:
        log = self.log
        criteria = []
        stored = steering.load()
        results = self.run_pairs(with_repeats(plan_order(TABLE_CHECK_COMMANDS, DRIVE_MPS)))
        straight = results.get((0.0, DRIVE_MPS))
        if straight is None:
            criteria.append(Criterion('straight drift', 'no result', '', 'FAIL', 'see above'))
        else:
            arc = straight[0]
            criteria.append(match_criterion('scan match', arc.match))
            gap = abs(arc.heading_deg - arc.odom_heading_deg)
            criteria.append(
                Criterion(
                    'lidar vs odometry',
                    f'heading {arc.heading_deg:+.1f} vs {arc.odom_heading_deg:+.1f} deg',
                    f'within {MAX_HEADING_DISAGREEMENT_DEG:.0f} deg',
                    'PASS' if gap <= MAX_HEADING_DISAGREEMENT_DEG else 'FAIL',
                    'the scan match is wrong: run the check again',
                )
            )
            criteria.append(drift_criterion(math.degrees(arc.curvature), self._straight_drifts()))
        live = self.live_values()
        board = live.get(BOARD_PARAM) if live else None
        known = board if board is not None and math.isfinite(board) else None
        criteria += table_criteria(stored, results, known, self.deg_per_command)
        criteria.append(trim_criterion(profile_copy(), board))
        driver = driver_trim_criterion((live or {}).get(DRIVER_TRIM_PARAM) or 0.0)
        if driver is not None:
            criteria.append(driver)
        return finish_check(log, criteria, self.report)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--check', action='store_true', help='check the trim in use')
    parser.add_argument('--report', help='with --check: write the result as JSON to this file')
    parser.add_argument(
        '--bags',
        nargs='+',
        type=Path,
        metavar='BAG',
        help='analyze these recorded runs (steer_* bag folders) instead of driving',
    )
    args = parser.parse_args(argv)
    if args.check and args.bags:
        print(
            '--check drives the car and --bags analyzes recorded runs: use one.', file=sys.stderr
        )
        return 2
    try:
        calibrator = SteeringCalibrator(args.check, args.report, args.bags)
    except ValueError as exc:
        print(f'The steering step cannot run: {exc}.', file=sys.stderr)
        return 1
    return calibrator.run()


if __name__ == '__main__':
    sys.exit(main())
