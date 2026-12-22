#!/usr/bin/env python3
"""
Guided whole-car calibration behind `racecar calibrate`.

Runs the calibrate_*.py tools in this folder in a fixed order, each with its
own prompts, then shows old and new values and offers to restart teleop so
the nodes load them. `racecar calibrate status` lists each calibration's state without ROS.
`racecar calibrate check` runs each tool's --check against the live sensors,
the last step of car prep: calibrate, restart teleop, check. `racecar
calibrate STEP --verify` does the three for one step and puts the previous
values back when the check fails.

The tools write the car profile (params/<name>.yaml under ~/.config/racecar,
neoracer_ros2_driver.car_profile), outside the driver folder; launch reads
it, so no rebuild is needed. The steering trim is set in the ESP32 firmware
(`trim set`), which also trims manual driving; the profile keeps a copy.

The NeoRacer runs four steps: lidar, odom, steering and dynamics. Upstream's
imu, mag and realsense steps calibrate the LSM9DS1 and the RealSense, which
the NeoRacer does not have. Its IMU is fused on the ESP32, which also tracks
the gyro bias at rest. A step whose tool is not installed reports so instead
of failing.

Where a step drives the car by itself, upstream holds RB on the gamepad. On
the NeoRacer that is the handset's mode switch: down (autonomy) lets the car
drive, up (manual) stops it. A switch stays where it is put, so the setup text
of every such step says to start with the switch up and how to stop. With the
switch down, the firmware keeps following the Jetson when the handset goes
off, so the text also says that turning the handset off does not stop the car.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from datetime import datetime
import json
import os
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile
import textwrap
import time
from typing import Any

from neoracer_ros2_driver import car_profile, steering, units
import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from calibrate_common import (  # noqa: E402, I100
    criteria_lines,
    Criterion,
    DEADMAN,
    MARK,
    paint,
    read_prompt,
    SESSION_ENV,
    source_config_dir,
    status_line,
    step_header,
    use_color,
)

TELEOP_UNIT = units.service(units.TELEOP)
RUN_PROMPT = 'Press Enter to run, s to skip, and q to stop: '
RUN_PROMPT_BACK = 'Press Enter to run, s to skip, b to go back a step, and q to stop: '
SUMMARY_MARK = {**MARK, 'skipped': '[SKIP]', 'not run': '[SKIP]'}
LIDAR_SETUP = (
    'Use a clear straight path of about 2 meters with walls or furniture nearby.\n' + DEADMAN
)
STEERING_SETUP = (
    'Use a clear area of about 5 by 5 meters surrounded by walls or furniture.\n' + DEADMAN
)
DYNAMICS_SETUP = (
    'Use a clear straight path of about 5 meters with walls or furniture nearby.\n'
    'Three runs drive the car backward along the path. Keep 5 meters clear behind the car.\n'
    'Use a clear area of about 3 by 3 meters for driving circles.\n' + DEADMAN
)
NOTHING_TO_SET_UP = 'Setup: none. This step is not installed.'
# calibrate_dynamics.py writes these; per straight run (suffixes 025, 05, 075, 10
# for 0.62, 0.75, 0.875 and 1.0 m/s forward and rev025, rev05, rev10 for 0.62,
# 0.75 and 1.0 m/s in reverse, upstream's names) and per side.
DYNAMICS_KEYS = tuple(
    [
        f'{name}_{tag}'
        for tag in ('025', '05', '075', '10', 'rev025', 'rev05', 'rev10')
        for name in ('steady_speed_mps', 'rise_90_s', 'stop_distance_mm', 'stop_time_s')
    ]
    + [
        f'{name}_{side}'
        for side in ('right', 'left')
        for name in (
            'turn_radius_mm',
            'steer_inner_deg',
            'steer_outer_deg',
            'outer_front_track_diameter_mm',
            'encoder_turn_overread',
            'servo_center_to_lock_s',
        )
    ]
    + ['servo_lock_to_lock_s']
)
ODOM_SETUP = (
    'Use a room with walls or furniture nearby.\n'
    'Clear about 2 meters around the car for driving circles.\n'
    'Clear a straight path of 3 to 5 meters that ends at a wall or furniture.\n'
    'You drive the car with the handset, mode switch UP (manual).'
)


@dataclass(frozen=True)
class Step:
    """One calibration in the sequence."""

    key: str
    label: str
    tool: str
    position: str
    local_name: str
    keys: tuple[str, ...]
    check: str = ''  # how to place the car for the tool's --check; empty: no check
    optional: bool = False  # runs only when named
    note: str = ''  # where the result is applied, when not only in the profile
    requires: tuple[str, ...] = ()  # other tools in this folder the tool imports

    @property
    def missing(self) -> list[str]:
        """Return the step's tool when absent, else the absent tools it imports."""
        if not (HERE / self.tool).is_file():
            return [self.tool]
        return [name for name in self.requires if not (HERE / name).is_file()]

    @property
    def installed(self) -> bool:
        """Whether the step's tool, and every tool it imports, is in this driver."""
        return not self.missing

    @property
    def missing_text(self) -> str:
        """Say which tools are not in this driver yet."""
        names = self.missing
        if len(names) == 1:
            return f'{names[0]} is not in this driver yet'
        return f'{", ".join(names[:-1])} and {names[-1]} are not in this driver yet'


# Order: the lidar yaw first, since the other steps measure against the lidar.
STEPS = (
    Step(
        'lidar',
        'Lidar yaw',
        'calibrate_lidar.py',
        LIDAR_SETUP,
        'frames',
        ('laser_yaw_deg',),
        check=LIDAR_SETUP,
        # The driving method reuses their bag reader, driver and scan match.
        requires=('calibrate_odom.py', 'calibrate_dynamics.py'),
    ),
    Step(
        'odom',
        'Odometry yaw and speed scale',
        'calibrate_odom.py',
        ODOM_SETUP,
        'odom',
        ('odometry.yaw_rate_scale', 'odometry.speed_scale', 'odometry.turn_gain'),
        check=ODOM_SETUP,
        note='the scales act on the integrated source only (odometry.source: integrated)',
    ),
    # The trim is set in the ESP32 firmware with `trim set`; params/steering.yaml
    # keeps a copy, so a new board or a full flash can be set back.
    Step(
        'steering',
        'Steering trim and command-to-curvature table',
        'calibrate_steering.py',
        STEERING_SETUP,
        'steering',
        ('trim_deg',),
        check=STEERING_SETUP,
        note='applied in the ESP32 firmware (trim set); the profile keeps a copy',
        # It drives with calibrate_dynamics.py's Driver and matches scans as
        # calibrate_odom.py does.
        requires=('calibrate_odom.py', 'calibrate_dynamics.py'),
    ),
    # Measured for the simulator; nothing reads it back, so there is no check.
    Step(
        'dynamics',
        'Vehicle dynamics for the simulator',
        'calibrate_dynamics.py',
        DYNAMICS_SETUP,
        'dynamics',
        DYNAMICS_KEYS,
        optional=True,
    ),
)
STEP_KEYS = [s.key for s in STEPS]
OPTIONAL_KEYS = [s.key for s in STEPS if s.optional]


def select_steps(names: list[str]) -> list[Step]:
    """Return the named steps in table order; with no names, every step but the optional ones."""
    if names:
        return [s for s in STEPS if s.key in names]
    return [s for s in STEPS if not s.optional]


def setup_text(text: str) -> str:
    """Return a step's setup lines under a `Setup:` label, one instruction per line."""
    return 'Setup: ' + text.replace('\n', '\n       ')


def read_values(path: Path) -> dict[str, Any]:
    """Return a local YAML's values: a ROS parameter file's parameters, or a plain mapping."""
    try:
        data = yaml.safe_load(path.read_text()) or {}
    except (OSError, yaml.YAMLError):
        return {}
    if not isinstance(data, dict):
        return {}
    if len(data) == 1:
        (inner,) = data.values()
        if isinstance(inner, dict) and 'ros__parameters' in inner:
            return dict(inner['ros__parameters'] or {})
    return data


def step_values(step: Step) -> dict[str, Any]:
    values = read_values(car_profile.param_path(step.local_name))
    return {k: values[k] for k in step.keys if k in values}


def status_verdict(step: Step, state: str) -> str:
    """Return the color class of a status row: PASS, WARN, or FAIL."""
    if state == 'calibrated':
        return 'PASS'
    if state == 'not installed':
        return 'WARN'
    # Uncalibrated sensors run on zero bias and unit scale; dynamics is optional.
    return 'FAIL' if step.check else 'WARN'


def status_lines(config_dir: Path, color: bool = False) -> list[str]:
    """Return `racecar calibrate status`: one block per step, blank lines between."""
    lines: list[str] = [f'Car profile: {car_profile.profile_dir()}']
    for step, (key, state, detail) in zip(STEPS, status_rows(config_dir), strict=True):
        if lines:
            lines.append('')
        header = f'{key}: {step.label}'
        lines.append(f'\033[1m{header}\033[0m' if color else header)
        verdict = status_verdict(step, state)
        lines.append(
            f'  {paint(state, verdict, color, bold=True)}  {paint(detail, verdict, color)}'
        )
        if step.note:
            lines.append(f'  {step.note}')
        values = step_values(step)
        width = max((len(k) for k in values), default=0)
        lines += [f'  {k:<{width}}  {fmt(values[k], 7)}' for k in step.keys if k in values]
        if step.key == 'steering' and step.installed:
            lines.append(board_trim_line(values.get('trim_deg'), board_trim_live(), color))
            lines.append(f'  {table_summary(steering.load())}')
    return lines


def table_summary(table: steering.SteeringTable | None) -> str:
    """Return the steering table's line in `racecar calibrate status`."""
    if table is None:
        return 'steering_table  not measured'
    right, left = table.max_curvature()
    return (
        f'steering_table  {len(table.command)} commands, full lock radius '
        f'{1 / left:.2f} m left, {-1 / right:.2f} m right'
        + (', own reverse table' if table.curvature_reverse else '')
        + (f', {table.measured}' if table.measured else '')
    )


# The board prints its trim with two decimals.
BOARD_TRIM_TOL_DEG = 0.01


def board_trim_live(timeout: float = 2.0) -> float | None:
    """
    Return controller_node's board.steering_trim_deg, NaN when unknown, None when unreachable.

    The controller reads the trim from the ESP32 at start.
    """
    try:
        import rclpy
        from rcl_interfaces.msg import ParameterType
        from rcl_interfaces.srv import GetParameters
    except ImportError:
        return None
    try:
        rclpy.init()
        node = rclpy.create_node('calibrate_status')
    except Exception:  # no ROS graph to join: status still prints the files
        return None
    try:
        client = node.create_client(GetParameters, '/controller_node/get_parameters')
        if not client.wait_for_service(timeout_sec=timeout):
            return None
        future = client.call_async(GetParameters.Request(names=['board.steering_trim_deg']))
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        result = future.result() if future.done() else None
        if result is None or not result.values:
            return None
        value = result.values[0]
        if value.type == ParameterType.PARAMETER_DOUBLE:
            return float(value.double_value)
        if value.type == ParameterType.PARAMETER_INTEGER:
            return float(value.integer_value)
        return None
    except Exception:  # a graph that fails mid-call reads as not reachable
        return None
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def board_trim_line(copy: Any, live: float | None, color: bool = False) -> str:
    """Return the status line for the board's own trim beside the profile copy."""
    if live is None:
        return '  board     not read: teleop is not running'
    if live != live:  # NaN
        text = "board     unknown: the controller did not read the board's trim"
        return '  ' + paint(text, 'WARN', color)
    shown = f'board     {live:+.2f} deg (live)'
    if not isinstance(copy, (int, float)):
        return f'  {shown}'
    if abs(live - float(copy)) > BOARD_TRIM_TOL_DEG:
        text = f'{shown}, not the profile copy: a new board or a full flash'
        return '  ' + paint(text, 'WARN', color)
    return f'  {shown}, as the profile copy'


def status_rows(config_dir: Path) -> list[tuple[str, str, str]]:
    """Return (step, state, detail) for each step."""
    rows = []
    for step in STEPS:
        local = car_profile.param_path(step.local_name)
        values = step_values(step)
        if values:
            stamp = datetime.fromtimestamp(local.stat().st_mtime).strftime('%Y-%m-%d %H:%M')
            rows.append((step.key, 'calibrated', stamp))
        elif not step.installed:
            rows.append((step.key, 'not installed', step.missing_text))
        elif (config_dir / f'{step.local_name}.yaml').exists():
            rows.append((step.key, 'default', 'not calibrated on this car'))
        else:
            rows.append((step.key, 'default', 'not measured on this car'))
    return rows


def fmt(value: Any, digits: int = 4) -> str:
    if isinstance(value, list):
        return '[' + ', '.join(fmt(v, digits) for v in value) + ']'
    return f'{value:.{digits}g}' if isinstance(value, float) else str(value)


def systemctl() -> list[str]:
    return units.systemctl_argv()


def teleop_active() -> bool:
    result = subprocess.run(
        [*systemctl(), 'is-active', TELEOP_UNIT], capture_output=True, text=True, check=False
    )
    return result.stdout.strip() == 'active'


def ask(prompt: str) -> str:
    """Prompt for one line (calibrate_common.read_prompt); end of input reads as q."""
    try:
        return read_prompt(prompt).strip().lower()
    except (EOFError, OSError):
        return 'q'


def walk_steps(steps: list[Step], header: Any, run: Any) -> list[Any]:
    """
    Prompt for each step in order: Enter runs it, s skips, b goes back a step, q stops.

    `header(i)` prints the step's banner and `run(i)` returns its result entry.
    A skipped step gives (step, 'skipped') and the steps left by q give
    (step, 'not run'). Returns one entry per step reached, in order.
    """
    entries: dict[int, Any] = {}
    i = 0
    while i < len(steps):
        header(i)
        answer = ask(RUN_PROMPT_BACK if i > 0 else RUN_PROMPT)
        if answer == 'b':
            i = max(i - 1, 0)
            continue
        if answer == 'q':
            for k in range(i, len(steps)):
                entries[k] = (steps[k], 'not run')
            break
        entries[i] = (steps[i], 'skipped') if answer == 's' else run(i)
        i += 1
    return [entries[k] for k in sorted(entries)]


def run_steps(steps: list[Step]) -> int:
    """Run the steps in order; return 0 when every attempted step succeeded."""
    # A step run again keeps its values from before its first run, for the summary.
    first_before: dict[int, dict[str, Any]] = {}

    def header(i: int) -> None:
        print()
        print(step_header(f'{i + 1}/{len(steps)} {steps[i].label}'))
        text = setup_text(steps[i].position) if steps[i].installed else NOTHING_TO_SET_UP
        print(textwrap.indent(text, '  '))

    def run(i: int) -> tuple[Step, str, dict[str, Any], dict[str, Any]]:
        step = steps[i]
        before = first_before.setdefault(i, step_values(step))
        if not step.installed:
            print(status_line(f'{step.missing_text}; nothing to run.'))
            return step, 'not installed', before, before
        rc = subprocess.run(
            [sys.executable, str(HERE / step.tool)],
            check=False,
            env={**os.environ, SESSION_ENV: '1'},
        ).returncode
        return step, 'done' if rc == 0 else 'failed', before, step_values(step)

    results = [e if len(e) == 4 else (*e, {}, {}) for e in walk_steps(steps, header, run)]

    print()
    print(step_header('Summary'))
    for step, outcome, before, after in results:
        print(f'  {step.key:10s} {outcome}')
        for key in step.keys if outcome == 'done' else ():
            if key not in before and key not in after:
                continue  # not written by this tool, such as odometry.turn_gain
            old = fmt(before[key]) if key in before else 'default'
            print(f'      {key}: {old} -> {fmt(after.get(key, "?"))}')

    if any(outcome == 'done' for _, outcome, *_ in results):
        # The sudoers drop-in (scripts/sudoers.d-neoracer) lets the racecar
        # user restart teleop with no password; -n fails instead of asking.
        restart = ['sudo', '-n', *systemctl(), 'restart', TELEOP_UNIT]
        print()
        if ask('Restart teleop now? [y/N] ') == 'y':
            subprocess.run(restart, check=False)
        else:
            print(status_line(f'Apply later: {shlex.join(restart)}'))
        print(status_line('Then verify: racecar calibrate check'))
    failed = [step.key for step, outcome, *_ in results if outcome == 'failed']
    return 1 if failed else 0


def read_report(path: Path) -> tuple[str, list[Criterion]] | None:
    """Return (overall, criteria) from a tool's --report file, or None if absent."""
    try:
        data = json.loads(path.read_text())
        return data['overall'], [Criterion(**c) for c in data['criteria']]
    except (OSError, ValueError, KeyError, TypeError):
        return None


def summary_lines(
    results: list[tuple[Step, str, list[Criterion]]], color: bool = False
) -> list[str]:
    """Render the end-of-run table: each step's verdict, then each criterion."""
    lines = ['', step_header('Check summary', color)]
    for step, verdict, criteria in results:
        mark = paint(SUMMARY_MARK.get(verdict, verdict), verdict, color, bold=True)
        lines.append(f'  {step.key:10s} {mark} {step.label}')
        lines += criteria_lines(criteria, indent='      ', color=color)
    counts = {
        v: sum(1 for _, verdict, _ in results if verdict == v) for v in ('PASS', 'WARN', 'FAIL')
    }
    skipped = sum(1 for _, verdict, _ in results if verdict == 'skipped')
    not_run = sum(1 for _, verdict, _ in results if verdict == 'not run')
    missing = sum(1 for _, verdict, _ in results if verdict == 'not installed')
    tallies = '  '.join(
        paint(f'{counts[v]} {v.lower()}', v, color and counts[v] > 0)
        for v in ('PASS', 'WARN', 'FAIL')
    )
    # A step with no tool installed checked nothing, so it cannot count as a pass.
    worst = 'FAIL' if counts['FAIL'] else 'WARN' if counts['WARN'] or missing else 'PASS'
    lines.append(
        f'  RESULT {paint(worst, worst, color, bold=True)}  {tallies}  {skipped} skipped'
        + (f'  {not_run} not run' if not_run else '')
        + (f'  {missing} not installed' if missing else '')
    )
    return lines


def run_checks(steps: list[Step]) -> int:
    """Run each step's --check; print a per-criterion summary; return 1 when any failed."""
    with tempfile.TemporaryDirectory() as tmp:

        def header(i: int) -> None:
            print()
            print(step_header(f'Check {i + 1}/{len(steps)}: {steps[i].label}'))
            text = setup_text(steps[i].check) if steps[i].installed else NOTHING_TO_SET_UP
            print(textwrap.indent(text, '  '))

        def run(i: int) -> tuple[Step, str, list[Criterion]]:
            step = steps[i]
            if not step.installed:
                print(status_line(f'{step.missing_text}; nothing to check.'))
                return step, 'not installed', []
            report = Path(tmp) / f'{step.key}.json'
            report.unlink(missing_ok=True)
            cmd = [sys.executable, str(HERE / step.tool), '--check', '--report', str(report)]
            rc = subprocess.run(cmd, check=False).returncode
            parsed = read_report(report)
            if parsed is None:
                criteria = [
                    Criterion('check', f'exit {rc}', 'a result', 'FAIL', 'see output above')
                ]
                return step, 'FAIL', criteria
            verdict, criteria = parsed
            record_result(step.key, verdict, 'checked')
            return step, verdict, criteria

        results = [e if len(e) == 3 else (*e, []) for e in walk_steps(steps, header, run)]
    print('\n'.join(summary_lines(results, use_color())))
    return 1 if any(verdict == 'FAIL' for _, verdict, _ in results) else 0


# Teleop is up again when active and its nodes have started.
RESTART_TIMEOUT_SEC = 60.0
RESTART_SETTLE_SEC = 10.0
CAL_STATE_KEY = 'calibration'
# Profile files a step writes besides its own: calibrate_steering.py writes the
# table, and params/controller.yaml when it folds a driver trim into the board.
EXTRA_FILES = {'steering': ('steering_table', 'controller')}


def restart_teleop() -> bool:
    """Restart teleop so the nodes load the new values; wait until it runs again."""
    print(status_line('Restarting teleop.'))
    # The sudoers drop-in (scripts/sudoers.d-neoracer) lets the racecar user
    # restart teleop with no password; -n fails instead of asking.
    restart = ['sudo', '-n', *systemctl(), 'restart', TELEOP_UNIT]
    if subprocess.run(restart, check=False).returncode != 0:
        # The nodes still hold the old values, so a check now would not test the new ones.
        advice = 'Restart it: racecar service restart teleop'
        print(status_line(f'{TELEOP_UNIT} did not restart. {advice}'))
        return False
    deadline = time.monotonic() + RESTART_TIMEOUT_SEC
    while time.monotonic() < deadline:
        if teleop_active():
            time.sleep(RESTART_SETTLE_SEC)
            return True
        time.sleep(1.0)
    print(status_line(f'{TELEOP_UNIT} did not start again.'))
    return False


def record_result(key: str, result: str, detail: str) -> None:
    """Keep the step's last verified result in car.yaml under `calibration:`."""
    path = car_profile.profile_dir() / 'car.yaml'
    data = car_profile.read_yaml(path)
    state = dict(data.get(CAL_STATE_KEY) or {})
    state[key] = {
        'result': result,
        'time': datetime.now().strftime('%Y-%m-%d %H:%M'),
        'detail': detail,
    }
    data[CAL_STATE_KEY] = state
    car_profile.write_text(path, yaml.safe_dump(data, sort_keys=False))


def yaml_number(text: bytes | None, key: str) -> float | None:
    """Return the number under `key` in a YAML file's bytes, or None."""
    data = yaml.safe_load(text.decode()) if text else None
    value = data.get(key) if isinstance(data, dict) else None
    return float(value) if isinstance(value, (int, float)) else None


def board_trim_note(step: Step, old: bytes | None, new: bytes | None) -> str:
    """
    Return how to set the board's trim back after a failed steering check; '' otherwise.

    The steering step writes its trim to the drive board, not to a file, so
    putting the profile copy back leaves the board on the new trim. The step
    writes the copy each time it writes the board, so an unchanged copy means
    the board kept its trim.
    """
    if step.key != 'steering' or old == new:
        return ''
    copy = yaml_number(old, 'trim_deg')
    if copy is None:
        # No copy before the step: the copy it wrote holds the board's earlier trim.
        copy = yaml_number(new, 'previous_trim_deg')
    if copy is None:
        return 'The board keeps the trim the step wrote; the profile had no copy to set back.'
    return (
        'The board keeps the trim the step wrote. Set it back: '
        f'ros2 param set /controller_node board.steering_trim_deg {copy:.2f}'
    )


def verify_step(step: Step) -> int:
    """
    Calibrate one step, restart teleop, then run its check.

    A check that fails puts the previous file back and restarts teleop again,
    so a failed calibration is never kept. A step without a check passes once
    it is written.
    """
    import progress

    if not step.installed:
        print(status_line(f'{step.missing_text}; nothing to run.'))
        return 1
    targets = [
        car_profile.param_path(n) for n in (step.local_name, *EXTRA_FILES.get(step.key, ()))
    ]
    before = {t: t.read_bytes() if t.exists() else None for t in targets}
    print()
    print(step_header(step.label))
    print(textwrap.indent(setup_text(step.position), '  '))
    rc = subprocess.run(
        [sys.executable, str(HERE / step.tool)], check=False, env={**os.environ, SESSION_ENV: '1'}
    ).returncode
    after = {t: t.read_bytes() if t.exists() else None for t in targets}
    if rc != 0 or after == before:
        reason = 'the calibration did not finish' if rc != 0 else 'nothing was written'
        print(status_line(f'Calibration failed: {reason}.'))
        progress.emit('outcome', result='FAIL', reason=reason)
        record_result(step.key, 'FAIL', reason)
        return 1
    if not restart_teleop():
        progress.emit('outcome', result='FAIL', reason='teleop did not start again')
        return 1
    if not step.check:
        progress.emit('outcome', result='PASS', reason='written')
        record_result(step.key, 'PASS', 'written')
        return 0
    with tempfile.TemporaryDirectory() as tmp:
        report = Path(tmp) / 'check.json'
        print()
        print(step_header(f'Check: {step.label}'))
        print(textwrap.indent(setup_text(step.check), '  '))
        cmd = [sys.executable, str(HERE / step.tool), '--check', '--report', str(report)]
        subprocess.run(cmd, check=False)
        parsed = read_report(report)
    verdict, criteria = parsed if parsed is not None else ('FAIL', [])
    rows = [c.__dict__ for c in criteria]
    if verdict == 'FAIL':
        for target, old in before.items():
            if old is None:
                target.unlink(missing_ok=True)
            elif after[target] != old:
                car_profile.write_text(target, old.decode())
        print(status_line('The check failed. The previous values are back.'))
        note = board_trim_note(step, before[targets[0]], after[targets[0]])
        if note:
            print(status_line(note))
        restart_teleop()
        progress.emit('outcome', result='FAIL', reason='the check failed', criteria=rows)
        record_result(step.key, 'FAIL', 'the check failed')
        return 1
    print(status_line(f'Check {verdict}.'))
    progress.emit('outcome', result=verdict, reason='checked', criteria=rows)
    record_result(step.key, verdict, 'checked')
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog='racecar calibrate',
        description='Calibrate the car: lidar yaw, odometry, steering trim, dynamics. '
        '`status` lists what is calibrated.',
    )
    parser.add_argument(
        'steps',
        nargs='*',
        metavar='step',
        help=f'status; check [steps]; or steps to run in order ({", ".join(STEP_KEYS)}); '
        f'default: all but {", ".join(OPTIONAL_KEYS)}',
    )
    parser.add_argument(
        '--verify',
        action='store_true',
        help='one step: calibrate, restart teleop, check; a failed check restores the old values',
    )
    args = parser.parse_args(argv)

    config_dir = source_config_dir(Path(__file__))
    if config_dir is None:
        print('No package config directory found.', file=sys.stderr)
        return 1

    if args.steps == ['status']:
        print('\n'.join(status_lines(config_dir, color=use_color())))
        return 0

    checking = bool(args.steps) and args.steps[0] == 'check'
    if checking:
        args.steps = args.steps[1:]
    unknown = [s for s in args.steps if s not in STEP_KEYS]
    if unknown:
        parser.print_usage(sys.stderr)
        print(f'unknown step: {", ".join(unknown)}', file=sys.stderr)
        return 2
    chosen = select_steps(args.steps)
    if checking:
        chosen = [s for s in chosen if s.check]
        if not chosen:
            return 2
    if not teleop_active():
        print(
            f'{TELEOP_UNIT} is not running. Start it: racecar service start teleop. '
            'Then run racecar calibrate again.'
        )
        return 1
    if args.verify:
        if checking or len(chosen) != 1:
            print('--verify takes exactly one step.', file=sys.stderr)
            return 2
        return verify_step(chosen[0])
    return run_checks(chosen) if checking else run_steps(chosen)


if __name__ == '__main__':
    sys.exit(main())
