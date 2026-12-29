#!/usr/bin/env python3
"""
Shared plumbing for the calibrate_*.py tools.

Results go to the car profile (params/<name>.yaml under ~/.config/racecar,
neoracer_ros2_driver.car_profile), outside the driver folder. Launch loads
them after the tracked zero-default YAMLs, so the car's values win, and reads
them at launch, so a teleop restart applies them. The steering trim is the
exception: it lives in the ESP32 firmware (`trim set`), and the profile keeps
a copy.

The NeoRacer has no IMU, magnetometer or RealSense calibration step.
Upstream's steps calibrate the LSM9DS1 and the RealSense, which the NeoRacer
does not have, so their shared IMU code is not here.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from datetime import datetime
import os
from pathlib import Path
import shutil
import sys
import termios
import threading
import time
from typing import Any

import expected
import numpy as np
from neoracer_ros2_driver import car_profile, term
from neoracer_ros2_driver.term import paint
import progress
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

PACKAGE = 'neoracer_ros2_driver'
# Operator-facing output: the message only, without the ROS severity, time and node.
# rcutils reads this at rclpy.init(), which every tool calls after importing this.
os.environ.setdefault('RCUTILS_CONSOLE_OUTPUT_FORMAT', '{message}')
# Set by calibrate.py for the tools it runs; it backs up and restarts teleop itself.
SESSION_ENV = 'RACECAR_CALIBRATE_SESSION'
# The handset's mode switch is the deadman of every step that drives the car.
# It stays where it is put, and with it DOWN the firmware keeps following the
# Jetson when the handset goes off.
DEADMAN = (
    'Turn the handset on and keep it in your hand.\n'
    'Start with the mode switch UP (manual).\n'
    'The car drives itself only while the mode switch is DOWN (autonomy).\n'
    'Flip it DOWN only when the step asks.\n'
    'Flip the mode switch UP to stop. Turning the handset off does not stop the car.'
)
FIRST_MESSAGE_TIMEOUT = 15.0
PROGRESS_INTERVAL = 5.0
# Collection progress for the Calibration page: how often, and the window of
# the stillness reading.
LIVE_INTERVAL = 0.25
STILL_WINDOW = 0.5


def install_config_dir() -> Path | None:
    """Return the installed share config dir, or None when not installed."""
    try:
        from ament_index_python.packages import get_package_share_directory

        share = Path(get_package_share_directory(PACKAGE)) / 'config'
    except (ImportError, KeyError):
        return None
    return share if share.is_dir() else None


def stack_config_dir() -> Path:
    """Return the config dir the running stack loaded: installed share, else source."""
    d = install_config_dir() or source_config_dir()
    if d is None:
        raise FileNotFoundError('no config directory found')
    return d


def source_config_dir(script: Path | None = None) -> Path | None:
    """
    Return the package's source config dir, or None.

    Checks the package root above the resolved script first (source checkout
    or symlink install), then <ws>/src/<package>/config derived from the
    install prefix.
    """
    for here in (script or Path(__file__)).resolve().parents:
        if (here / 'setup.py').is_file() and (here / 'config').is_dir():
            return here / 'config'
    share = install_config_dir()
    if share is not None and '/install/' in str(share):
        ws = Path(str(share).split('/install/')[0])
        candidate = ws / 'src' / PACKAGE / 'config'
        if candidate.is_dir():
            return candidate
    return None


def write_local_yaml(
    name: str,
    node: str,
    params: dict[str, Any],
    tool: str,
    merge: bool = False,
) -> list[Path]:
    """
    Write `params` for `node` to the profile's params/<name>.yaml.

    With `merge`, parameters already in the file for `node` are kept unless
    `params` sets them, so a tool that calibrates in steps can write each step.
    The file it replaces is kept under the profile's history/.
    """
    progress.emit('result', values=expected.require(params))
    stamp = datetime.now().strftime('%Y-%m-%d %H:%M:%S')
    header = f'# Per-car calibration from {tool}, {stamp}.\n'
    return [car_profile.write_params(name, node, params, header, merge)]


def update_local_values(name: str, values: dict[str, float], tool: str) -> list[Path]:
    """
    Set `values` in the profile's params/<name>.yaml, keeping its other keys.

    For plain key: value files such as frames.yaml, which several tools write
    into (not ROS parameter files).
    """
    progress.emit('result', values=expected.require(values))
    stamp = datetime.now().strftime('%Y-%m-%d %H:%M:%S')
    header = f'# Per-car values; last written by {tool}, {stamp}.\n'
    return [car_profile.write_values(name, values, header)]


def backup_reminder(paths: list[Path]) -> str:
    """
    Return the post-write message: where the file went and how to apply it.

    Under `racecar calibrate` (SESSION_ENV set) only the paths: the session
    offers the teleop restart itself.
    """
    lines = [f'Wrote {p}' for p in paths]
    if paths and not os.environ.get(SESSION_ENV):
        lines.append('Apply it: racecar service restart teleop')
    return '\n'.join(lines)


def node_params(cal_name: str, node: str, config_dir: Path | None = None) -> dict[str, Any]:
    """
    Return `node`'s parameters from `<cal_name>.yaml` with the profile override on top.

    The defaults come from the config the running stack loaded: the installed
    share directory, else the source tree.
    """
    config_dir = config_dir or install_config_dir() or source_config_dir()
    return car_profile.node_params(cal_name, node, config_dir)


# ---------------------------------------------------------------------------
# Check results (--check), shared by every tool and read by calibrate.py
# ---------------------------------------------------------------------------

STATUS_ORDER = ('INFO', 'PASS', 'WARN', 'FAIL')
# Printed marks, as in racecar status (scripts/diagnose.py MARK).
MARK = {'PASS': '[ OK ]', 'WARN': '[WARN]', 'FAIL': '[FAIL]', 'INFO': '[INFO]'}


@dataclass(frozen=True)
class Criterion:
    """One line of a --check result. status: PASS, WARN, FAIL, or INFO (no verdict)."""

    name: str
    measured: str
    limit: str
    status: str
    advice: str = ''


def overall(criteria: list[Criterion]) -> str:
    """Return the worst status among the criteria (INFO lines do not count)."""
    judged = [c.status for c in criteria if c.status != 'INFO']
    return max(judged, key=STATUS_ORDER.index) if judged else 'PASS'


def use_color() -> bool:
    """
    Color only an interactive terminal; NO_COLOR (no-color.org) opts out.

    The prompts go to stdout and the ROS log lines, which carry the headers,
    blocks and verdicts, to stderr, so both must be the terminal. term.use_color
    reads stdout, as `racecar status` does, with the same opt-outs.
    """
    return term.use_color() and sys.stderr.isatty()


# The guided output: a header per step, numbered action blocks, `>>` prompts,
# status lines and a result block. Colour shows only on a terminal
# (use_color), so piped output keeps the same layout as plain text.
# Banners are centred like pytest's (racecar test): the terminal's width up
# to HEADER_WIDTH, and HEADER_WIDTH when the output is not a terminal.
HEADER_WIDTH = 80
HEADER_COLOR = '36'
PROMPT_COLOR = '33'
STATUS_INDENT = ' ' * 5
RESULT_LABEL = '  Result   '


def styled(text: str, code: str, color: bool, bold: bool = False) -> str:
    """Wrap text in one ANSI style when `color` is set; return it unchanged otherwise."""
    if not color:
        return text
    return f'\033[{"1;" if bold else ""}{code}m{text}\033[0m'


def _color(color: bool | None) -> bool:
    return use_color() if color is None else color


def step_header(title: str, color: bool | None = None) -> str:
    """Return a step's banner: the title centred in `=`, as pytest prints its sections."""
    width = min(shutil.get_terminal_size((HEADER_WIDTH, 24)).columns, HEADER_WIDTH)
    text = f' {title} '
    fill = max(width - len(text), 6)
    left = fill // 2
    return styled('=' * left + text + '=' * (fill - left), HEADER_COLOR, _color(color), bold=True)


def action_lines(number: int, lines: list[str], color: bool | None = None) -> list[str]:
    """Return a numbered action block: `  [n] first line`, the rest aligned below it."""
    label = f'[{number}] '
    first = styled(lines[0], '1', _color(color)) if lines else ''
    pad = ' ' * len(label)
    return [f'  {label}{first}', *(f'  {pad}{line}' for line in lines[1:])]


def prompt_text(text: str, color: bool | None = None) -> str:
    """Return a prompt as a `>>` line, bold yellow on a terminal."""
    return '  ' + styled(f'>> {text}', PROMPT_COLOR, _color(color), bold=True)


def status_line(text: str) -> str:
    """Return a progress or status text with every line indented under the action it follows."""
    return '\n'.join(f'{STATUS_INDENT}{line}' for line in text.split('\n'))


def result_lines(rows: list[str]) -> list[str]:
    """Return a run's result block: `Result` beside the first row, the rest aligned below."""
    pad = ' ' * len(RESULT_LABEL)
    return [f'{RESULT_LABEL if i == 0 else pad}{row}' for i, row in enumerate(rows)]


def log_block(log: Any, lines: list[str]) -> None:
    """Log a blank line, then each line: one block of the guided output."""
    log.info('')
    for line in lines:
        log.info(line)


def criteria_lines(
    criteria: list[Criterion], indent: str = '  ', color: bool = False
) -> list[str]:
    """Render criteria as aligned table lines, advice on its own line below a WARN or FAIL."""
    lines = []
    for c in criteria:
        mark = paint(MARK.get(c.status, c.status), c.status, color)
        lines.append(f'{indent}{mark} {c.name:18s} {c.measured:28s} {c.limit}'.rstrip())
        if c.advice and c.status in ('WARN', 'FAIL'):
            lines.append(f'{indent}       {c.advice}')
    return lines


def finish_check(log: Any, criteria: list[Criterion], report: str | None) -> int:
    """Log the criteria table, write the JSON report, and return the exit code (1 on FAIL)."""
    import json

    log_block(log, [step_header('Check result'), *criteria_lines(criteria, color=use_color())])
    verdict = overall(criteria)
    log.info(f'Check: {paint(verdict, verdict, use_color(), bold=True)}')
    if report:
        Path(report).write_text(
            json.dumps({'overall': verdict, 'criteria': [c.__dict__ for c in criteria]})
        )
    return 1 if verdict == 'FAIL' else 0


def read_line(prompt: str = '') -> str:
    """
    input() for these tools: print the prompt, read one line a byte at a time.

    input() reads a piped stdin in blocks and would swallow the lines meant for
    the next prompt or the next tool, so a scripted run (one line per prompt)
    stops early. Raises EOFError at end of input, as input() does.

    On a terminal, keys pressed before the prompt appears are discarded, so an
    extra Enter during a recording cannot answer the next prompt.
    """
    if os.isatty(0):
        termios.tcflush(0, termios.TCIFLUSH)
    print(prompt, end='', flush=True)
    line = bytearray()
    while True:
        ch = os.read(0, 1)
        if not ch:
            if line:
                return line.decode(errors='replace')
            raise EOFError
        if ch == b'\n':
            return line.decode(errors='replace')
        line += ch


def read_prompt(text: str) -> str:
    """read_line with the prompt laid out as a `>>` line (prompt_text)."""
    return read_line(prompt_text(text))


STEP_PROMPT = 'Press Enter to run, s to skip, and q to stop: '
STEP_PROMPT_BACK = 'Press Enter to run, s to skip, b to go back a step, and q to stop: '


def step_prompt(index: int) -> str:
    """Return the run prompt for step `index`; b is offered from the second step on."""
    return STEP_PROMPT_BACK if index > 0 else STEP_PROMPT


def run_sequence(
    count: int,
    show: Callable[[int], None],
    run: Callable[[int], Any],
    prompt: Callable[[int], str] = step_prompt,
    allow_skip: bool = True,
) -> dict[int, Any]:
    """
    Run steps 0..count-1 in order; return {index: result} for the steps that ran.

    At each step's prompt Enter runs it, s skips it (when allowed), b goes
    back to the previous step and discards its result, and q ends the
    sequence, returning the results so far. A step whose run returns None
    (stopped, or a failed measurement) is offered again.
    """
    results: dict[int, Any] = {}
    i = 0
    while i < count:
        show(i)
        progress.emit('stage', index=i, total=count)
        answer = read_prompt(prompt(i)).strip().lower()
        if answer == 'q':
            break
        if answer == 'b':
            if i > 0:
                i -= 1
                results.pop(i, None)
            continue
        if answer == 's' and allow_skip:
            results.pop(i, None)
            i += 1
            continue
        result = run(i)
        if result is None:
            continue
        results[i] = result
        i += 1
    return results


def mean_vector(samples: list[list[float]]) -> list[float]:
    """Return the per-axis mean of a list of 3-vectors."""
    return [float(v) for v in np.asarray(samples, dtype=float).mean(axis=0)]


def still_reading(recent: list[Any]) -> list[float]:
    """Return the spread of recent samples when they are short vectors (odometry), else []."""
    if not recent or not isinstance(recent[0], list | tuple) or len(recent[0]) > 9:
        return []
    return progress.spread([list(map(float, s)) for s in recent])


class CalibratorNode(Node):
    """
    Base node: one sensor subscription, a first-message gate, timed collection.

    Subclasses implement `extract(msg)` (one sample per message) and `run()`,
    which returns the process exit code. `run()` executes on a worker thread
    while `spin_until_done` spins the node on the main thread.
    """

    def __init__(self, node_name: str, msg_type: Any, topic: str) -> None:
        super().__init__(node_name)
        self.topic = topic
        self._first = threading.Event()
        self._lock = threading.Lock()
        self._collecting = False
        self._samples: list[list[float]] = []
        self.create_subscription(msg_type, topic, self._callback, qos_profile_sensor_data)

    def extract(self, msg: Any) -> list[float]:
        raise NotImplementedError

    def run(self) -> int:
        raise NotImplementedError

    def _callback(self, msg: Any) -> None:
        self._first.set()
        if self._collecting:
            sample = self.extract(msg)
            with self._lock:
                self._samples.append(sample)

    def wait_for_first_message(self, timeout: float = FIRST_MESSAGE_TIMEOUT) -> bool:
        self.get_logger().info(status_line(f'Waiting for {self.topic}...'))
        if self._first.wait(timeout):
            return True
        self.get_logger().error(f'No messages on {self.topic} after {timeout:.0f} seconds.')
        self.get_logger().error(f'Check: ros2 topic hz {self.topic}')
        return False

    def collect(self, duration: float, description: str) -> list[list[float]]:
        """Record samples for `duration` seconds and return them."""
        with self._lock:
            self._samples = []
        log = self.get_logger()
        log.info(status_line(f'{description}: collecting for {duration:.0f} seconds'))
        self._collecting = True
        start = time.monotonic()
        next_report = start + PROGRESS_INTERVAL
        next_live = start
        while (now := time.monotonic()) - start < duration:
            if now >= next_report:
                with self._lock:
                    n = len(self._samples)
                remaining = duration - (now - start)
                self.get_logger().info(
                    status_line(f'{description}: {remaining:.0f} seconds left, {n} samples')
                )
                next_report += PROGRESS_INTERVAL
            if progress.enabled() and now >= next_live:
                with self._lock:
                    n = len(self._samples)
                    window = max(1, int(n / max(now - start, 1e-3) * STILL_WINDOW))
                    recent = self._samples[-window:]
                progress.emit(
                    'collect', label=description, elapsed=round(now - start, 2),
                    duration=duration, samples=n, still=still_reading(recent),
                )  # fmt: skip
                next_live += LIVE_INTERVAL
            time.sleep(0.05)
        self._collecting = False
        with self._lock:
            samples = list(self._samples)
        self.get_logger().info(status_line(f'{description}: {len(samples)} samples'))
        return samples


def spin_until_done(node: CalibratorNode) -> int:
    """Run `node.run()` on a worker thread, spin on this one, return its exit code."""
    result = [1]

    def work() -> None:
        try:
            result[0] = node.run()
        except EOFError:
            node.get_logger().error('Input closed; calibration aborted.')
        except Exception as exc:  # noqa: BLE001
            node.get_logger().error(f'Calibration failed: {exc}')

    executor = SingleThreadedExecutor()
    executor.add_node(node)
    worker = threading.Thread(target=work, daemon=True)
    worker.start()
    try:
        while worker.is_alive() and rclpy.ok():
            executor.spin_once(timeout_sec=0.1)
    except KeyboardInterrupt:
        node.get_logger().info('Calibration interrupted.')
        result[0] = 1
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
    return result[0]


def run_calibrator(factory: Callable[[], CalibratorNode]) -> int:
    """Start rclpy, build the tool's node, and run it to the end (spin_until_done)."""
    rclpy.init()
    return spin_until_done(factory())
