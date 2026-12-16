#!/usr/bin/env python3
"""
Neoracer battery guard: the low-battery warning.

Reads /battery/state, estimates the battery (neoracer_ros2_driver battery),
and publishes /battery/estimate (DiagnosticStatus, latched) once a second.
The 30 s median voltage, read against the two per-cell levels of
config/battery.yaml, sets the level:

- ok: nothing to do.
- warn: the median is at or under warn_cell_volts times the cell count
  (the first level, Low battery).
- floor: the median is at or under floor_cell_volts times the cell count
  (the stronger level).

The guard only warns: a level is a name on /battery/estimate, a yellow or red line on
the terminals and in the tmux status bar, a word on the dot matrix
(battery_display.py, over /dotmatrix/alert) and an event in the log.
Nothing counts down, nothing stops and nothing powers off; the board itself
stops the motor below 10.8 V. A level rises as soon as the median reaches it
and falls back once the median has stayed above the level's threshold plus
CLEAR_BAND_CELL_VOLTS per cell for HOLD_SEC, so a pack that reads near a
level, lower under load and higher at rest, does not cycle in and out of
it. Stale or implausible readings never warn, and an implausible reading
never counts in the median, so the board's reading on USB power alone,
about 1 V, never pulls the median down once a pack is connected. Every
reading is appended to a CSV under <data root>/health/battery/, flushed per
line so a power cut loses at most one. Runs as neoracer-battery-guard.service,
independent of teleop.

Bench check from the driver folder, with the service stopped:
--warn-cell-volts 4.3 raises the first level above the pack voltage for the
run, --floor-cell-volts 4.3 the stronger one, so each level can be seen
without draining the battery.
"""

from __future__ import annotations

import argparse
from collections import deque
from collections.abc import Sequence
import csv
from dataclasses import dataclass, field
import logging
from math import isfinite
import os
from pathlib import Path
import queue
import signal
import sys
import threading
import time
from types import FrameType
from typing import Any, IO

sys.path.insert(0, str(Path(__file__).resolve().parent))

from battery_alert import Announcer  # noqa: E402
import battery_display  # noqa: E402
from neoracer_ros2_driver import car_profile, data_root  # noqa: E402
from neoracer_ros2_driver.battery import (  # noqa: E402
    BatteryConfig,
    CapacityLearner,
    detect_cells,
    Estimate,
    estimate,
    Sample,
)

TICK_SEC = 1.0
# The dot matrix word goes out this often while a level holds. led_matrix_node
# writes it only when it changes and drops it 2 s after the last send, so one
# lost message costs one word.
DISPLAY_SEC = 0.5
# The word is checked this often, so a change reaches the panel inside the gap
# after the word, not up to half a second into the next pass.
DISPLAY_CHECK_SEC = 0.1
# A level falls back once the median has stayed above it, and its band, this long.
HOLD_SEC = 60.0
# The median must stay this far above the level's threshold, per cell, for
# the hold to count: 0.15 V on the 3S pack. A pack that reads near a level,
# lower under load and higher at rest, would otherwise cycle in and out of
# it, with a line and a bell at each re-entry.
CLEAR_BAND_CELL_VOLTS = 0.05
# The median voltage over this window sets the level (upstream's
# FLOOR_MEDIAN_SEC; here it serves both levels).
MEDIAN_SEC = 30.0
# The board reports the pack voltage about every 2 s. The median needs 80
# percent of the readings expected in its window: 12 of 15.
STATE_HZ = 0.5
MIN_MEDIAN_SAMPLES = int(MEDIAN_SEC * STATE_HZ * 0.8)
# Kept for the estimate window; also bounds memory.
HISTORY_SEC = 600.0
# The levels in rising order.
LEVELS = ('ok', 'warn', 'floor')
RANK = {name: rank for rank, name in enumerate(LEVELS)}
CSV_FIELDS = (
    'time',
    'volts',
    'amps',
    'soc',
    'minutes_left',
    'power_w',
    'capacity_mah',
    'cells',
    'level',
    'event',
)


log = logging.getLogger('battery_guard')


def num(value: float | None, digits: int) -> str:
    """Format a value for the status topic and the CSV; '' for None, NaN or infinity."""
    return '' if value is None or not isfinite(value) else f'{value:.{digits}f}'


@dataclass
class Guard:
    """
    Level state machine over battery samples; no ROS, time passed in.

    A level rises as soon as the median reaches it. It falls back once the
    median has stayed above the level's own threshold plus the clear band for
    HOLD_SEC; inside the band the hold starts over.
    """

    cfg: BatteryConfig
    samples: deque[Sample] = field(default_factory=deque)
    level: str = 'ok'
    cells: int | None = None
    cells_known: bool = True
    last: Estimate = field(default_factory=lambda: Estimate(valid=False))
    _clear_since: float | None = None
    _learned_t: float | None = None

    def __post_init__(self) -> None:
        self.learner = CapacityLearner(self.cfg)
        if self.cfg.cells:
            self.cells = self.cfg.cells

    def add(self, sample: Sample) -> bool:
        """Add a sample; return True when it set the cell count."""
        detected = False
        if self.cells is None:
            found = detect_cells(sample[1])
            self.cells_known = found is not None
            # An unknown battery still gets its levels: the nearest count at 3.8 V per cell.
            self.cells = found or max(1, round(sample[1] / 3.8))
            detected = True
        self.samples.append(sample)
        while self.samples and self.samples[0][0] < sample[0] - HISTORY_SEC:
            self.samples.popleft()
        return detected

    def tick(self, now: float) -> list[str]:
        """
        Advance to `now`; return the events that happened (for the log).

        An event is the name of the level entered, or 'clear' when the level
        returns to ok.
        """
        if self.cells is None:
            return []
        est = estimate(self.samples, now, self.cfg, self.cells, self.learner.capacity_mah)
        newest = self.samples[-1] if self.samples else None
        if newest is not None and newest[0] != self._learned_t:
            self._learned_t = newest[0]
            self.learner.update(newest[0], newest[2], est.soc if est.valid else None)
        self.last = est
        if not est.valid:
            self._clear_since = None
            return []

        median = self.median_volts(now)
        if median is None:
            self._clear_since = None
            return []
        wanted = self.level_for(median)
        if RANK[wanted] > RANK[self.level]:
            self.level = wanted
            self._clear_since = None
            return [wanted]
        # The fall-back target is the level the median sets with the band
        # taken off, so a median inside a level's band leaves that level as
        # it is and the hold starts over.
        clear_to = self.level_for(median - CLEAR_BAND_CELL_VOLTS * self.cells)
        if RANK[clear_to] < RANK[self.level]:
            self._clear_since = self._clear_since if self._clear_since is not None else now
            if now - self._clear_since >= HOLD_SEC:
                self.level = clear_to
                self._clear_since = None
                return ['clear' if clear_to == 'ok' else clear_to]
            return []
        self._clear_since = None
        return []

    def median_volts(self, now: float) -> float | None:
        """
        Return the median voltage over MEDIAN_SEC, or None with too few plausible readings.

        Only readings inside the plausible range count (cfg.plausible), so a
        level still needs MIN_MEDIAN_SAMPLES of them, and the board's reading
        on USB power alone, about 1 V, never pulls the median down once a
        pack is connected.
        """
        assert self.cells is not None
        recent = [
            v
            for t, v, _ in self.samples
            if t >= now - MEDIAN_SEC and self.cfg.plausible(v, self.cells)
        ]
        if len(recent) < MIN_MEDIAN_SAMPLES:
            return None
        recent.sort()
        return recent[len(recent) // 2]

    def level_for(self, volts: float) -> str:
        """Return the level a median of `volts` sets."""
        assert self.cells is not None
        if volts <= self.cfg.floor_volts(self.cells):
            return 'floor'
        if volts <= self.cfg.warn_volts(self.cells):
            return 'warn'
        return 'ok'


def status_values(guard: Guard) -> dict[str, str]:
    """Return the /battery/estimate key/values; empty strings for unknown values."""
    est = guard.last
    return {
        'level': guard.level,
        'valid': 'true' if est.valid else 'false',
        'volts': num(est.volts, 2),
        'soc': num(est.soc, 0),
        'power_w': num(est.power_w, 1),
        'minutes_left': num(est.minutes_left, 0),
        'capacity_mah': num(guard.learner.capacity_mah, 0),
        'cells': '' if guard.cells is None else str(guard.cells),
        'cells_known': 'true' if guard.cells_known else 'false',
    }


def csv_name(stamp: str, bench: bool) -> str:
    """Return the log file name; a bench run (a level forced by a flag) gets its own suffix."""
    return stamp + ('_guard_bench.csv' if bench else '_guard.csv')


class CsvLog:
    """
    Append rows to a CSV from a writer thread, flushed and synced per row.

    write() only queues the row. A data drive that stalls (an NVMe sync can
    block for 30 s) then holds up the log, never the guard's tick or its
    /battery/estimate. A power cut loses at most the rows still queued.
    """

    def __init__(self, path: Path) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        new = not path.exists()
        self.path = path
        self._file: IO[str] = open(path, 'a', newline='', buffering=1)
        self._writer = csv.writer(self._file, lineterminator='\n')
        self._rows: queue.Queue[list[Any] | None] = queue.Queue()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        if new:
            self.write(CSV_FIELDS)

    def write(self, row: Sequence[Any]) -> None:
        self._rows.put(list(row))

    def _run(self) -> None:
        while (row := self._rows.get()) is not None:
            self._writer.writerow(row)
            self._file.flush()
            os.fsync(self._file.fileno())

    def close(self, timeout: float = 5.0) -> None:
        """Write what is queued, waiting at most `timeout`, then close the file."""
        self._rows.put(None)
        self._thread.join(timeout)
        if not self._thread.is_alive():
            self._file.close()


def csv_row(sample: Sample | None, guard: Guard, event: str) -> list[str]:
    est = guard.last
    t, volts, amps = sample if sample is not None else (time.time(), None, None)
    return [
        f'{t:.3f}',
        num(volts, 4),
        num(amps, 4),
        num(est.soc, 2),
        num(est.minutes_left, 2),
        num(est.power_w, 2),
        num(guard.learner.capacity_mah, 0),
        '' if guard.cells is None else str(guard.cells),
        guard.level,
        event,
    ]


def load_config(
    warn_cell_volts: float | None = None, floor_cell_volts: float | None = None
) -> BatteryConfig:
    """Return config/battery.yaml with the car profile's override on top."""
    from ament_index_python.packages import get_package_share_directory

    config_dir = Path(get_package_share_directory('neoracer_ros2_driver')) / 'config'
    params = car_profile.node_params('battery', 'battery_guard', config_dir)
    if warn_cell_volts is not None:
        params['warn_cell_volts'] = warn_cell_volts
    if floor_cell_volts is not None:
        params['floor_cell_volts'] = floor_cell_volts
    return BatteryConfig.from_params(params)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument(
        '--warn-cell-volts', type=float, help='override the first level (bench check)'
    )
    parser.add_argument(
        '--floor-cell-volts', type=float, help='override the stronger level (bench check)'
    )
    args = parser.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format='%(asctime)s [%(levelname)s] %(message)s')

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
    from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
    from sensor_msgs.msg import BatteryState
    from std_msgs.msg import String

    cfg = load_config(args.warn_cell_volts, args.floor_cell_volts)
    guard = Guard(cfg)
    folder = data_root.data_dir('health') / 'battery'
    bench = args.warn_cell_volts is not None or args.floor_cell_volts is not None
    csv_log = CsvLog(folder / csv_name(time.strftime('%Y%m%d_%H%M%S'), bench))
    log.info(
        'Battery guard: warn %.2f V per cell, floor %.2f V per cell, %s; warns only; log %s',
        cfg.warn_cell_volts,
        cfg.floor_cell_volts,
        f'{cfg.cells} cells' if cfg.cells else 'cells from the first reading',
        csv_log.path,
    )

    lock = threading.Lock()
    pending: list[Sample] = []
    # Terminal messages go out in order on one thread, so a slow tmux call
    # never holds up the tick.
    announcer = Announcer()
    announcements: queue.Queue[tuple[list[str], str, float | None, float | None, float]] = (
        queue.Queue()
    )

    def announce_worker() -> None:
        while True:
            item = announcements.get()
            try:
                announcer.update(*item)
            except Exception:  # noqa: BLE001
                log.exception('Terminal message failed')
            finally:
                announcements.task_done()

    threading.Thread(target=announce_worker, daemon=True).start()

    def announce(events: list[str], now: float) -> None:
        # No countdown, so no shutdown time for the announcer.
        announcements.put((events, guard.level, None, guard.last.minutes_left, now))

    LEVEL_SEVERITY = {
        'ok': DiagnosticStatus.OK,
        'warn': DiagnosticStatus.WARN,
        'floor': DiagnosticStatus.ERROR,
    }

    class BatteryGuardNode(Node):
        def __init__(self) -> None:
            super().__init__('battery_guard')
            latched = QoSProfile(
                depth=1,
                reliability=QoSReliabilityPolicy.RELIABLE,
                durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            )
            self._pub = self.create_publisher(DiagnosticStatus, '/battery/estimate', latched)
            self.create_subscription(BatteryState, '/battery/state', self._on_state, 10)
            self._pub_dot = self.create_publisher(String, '/dotmatrix/alert', 1)
            self.create_timer(TICK_SEC, self._tick)
            self.create_timer(DISPLAY_CHECK_SEC, self._display)
            self._shown_level = 'ok'
            self._level_since = time.time()
            self._shown_word: str | None = None
            self._shown_at = 0.0

        def _display(self) -> None:
            now = time.time()
            with lock:
                level = guard.level
            if level != self._shown_level:
                self._shown_level = level
                self._level_since = now
            word = battery_display.dot_word(level, now - self._level_since)
            if word is None:
                self._shown_word = None
                return
            if word != self._shown_word or now - self._shown_at >= DISPLAY_SEC:
                self._pub_dot.publish(String(data=word))
                self._shown_word = word
                self._shown_at = now

        def _on_state(self, msg: BatteryState) -> None:
            with lock:
                pending.append((time.time(), float(msg.voltage), -float(msg.current)))

        def _tick(self) -> None:
            now = time.time()
            with lock:
                new, pending[:] = list(pending), []
                for s in new:
                    if guard.add(s):
                        if guard.cells_known:
                            log.info('Battery: %d cells at %.2f V', guard.cells, s[1])
                        else:
                            log.warning('Unknown battery: %.2f V fits no cell count', s[1])
                events = guard.tick(now)
                for s in new:
                    csv_log.write(csv_row(s, guard, ''))
                for event in events:
                    log.warning('Battery %s (%s)', event, status_values(guard))
                    csv_log.write(csv_row(None, guard, event))
                values = status_values(guard)
                announce(events, now)
            msg = DiagnosticStatus()
            msg.name = 'battery'
            msg.level = LEVEL_SEVERITY.get(guard.level, DiagnosticStatus.ERROR)
            msg.message = values['level']
            msg.values = [KeyValue(key=k, value=v) for k, v in values.items()]
            self._pub.publish(msg)

    rclpy.init()
    node = BatteryGuardNode()

    def _stop(signum: int, _frame: FrameType | None) -> None:
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, _stop)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        csv_log.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
