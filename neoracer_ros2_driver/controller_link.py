"""
ESP32 serial link statistics, counted by the controller's serial reader.

The board sends its state line (the ``s`` frame) about 200 times a second,
with the slower ``b``, ``r`` and ``m`` lines beside it. The lines carry no
CRC, no device timestamp and no sequence number (docs/esp32_protocol.md), so
the counters are what the host can see. Counted since the controller
started:

- frames: lines the parser accepted, every tag
- parse_failures: lines with a known tag whose fields did not parse, such as
  a line cut short or two lines run together
- unknown_lines: lines with a tag the parser does not know, apart from the
  board's own chatter (banners and command acks)
- reconnects: serial port reopens after a read error

Each report also carries the last second: the state frame rate and the
longest gap between state frames by the host's clock, taken as each line is
read. The report is a DiagnosticStatus in dictionary form; the controller
publishes it on /diagnostics once a second from the reader thread.

Upstream's pit_link.py also counts CRC failures, dropped frames, skipped
bytes and board resets from the fields of its binary frame. The ESP32's text
lines give no source for them, so they are not here.

No ROS dependency, so it is unit-testable.
"""

from __future__ import annotations

from typing import Any

REPORT_SEC = 1.0
STATUS_NAME = 'controller: esp32 link'
# The same key the RealSense driver uses for its stream rates, so the rate
# readers (scripts/sysinfo.py DIAGNOSTIC_RATE_NAMES) take this one too.
RATE_KEY = 'Actual frequency (Hz)'
# A gap this long between state frames is ten frames missing from the 200 Hz
# stream, the mark of a stalled link. The board zeroes its target speed and
# centres the steering 500 ms after the last command, so a stall this short
# does not stop the car by itself.
STALL_MS = 50.0
# The lines that carry the board's 200 Hz state: `s` (NEORACER_V1.1 and
# later, odometry and IMU in one line) and the legacy `o` (odometry alone).
# The controller publishes /odom and /encoder/speed from each of them, so
# their rate is the rate of the 200 Hz topics.
STATE_TAGS = frozenset({'s', 'o'})

OK, WARN, ERROR = 0, 1, 2

COUNTERS = ('frames', 'parse_failures', 'unknown_lines', 'reconnects')


class LinkStats:
    """Counters and the 1 s window; every method takes the time, so it is testable."""

    def __init__(self, now: float) -> None:
        self.counts = dict.fromkeys(COUNTERS, 0)
        self.longest_gap_ms = 0.0
        self._last_state: float | None = None
        self._window_start = now
        self._window_frames = 0
        self._window_gap_ms = 0.0
        self._window_problems = 0

    def frame(self, now: float, tag: str) -> None:
        """Count one accepted line; a state frame also feeds the rate and the gap."""
        self.counts['frames'] += 1
        if tag not in STATE_TAGS:
            return
        self._window_frames += 1
        if self._last_state is not None:
            gap_ms = (now - self._last_state) * 1000.0
            self._window_gap_ms = max(self._window_gap_ms, gap_ms)
            self.longest_gap_ms = max(self.longest_gap_ms, gap_ms)
        self._last_state = now

    def parse_failure(self) -> None:
        self.counts['parse_failures'] += 1
        self._window_problems += 1

    def unknown_line(self) -> None:
        self.counts['unknown_lines'] += 1

    def reconnect(self) -> None:
        self.counts['reconnects'] += 1
        self._window_problems += 1
        # The next state frame's time is not comparable with the last one.
        self._last_state = None

    def due(self, now: float) -> bool:
        return now - self._window_start >= REPORT_SEC

    def report(self, now: float) -> dict[str, Any]:
        """Return {level, message, values} for the window ending now, and start a new window."""
        span = max(now - self._window_start, 1e-6)
        rate = self._window_frames / span
        if self._window_frames == 0:
            level, message = ERROR, 'no frames'
        elif self._window_problems or self._window_gap_ms > STALL_MS:
            level, message = WARN, f'{rate:.0f} Hz, frames lost'
        else:
            level, message = OK, f'{rate:.0f} Hz'
        values = {
            RATE_KEY: f'{rate:.1f}',
            'gap_ms': f'{self._window_gap_ms:.1f}',
            'longest_gap_ms': f'{self.longest_gap_ms:.1f}',
            **{key: str(n) for key, n in self.counts.items()},
        }
        self._window_start = now
        self._window_frames = 0
        self._window_gap_ms = 0.0
        self._window_problems = 0
        return {'level': level, 'message': message, 'values': values}
