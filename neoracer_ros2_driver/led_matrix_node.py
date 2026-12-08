#!/usr/bin/env python3

"""
USB-UART bridge for the Neoracer's 8x8 dot-matrix display.

The panel is driven by a small firmware that renders (and auto-scrolls) ASCII
text received over a serial link. This node is a thin passthrough: it subscribes
to ``/dotmatrix/text`` (std_msgs/String) - the topic the student library's
``display.show_text()`` publishes to - and writes each message to the serial
port, appending a newline so the firmware knows the line is complete.

A second input, ``/dotmatrix/alert`` (std_msgs/String), carries the battery
guard's words (scripts/battery_guard.py). An alert received within
``alert_timeout_sec`` is written ahead of the user's text; once it goes stale
the last user text, or ``idle_text`` when none was sent, is written back. The
panel restarts its scroll on every write, so a text is written only when it
differs from the last text written.

The panel holds the last frame written, so ``idle_text`` is written once the
port is open and again on shutdown to leave the display in a known state.

Dependencies: pyserial (``serial``).
"""

import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

import serial

# How often the node checks whether the alert has gone stale, so the user
# text comes back within this long after alert_timeout_sec.
POLL_SEC = 0.5


class LedMatrixNode(Node):
    """Forward ``/dotmatrix/text`` strings to the USB-UART 8x8 display."""

    def __init__(self):
        super().__init__('led_matrix_node')

        # /dev/osrbot_led_matrix is the stable udev symlink to the display's
        # USB-UART adapter. baud matters here (real UART, unlike the ESP32 CDC).
        self.port = self.declare_parameter('port', '/dev/osrbot_led_matrix').value
        self.baud = self.declare_parameter('baud', 115200).value
        self.input_topic = self.declare_parameter('input_topic', '/dotmatrix/text').value
        # The battery guard's words win over input_topic while they are fresh.
        self.alert_topic = self.declare_parameter('alert_topic', '/dotmatrix/alert').value
        # An alert counts as fresh only this long after its last message. A
        # value that is not a finite number above 0 would hide every alert, so
        # it is logged and replaced by the default.
        timeout = self.declare_parameter('alert_timeout_sec', 2.0).value
        if not (isinstance(timeout, (int, float)) and math.isfinite(timeout) and timeout > 0):
            self.get_logger().error(
                f'[ERROR] alert_timeout_sec {timeout!r} is not a finite number above 0; using 2.0'
            )
            timeout = 2.0
        self.alert_timeout_sec = float(timeout)
        self.append_newline = self.declare_parameter('append_newline', True).value
        # The panel's power-on frame, restated here because nothing else in the
        # stack writes it. " " for a blank idle panel.
        self.idle_text = self.declare_parameter('idle_text', 'N').value

        # The last user text, the last alert and its time, and the last line
        # written to the panel.
        self._user_text = None
        self._alert = None
        self._alert_stamp = 0.0
        self._shown = None

        try:
            self.serial = serial.Serial(
                port=self.port,
                baudrate=self.baud,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=0.1,
                xonxoff=False,
                rtscts=False,
            )
            self.get_logger().info(f'[INFO] LED matrix connected: {self.port}')
        except serial.SerialException as e:
            self.get_logger().fatal(f"[ERROR] Could not open '{self.port}': {e}")
            rclpy.shutdown()
            return

        self._write_idle()

        self.create_subscription(String, self.input_topic, self._on_text, 10)
        self.create_subscription(String, self.alert_topic, self._on_alert, 10)
        self.create_timer(POLL_SEC, self._refresh)
        self.get_logger().info(
            f'[INFO] LED matrix node ready, subscribed to {self.input_topic} '
            f'and {self.alert_topic}'
        )

    def _line(self, text: str) -> str:
        """Return ``text`` as the panel takes it, newline-terminated."""
        if self.append_newline and (not text or text[-1] != '\n'):
            text += '\n'
        return text

    def _write(self, text: str):
        """Write one string to the display, newline-terminated."""
        if getattr(self, 'serial', None) is None or not self.serial.is_open:
            return
        line = self._line(text)
        try:
            self.serial.write(line.encode('utf-8'))
        except serial.SerialException as e:
            self.get_logger().error(f'[ERROR] Could not write to display: {e}')
            return
        self._shown = line

    def _write_idle(self):
        """Write the idle frame, unless ``idle_text`` resolved to no value."""
        if self.idle_text is not None:
            self._write(self.idle_text)

    def _wanted(self, now: float):
        """Return the text for ``now``: a fresh alert, else the user's text, else ``idle_text``."""
        if self._alert is not None and now - self._alert_stamp <= self.alert_timeout_sec:
            return self._alert
        if self._user_text is not None:
            return self._user_text
        return self.idle_text

    def _refresh(self, now=None):
        """Write what the panel should show, when it differs from the last write."""
        text = self._wanted(time.monotonic() if now is None else now)
        if text is not None and self._line(text) != self._shown:
            self._write(text)

    def _on_text(self, msg: String):
        """Keep the user's text and show it, unless a fresh alert holds the panel."""
        self._user_text = msg.data
        self._refresh()

    def _on_alert(self, msg: String):
        """Keep the alert word, stamp it and show it."""
        self._alert = msg.data
        self._alert_stamp = time.monotonic()
        self._refresh()

    def destroy_node(self):
        """Restore the idle frame, then close the serial port."""
        if getattr(self, 'serial', None) is not None and self.serial.is_open:
            self._write_idle()
            self.serial.close()
        super().destroy_node()


def main(args=None):
    """Spin the LED matrix node until shutdown."""
    # ALL puts SIGTERM on rclpy's handler so the teardown below runs under
    # systemd; a signal.signal() handler would not run until rcl_wait returned.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.ALL)
    node = LedMatrixNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
