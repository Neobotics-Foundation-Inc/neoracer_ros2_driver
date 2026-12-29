"""Unit tests for led_matrix_node's serial writes against a fake port (no hardware)."""

import pytest
import rclpy

from neoracer_ros2_driver import led_matrix_node as lm


class FakeSerial:
    """Stand-in for serial.Serial that records every write."""

    instances = []

    def __init__(self, **kwargs):
        self.kwargs = kwargs
        self.writes = []
        self.is_open = True
        FakeSerial.instances.append(self)

    def write(self, data):
        self.writes.append(data)
        return len(data)

    def close(self):
        self.is_open = False

    @property
    def text(self):
        """Every write decoded and joined, in order."""
        return b''.join(self.writes).decode('utf-8')


@pytest.fixture
def node(monkeypatch):
    """Build a LedMatrixNode wired to a FakeSerial, torn down after the test."""
    FakeSerial.instances.clear()
    monkeypatch.setattr(lm.serial, 'Serial', FakeSerial)
    rclpy.init()
    node = lm.LedMatrixNode()
    yield node
    if rclpy.ok():
        rclpy.shutdown()


def _msg(text):
    msg = lm.String()
    msg.data = text
    return msg


def test_idle_text_written_on_startup(node):
    assert node.serial.text == 'N\n'


def test_idle_text_restored_on_shutdown(node):
    node._on_text(_msg('NEORACER'))
    node._on_text(_msg(' '))
    serial = node.serial
    node.destroy_node()

    assert serial.text == 'N\nNEORACER\n \nN\n'
    assert serial.is_open is False


def test_incoming_text_is_newline_terminated(node):
    node._on_text(_msg('HELLO'))
    assert node.serial.writes[-1] == b'HELLO\n'


def test_existing_newline_is_not_doubled(node):
    node._on_text(_msg('HELLO\n'))
    assert node.serial.writes[-1] == b'HELLO\n'


def test_write_noops_on_closed_port(node):
    node.serial.close()
    node._write('HELLO')
    assert node.serial.text == 'N\n'


def test_serial_write_failure_is_logged_not_raised(node):
    def boom(data):
        raise lm.serial.SerialException('port went away')

    node.serial.write = boom
    node._on_text(_msg('HELLO'))


def _node_with_args(monkeypatch, args):
    """Build a node under a context started with the given ROS arguments."""
    FakeSerial.instances.clear()
    monkeypatch.setattr(lm.serial, 'Serial', FakeSerial)
    rclpy.init(args=args)
    return lm.LedMatrixNode()


def test_idle_text_is_configurable(monkeypatch):
    try:
        node = _node_with_args(monkeypatch, ['--ros-args', '-p', 'idle_text:=X'])
        node._on_text(_msg('HELLO'))
        node.destroy_node()
        assert node.idle_text == 'X'
        assert FakeSerial.instances[-1].text == 'X\nHELLO\nX\n'
    finally:
        if rclpy.ok():
            rclpy.shutdown()


def test_main_routes_sigterm_through_rclpy(monkeypatch):
    # Only rclpy's handler breaks the wait set, so anything else leaves the
    # shutdown idle write unreached under systemd. run_node starts rclpy with
    # its default handlers, which cover SIGINT and SIGTERM on the default
    # context.
    from rclpy.signals import get_current_signal_handlers_options, SignalHandlerOptions

    FakeSerial.instances.clear()
    monkeypatch.setattr(lm.serial, 'Serial', FakeSerial)
    captured = {}
    real_init = rclpy.init

    def fake_init(**kwargs):
        captured.update(kwargs)
        real_init(**kwargs)
        captured['installed'] = get_current_signal_handlers_options()

    monkeypatch.setattr(lm.rclpy, 'init', fake_init)
    monkeypatch.setattr(lm.rclpy, 'spin', lambda node: None)
    try:
        lm.main()
        assert 'signal_handler_options' not in captured
        # The getter returns a new enum object on every call, so compare by value.
        assert captured['installed'] == SignalHandlerOptions.ALL
        assert FakeSerial.instances[-1].text == 'N\nN\n'
    finally:
        if rclpy.ok():
            rclpy.shutdown()


def test_valueless_idle_text_leaves_the_panel_alone(monkeypatch):
    # An override that parses to no value reaches declare_parameter() as None.
    try:
        node = _node_with_args(monkeypatch, ['--ros-args', '-p', 'idle_text:= '])
        node._on_text(_msg('HELLO'))
        node.destroy_node()
        assert node.idle_text is None
        assert FakeSerial.instances[-1].text == 'HELLO\n'
    finally:
        if rclpy.ok():
            rclpy.shutdown()


def _alert(text):
    msg = lm.String()
    msg.data = text
    return msg


def test_a_fresh_alert_is_written_ahead_of_the_user_text(node):
    node._on_text(_msg('HELLO'))
    node._on_alert(_alert('LOW'))
    assert node.serial.writes[-1] == b'LOW\n'
    # A user text that arrives while the alert is fresh waits.
    node._on_text(_msg('WORLD'))
    assert node.serial.text == 'N\nHELLO\nLOW\n'


def test_the_user_text_comes_back_when_the_alert_goes_stale(node):
    node._on_text(_msg('HELLO'))
    node._on_alert(_alert('LOW'))
    node._alert_stamp = 100.0
    node._refresh(now=100.0 + node.alert_timeout_sec)
    assert node.serial.writes[-1] == b'LOW\n'
    node._refresh(now=100.1 + node.alert_timeout_sec)
    assert node.serial.writes[-1] == b'HELLO\n'


def test_idle_text_comes_back_when_no_user_text_was_sent(node):
    node._on_alert(_alert('BATT'))
    node._alert_stamp = 100.0
    node._refresh(now=103.0)
    assert node.serial.text == 'N\nBATT\nN\n'


def test_a_stale_alert_is_not_written(node):
    node._alert, node._alert_stamp = 'LOW', 100.0
    node._refresh(now=103.0)
    assert node.serial.text == 'N\n'
    # The user's text goes straight to the panel past a stale alert.
    node._on_text(_msg('HELLO'))
    assert node.serial.writes[-1] == b'HELLO\n'


def test_a_text_is_written_only_when_it_changes(node):
    # The panel restarts its scroll on every write, so the guard's repeats
    # and a student's repeats reach it once.
    node._on_alert(_alert('LOW'))
    node._on_alert(_alert('LOW'))
    node._on_alert(_alert('BATT'))
    node._alert = None
    node._on_text(_msg('HELLO'))
    node._on_text(_msg('HELLO'))
    node._on_text(_msg('HELLO\n'))
    assert node.serial.text == 'N\nLOW\nBATT\nHELLO\n'


def test_alert_parameters_are_configurable(monkeypatch):
    try:
        node = _node_with_args(
            monkeypatch,
            ['--ros-args', '-p', 'alert_topic:=/panel/alert', '-p', 'alert_timeout_sec:=0.5'],
        )
        assert node.alert_topic == '/panel/alert'
        assert node.alert_timeout_sec == 0.5
        node._alert, node._alert_stamp = 'LOW', 100.0
        node._refresh(now=100.4)
        node._refresh(now=100.6)
        node.destroy_node()
        assert FakeSerial.instances[-1].text == 'N\nLOW\nN\nN\n'
    finally:
        if rclpy.ok():
            rclpy.shutdown()


@pytest.mark.parametrize('value', ['-1.0', '0.0'])
def test_a_bad_alert_timeout_falls_back_to_the_default(monkeypatch, value):
    try:
        node = _node_with_args(monkeypatch, ['--ros-args', '-p', f'alert_timeout_sec:={value}'])
        assert node.alert_timeout_sec == 2.0
    finally:
        if rclpy.ok():
            rclpy.shutdown()


def test_an_integer_alert_timeout_is_read_as_a_number(monkeypatch):
    # A YAML `alert_timeout_sec: 3` arrives as an int; a strictly typed double
    # parameter would stop the node at start.
    try:
        node = _node_with_args(monkeypatch, ['--ros-args', '-p', 'alert_timeout_sec:=3'])
        assert node.alert_timeout_sec == 3.0
    finally:
        if rclpy.ok():
            rclpy.shutdown()
