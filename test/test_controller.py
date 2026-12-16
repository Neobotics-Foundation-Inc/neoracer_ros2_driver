"""
Unit tests for the ESP32 bridge: controller_lib (no ROS required) and the serial reader.

The reader tests load controller.py with the ROS stand-ins and a stand-in
serial module off the car, and skip where neither is there.
"""

import math
from pathlib import Path
import re
import threading
from types import SimpleNamespace

from conftest import load_controller, load_script
from neoracer_ros2_driver import controller_lib as cl
import pytest
import yaml

ROOT = Path(__file__).resolve().parent.parent

# Mapping config matching the config/controller.yaml defaults. The firmware
# sends raw SBUS counts: sticks 240 to 1807, centre 1023, -1 on failsafe.
DEFAULT_CFG = {
    'rc_min': 240,
    'rc_center': 1023,
    'rc_max': 1807,
    'rc_deadband': 0.05,
    'rc_failsafe_below': 0,
    'num_axes': 6,
    'num_buttons': 11,
    'trigger_axes': [2, 5],
    'throttle_axis': 1,
    'throttle_channel': 2,
    'throttle_sign': 1,
    'steering_axis': 3,
    'steering_channel': 0,
    'steering_sign': -1,
    'mode_channel': 6,
    'mode_mid_thresh': -1.0,
    'mode_high_thresh': 0.608,
    'mode_idle_button': -1,
    'mode_manual_button': 4,
    'mode_autonomy_button': 5,
    'aux_button_channels': [],
    'aux_button_indices': [],
    'aux_button_thresh': 0.5,
}


def _channels(**overrides):
    """Build a 10-channel RC list defaulting every channel to center (1023)."""
    ch = [1023] * 10
    for i, v in overrides.items():
        ch[int(i)] = v
    return ch


# ---------- parse_serial_data ----------


def test_parse_imu():
    data, tag = cl.parse_serial_data(
        'i -0.0072 -0.0061 0.7560 0.6545 -0.0179 -0.1542 9.8467 0.1297 0.0441 -0.0715'
    )
    assert tag == 'i'
    assert data['q_w'] == 0.6545
    assert data['a_z'] == 9.8467
    assert data['g_x'] == 0.1297


def test_parse_odom():
    data, tag = cl.parse_serial_data('o 5.4118 7.2407 0.0 0.0 0.0 0.0 1.4828')
    assert tag == 'o'
    assert data['p_x'] == 5.4118
    assert data['yaw'] == 1.4828


def test_parse_rc():
    data, tag = cl.parse_serial_data('r 1000 1500 2000 -1 1234 1 1 1 1 1')
    assert tag == 'r'
    assert data['channels'] == [1000, 1500, 2000, -1, 1234, 1, 1, 1, 1, 1]


def test_parse_mag():
    data, tag = cl.parse_serial_data('m 0.4330 -0.0040 0.0290')
    assert tag == 'm'
    assert data['mag_x'] == 0.4330


def test_parse_blank_and_unknown():
    assert cl.parse_serial_data('') == (None, None)
    assert cl.parse_serial_data('x 1 2 3') == (None, None)
    # wrong field count for a known tag is ignored, not crashed
    assert cl.parse_serial_data('i 1 2 3') == (None, None)


# ---------- normalize_channel ----------


def test_normalize_center_min_max():
    assert cl.normalize_channel(1500, 1000, 1500, 2000, 0.0) == 0.0
    assert cl.normalize_channel(2000, 1000, 1500, 2000, 0.0) == 1.0
    assert cl.normalize_channel(1000, 1000, 1500, 2000, 0.0) == -1.0


def test_normalize_failsafe_and_deadband():
    # -1 (transmitter off) and anything below failsafe -> neutral
    assert cl.normalize_channel(-1, 1000, 1500, 2000, 0.05) == 0.0
    # within deadband of center -> 0
    assert cl.normalize_channel(1510, 1000, 1500, 2000, 0.05) == 0.0
    # clamps beyond range
    assert cl.normalize_channel(2500, 1000, 1500, 2000, 0.0) == 1.0


# ---------- motor_to_command ----------


def test_motor_to_command_scaling_and_format():
    assert cl.motor_to_command(1.0, 0.0, 6.0, 30.0, 0.0) == 'v 6.000 0.00\n'
    assert cl.motor_to_command(-1.0, 1.0, 6.0, 30.0, 0.0) == 'v -6.000 30.00\n'
    # clamps out-of-range inputs and applies trim
    assert cl.motor_to_command(2.0, -2.0, 6.0, 30.0, 4.0) == 'v 6.000 -26.00\n'


@pytest.mark.parametrize('bad', [float('nan'), float('inf'), float('-inf')])
def test_motor_to_command_stops_on_a_value_that_is_not_finite(bad):
    # clamp() alone would send full speed or full lock for these.
    assert cl.motor_to_command(bad, bad, 6.0, 30.0, 0.0) == 'v 0.000 0.00\n'
    assert cl.motor_to_command(bad, bad, 6.0, 30.0, 4.0) == 'v 0.000 4.00\n'
    # Each field on its own: the other keeps its value.
    assert cl.motor_to_command(bad, 1.0, 6.0, 30.0, 0.0) == 'v 0.000 30.00\n'
    assert cl.motor_to_command(0.5, bad, 6.0, 30.0, 0.0) == 'v 3.000 0.00\n'


@pytest.mark.parametrize('bad', [math.nan, math.inf, -math.inf])
def test_a_trim_that_is_not_finite_reads_as_zero(bad):
    # The trim is added to every steering command, so a NaN trim would turn
    # each one into NaN.
    assert cl.motor_to_command(0.0, 0.0, 6.0, 30.0, bad) == 'v 0.000 0.00\n'
    assert cl.motor_to_command(0.5, 1.0, 6.0, 30.0, bad) == 'v 3.000 30.00\n'


# ---------- rc_to_joy ----------


def test_rc_to_joy_shape_and_trigger_rest():
    axes, buttons = cl.rc_to_joy(_channels(), DEFAULT_CFG)
    assert len(axes) == 6 and len(buttons) == 11
    # triggers rest at +1.0
    assert axes[2] == 1.0 and axes[5] == 1.0
    # centered sticks -> 0
    assert axes[1] == 0.0 and axes[3] == 0.0


def test_rc_to_joy_throttle_and_steering():
    axes, _ = cl.rc_to_joy(_channels(**{'2': 1807, '0': 240}), DEFAULT_CFG)
    assert axes[1] == 1.0  # throttle channel 2 full -> axis 1
    assert axes[3] == 1.0  # steering channel 0 min, stick left -> axis 3 reads +1


def test_rc_to_joy_mode_switch_follows_the_firmware():
    # The firmware: a count below 1500 on index 6 is manual, 1500 or more autonomy.
    # Switch up (240) and middle (1023) -> manual button 4.
    for count in (240, 1023):
        _, buttons = cl.rc_to_joy(_channels(**{'6': count}), DEFAULT_CFG)
        assert buttons[4] == 1 and buttons[5] == 0, count
    # Switch down (1807) -> autonomy button 5.
    _, buttons = cl.rc_to_joy(_channels(**{'6': 1807}), DEFAULT_CFG)
    assert buttons[5] == 1 and buttons[4] == 0


def test_rc_to_joy_mode_split_is_the_firmwares_1500():
    _, buttons = cl.rc_to_joy(_channels(**{'6': 1499}), DEFAULT_CFG)
    assert buttons[4] == 1 and buttons[5] == 0
    _, buttons = cl.rc_to_joy(_channels(**{'6': 1500}), DEFAULT_CFG)
    assert buttons[5] == 1 and buttons[4] == 0


def test_rc_to_joy_failsafe_is_neutral():
    # transmitter off: every channel -1 -> sticks neutral, no mode buttons
    axes, buttons = cl.rc_to_joy([-1] * 10, DEFAULT_CFG)
    assert axes[1] == 0.0 and axes[3] == 0.0
    assert buttons[4] == 0 and buttons[5] == 0
    assert axes[2] == 1.0 and axes[5] == 1.0


def test_rc_to_joy_aux_buttons():
    cfg = dict(DEFAULT_CFG, aux_button_channels=[6], aux_button_indices=[0])
    _, buttons = cl.rc_to_joy(_channels(**{'6': 1807}), cfg)
    assert buttons[0] == 1


# ---------- rc_to_channels ----------


def test_rc_to_channels_preserves_firmware_order_and_length():
    # Centered stick reads 0.0; full deflection reads +-1.0, in channel order.
    out = cl.rc_to_channels(_channels(**{'0': 1807, '9': 240}), DEFAULT_CFG)
    assert len(out) == 10
    assert out[0] == 1.0
    assert out[9] == -1.0
    assert all(v == 0.0 for v in out[1:9])


def test_rc_to_channels_failsafe_is_neutral():
    assert cl.rc_to_channels([-1] * 10, DEFAULT_CFG) == [0.0] * 10


def test_rc_to_channels_empty_and_none():
    assert cl.rc_to_channels(None, DEFAULT_CFG) == []
    assert cl.rc_to_channels([], DEFAULT_CFG) == []


# ---------- battery_fraction ----------


def test_battery_fraction_3s():
    assert cl.battery_fraction(12.6) == 1.0
    assert cl.battery_fraction(10.8) == 0.0
    assert abs(cl.battery_fraction(11.7) - 0.5) < 1e-9
    assert cl.battery_fraction(13.0) == 1.0
    assert cl.battery_fraction(9.0) == 0.0


# ---------- rc_link_up ----------


# Frames read on the dev car on 2026-11-11: at rest with the switches low, the
# first frame after the handset comes back on, and the frame while it is off.
CAR_REST_FRAME = [1023, 1023, 1023, 1023, 240, 240, 240, 240, 1023, 1023]
CAR_RECONNECT_FRAME = [1023] * 10
CAR_NO_SIGNAL_FRAME = [-1] * 10


def test_rc_link_up_for_sbus_counts():
    assert cl.rc_link_up(_channels())
    assert cl.rc_link_up(_channels(**{'0': 240, '1': 1807}))
    assert cl.rc_link_up(_channels(**{'0': 0, '1': 2047}))  # both band edges inclusive


def test_rc_link_up_on_the_cars_frames():
    assert cl.rc_link_up(CAR_REST_FRAME)
    assert cl.rc_link_up(CAR_RECONNECT_FRAME)


def test_rc_link_down_when_the_transmitter_is_off():
    assert not cl.rc_link_up(CAR_NO_SIGNAL_FRAME)


def test_rc_link_down_on_one_dead_channel():
    assert not cl.rc_link_up(_channels(**{'3': -1}))


def test_rc_link_down_on_an_impossible_count():
    assert not cl.rc_link_up(_channels(**{'3': 2600}))
    assert not cl.rc_link_up(_channels(**{'3': 2048}))
    assert not cl.rc_link_up(_channels(**{'3': -2}))


def test_rc_link_down_with_no_channels():
    assert not cl.rc_link_up([])
    assert not cl.rc_link_up(None)


# ---------- SBUS calibration ----------


def test_sbus_centre_and_ends():
    assert cl.normalize_channel(1023, 240, 1023, 1807, 0.05, 0) == 0.0
    assert cl.normalize_channel(240, 240, 1023, 1807, 0.05, 0) == -1.0
    assert cl.normalize_channel(1807, 240, 1023, 1807, 0.05, 0) == 1.0


def test_a_real_240_is_a_value_not_failsafe():
    assert cl.normalize_channel(240, 240, 1023, 1807, 0.05) == -1.0
    axes, _ = cl.rc_to_joy(_channels(**{'2': 240}), DEFAULT_CFG)
    assert axes[1] == -1.0


def test_failsafe_minus_one_reads_neutral_with_no_buttons():
    assert cl.normalize_channel(-1, 240, 1023, 1807, 0.05) == 0.0
    axes, buttons = cl.rc_to_joy([-1] * 10, DEFAULT_CFG)
    assert axes[1] == 0.0 and axes[3] == 0.0
    assert not any(buttons)


def test_centred_sticks_read_zero_on_both_topics():
    axes, _ = cl.rc_to_joy(_channels(), DEFAULT_CFG)
    assert axes[1] == 0.0 and axes[3] == 0.0
    assert cl.rc_to_channels(_channels(), DEFAULT_CFG) == [0.0] * 10


def test_a_count_of_zero_is_the_low_end_not_failsafe():
    assert cl.normalize_channel(0, 240, 1023, 1807, 0.05) == -1.0
    axes, _ = cl.rc_to_joy(_channels(**{'2': 0}), DEFAULT_CFG)
    assert axes[1] == -1.0


def test_only_the_mode_channel_in_failsafe_sets_no_buttons():
    # The sticks still read; only the mode button is withheld.
    axes, buttons = cl.rc_to_joy(_channels(**{'6': -1, '2': 1807, '0': 240}), DEFAULT_CFG)
    assert not any(buttons)
    assert axes[1] == 1.0 and axes[3] == 1.0


def test_the_cars_rest_frame_reads_centred_and_manual():
    # F08's frame from the dev car at rest: sticks centred, mode switch up.
    axes, buttons = cl.rc_to_joy(CAR_REST_FRAME, DEFAULT_CFG)
    assert axes == [0.0, 0.0, 1.0, 0.0, 0.0, 1.0]
    assert buttons[4] == 1 and sum(buttons) == 1


def test_stick_right_reads_minus_one_on_joy_as_a_ros_gamepad():
    # The student library negates axes[3] for its x, so right must read -1
    # here for the library to report +1. /rc/channels keeps the wiring.
    right = list(CAR_REST_FRAME)
    right[0] = 1807
    axes, _ = cl.rc_to_joy(right, DEFAULT_CFG)
    assert axes[3] == -1.0
    assert cl.rc_to_channels(right, DEFAULT_CFG)[0] == 1.0
    forward = list(CAR_REST_FRAME)
    forward[2] = 1807
    axes, _ = cl.rc_to_joy(forward, DEFAULT_CFG)
    assert axes[1] == 1.0


def test_shipped_yaml_and_code_defaults_match_the_test_config():
    yaml_cfg = yaml.safe_load((ROOT / 'config' / 'controller.yaml').read_text())
    params = yaml_cfg['controller_node']['ros__parameters']
    source = (ROOT / 'neoracer_ros2_driver' / 'controller.py').read_text()
    for key in (
        'rc_min',
        'rc_center',
        'rc_max',
        'rc_failsafe_below',
        'mode_channel',
        'mode_mid_thresh',
        'mode_high_thresh',
        'throttle_sign',
        'steering_sign',
    ):
        assert params[key] == DEFAULT_CFG[key], key
        match = re.search(rf"p\('{key}', ([-0-9.]+)\)", source)
        assert match and float(match.group(1)) == DEFAULT_CFG[key], key


# ---- Board steering trim (`trim get` / `trim set`) ----

TRIM_GET_REPLY = 'TRIM: -1.00deg center_pwm=1483us range=-5.0..5.0deg'


def test_the_trim_reply_gives_the_trim_and_the_range():
    assert cl.parse_trim_reply(TRIM_GET_REPLY) == (-1.0, -5.0, 5.0)
    assert cl.parse_trim_reply('TRIM: 2.35deg center_pwm=1539us range=-5.0..5.0deg') == (
        2.35,
        -5.0,
        5.0,
    )


def test_other_lines_are_not_a_trim_reply():
    for line in ('OK: steering trim=-1.50deg save queued', 'ERROR: trim set needs degrees', ''):
        assert cl.parse_trim_reply(line) is None
    assert cl.parse_trim_reply('TRIM: xdeg center_pwm=1500us range=-5.0..5.0deg') is None


def test_board_replies_are_told_apart_from_the_data_stream():
    assert cl.is_board_reply(TRIM_GET_REPLY)
    assert cl.is_board_reply('OK: steering trim=-1.50deg save queued')
    assert cl.is_board_reply('ERROR: use trim get|set <deg>|reset')
    assert cl.is_board_reply(FW_VERSION_REPLY)
    for line in ('s 0 0 0 0 0 0 0 0 0 0 1 0 0 9.8 0 0 0', 'b 11.7', 'r 1023', 'OK', 'ERROR'):
        assert not cl.is_board_reply(line)
    assert not cl.is_board_reply('FW NEORACER banner')  # chatter, not a reply


def test_the_set_command_has_two_decimals():
    assert cl.trim_set_command(-1.5) == 'trim set -1.50\n'
    assert cl.trim_set_command(0.123) == 'trim set 0.12\n'


def test_only_a_finite_number_inside_the_range_is_sent():
    # The firmware saves NaN as it is, so the driver checks before sending.
    assert cl.trim_problem(-1.5, -5.0, 5.0) == ''
    assert cl.trim_problem(-2, -5.0, 5.0) == ''
    assert cl.trim_problem(5.0, -5.0, 5.0) == ''
    for bad in (float('nan'), float('inf'), -float('inf'), 9.0, -5.01, True, 'left', None):
        assert cl.trim_problem(bad, -5.0, 5.0), bad


def test_a_write_is_accepted_only_when_the_board_reads_it_back():
    ok_reply = 'OK: steering trim=-1.50deg save queued'
    read_back = 'TRIM: -1.50deg center_pwm=1475us range=-5.0..5.0deg'
    assert cl.trim_write_outcome(-1.5, ok_reply, read_back) == (True, '')
    # Two decimals, as the board prints them.
    assert cl.trim_write_outcome(-1.504, ok_reply, read_back)[0]


def test_a_write_is_rejected_without_ok_or_without_the_read_back():
    read_back = 'TRIM: -1.50deg center_pwm=1475us range=-5.0..5.0deg'
    full = 'ERROR: steering trim=-1.50deg active, NVS save queue full'
    assert cl.trim_write_outcome(-1.5, full, read_back) == (False, f'the board answered: {full}')
    assert not cl.trim_write_outcome(-1.5, None, read_back)[0]
    assert not cl.trim_write_outcome(-1.5, 'OK: steering trim=-1.50deg save queued', None)[0]
    stale = 'TRIM: -1.00deg center_pwm=1483us range=-5.0..5.0deg'
    accepted, reason = cl.trim_write_outcome(-1.5, 'OK: steering trim=-1.50deg', stale)
    assert not accepted and '-1.00' in reason


def test_a_board_holding_nan_reads_as_nan_with_its_range():
    trim, low, high = cl.parse_trim_reply('TRIM: nandeg center_pwm=1000us range=-5.0..5.0deg')
    assert math.isnan(trim) and (low, high) == (-5.0, 5.0)


def test_only_a_motor_speed_of_zero_leaves_the_car_still():
    assert not cl.motor_moving(0.0) and not cl.motor_moving(-0.0005)
    assert cl.motor_moving(0.01) and cl.motor_moving(-1.0)
    # NaN is not a stop the sender meant, so NaN drives (the board gets 0 for it).
    assert cl.motor_moving(float('nan'))


# ---- Board firmware version (`fw version`) ----

FW_VERSION_REPLY = 'FW_VERSION: ProjectVer=NEORACER_V1.2-20260714-gab06ac4, Proto=1.1'
FW_VERSION_FIELDS = {'ProjectVer': 'NEORACER_V1.2-20260714-gab06ac4', 'Proto': '1.1'}


def test_the_version_reply_gives_its_fields_and_its_payload():
    assert cl.parse_fw_version(FW_VERSION_REPLY) == FW_VERSION_FIELDS
    assert cl.fw_version_payload(FW_VERSION_REPLY) == (
        'ProjectVer=NEORACER_V1.2-20260714-gab06ac4, Proto=1.1'
    )


def test_spaces_and_extra_fields_in_the_version_reply_are_taken():
    line = 'FW_VERSION:ProjectVer = X-1 ,Proto=1.1,, Board=rev2 \n'
    assert cl.parse_fw_version(line) == {'ProjectVer': 'X-1', 'Proto': '1.1', 'Board': 'rev2'}


def test_a_version_reply_missing_a_field_gives_what_it_has():
    assert cl.parse_fw_version('FW_VERSION: ProjectVer=X-1') == {'ProjectVer': 'X-1'}
    assert cl.parse_fw_version('FW_VERSION: Proto=') == {'Proto': ''}


@pytest.mark.parametrize(
    'line',
    [
        'FW_VERSION:',
        'FW_VERSION: ProjectVer',  # a field without an equals sign
        'FW_VERSION: =1.1',  # a field without a key
        'FW_VERSION: ProjectVer=X-1, Proto',  # one good field beside a malformed one
        'FW NEORACER banner',
        "ERROR: unknown command. Type 'help'",
        TRIM_GET_REPLY,
        '',
    ],
)
def test_other_lines_are_not_a_version_reply(line):
    assert cl.parse_fw_version(line) == {}


# ---- The serial reader: link counting and the reopen path ----
#
# These load controller.py the way test_controller_board.py does, with a
# stand-in serial module off the car (conftest.load_controller), and drive
# read_serial_loop over a scripted port with a scripted clock.

STATE_LINE = b's 0.0 0.0 0.0 0.5 0.0 0.0 0.0 0.0 0.0 0.0 1.0 0.0 0.0 9.81 0.0 0.0 0.0\n'


@pytest.fixture(scope='module')
def controller():
    return load_controller()


class _Clock:
    """time.monotonic() and time.sleep() for the reader, under test control."""

    def __init__(self):
        self.t = 100.0
        self.sleeps = []

    def monotonic(self):
        return self.t

    def sleep(self, seconds):
        self.sleeps.append(seconds)
        self.t += seconds


class _Port:
    """A serial port that hands out scripted lines; an exception in the script is raised."""

    def __init__(self, script):
        self.script = list(script)
        self.is_open = True
        self.closed = 0

    @property
    def in_waiting(self):
        if self.script and isinstance(self.script[0], Exception):
            raise self.script.pop(0)
        return len(self.script[0]) if self.script else 0

    def readline(self):
        item = self.script.pop(0)
        if isinstance(item, Exception):
            raise item
        return item

    def close(self):
        self.is_open = False
        self.closed += 1


class _Pub:
    """A publisher with a subscriber count under test control, that keeps what it sent."""

    def __init__(self, subscribers):
        self.subscribers = subscribers
        self.sent = []

    def get_subscription_count(self):
        return self.subscribers

    def publish(self, msg):
        self.sent.append(msg)


class _Log:
    def __init__(self):
        self.lines = []

    def info(self, msg, **kwargs):
        self.lines.append(msg)

    warn = error = info


class _Timer:
    """The start timer of the board reads; a reopened port resets it."""

    def __init__(self):
        self.resets = 0

    def reset(self):
        self.resets += 1


def _reader(controller, monkeypatch, port, iterations):
    """Build a controller with only what read_serial_loop touches, run `iterations` times."""
    clock = _Clock()
    monkeypatch.setattr(controller, 'time', clock)
    flags = iter([True] * iterations)
    monkeypatch.setattr(controller, 'rclpy', SimpleNamespace(ok=lambda: next(flags, False)))
    node = controller.ControllerNode.__new__(controller.ControllerNode)
    node.port_name = '/dev/osrbot_base'
    node.baud_rate = 115200
    node.serial = port
    node.serial_lock = threading.Lock()
    node._reconnect_period = 1.0
    node._link = controller.controller_link.LinkStats(clock.t)
    node._unknown_tags = set()
    node.imu_pub, node.odom_pub, node.encoder_pub = _Pub(0), _Pub(0), _Pub(0)
    node._listened = {}
    node._listeners_at = 0.0
    node.published = []
    node._pub_diagnostics = SimpleNamespace(publish=node.published.append)
    node.dispatched = []
    node._dispatch = lambda data, tag: node.dispatched.append(tag)
    node.replies = []
    node._board_reply = node.replies.append
    node._board_firmware = {}
    node._version_known = False
    node._version_tries = 0
    node._board_timer = _Timer()
    node.log = _Log()
    node.get_logger = lambda: node.log
    node.get_clock = lambda: SimpleNamespace(
        now=lambda: controller.Time(nanoseconds=int(clock.t * 1e9))
    )
    return node, clock


def test_the_reader_counts_what_it_reads(controller, monkeypatch):
    port = _Port(
        [
            STATE_LINE,
            STATE_LINE,
            b'm 0.94 0.07 -1.20\n',
            b'FW NEORACER banner\n',  # the board's chatter: ignored, not counted
            b'x 1 2 3\n',  # an unknown tag
            b's 0.1 0.2 0.3\n',  # a known tag cut short
            b's a b c d e f g h i j k l m n o p q\n',  # fields that are not numbers
            b'TRIM: -1.00deg center_pwm=1483us range=-5.0..5.0deg\n',
            STATE_LINE,
        ]
    )
    node, _clock = _reader(controller, monkeypatch, port, iterations=9)
    node.read_serial_loop()
    assert node.dispatched == ['s', 's', 'm', 's']
    assert node.replies == ['TRIM: -1.00deg center_pwm=1483us range=-5.0..5.0deg']
    assert node._link.counts == {
        'frames': 4,
        'parse_failures': 2,
        'unknown_lines': 1,
        'reconnects': 0,
    }
    assert sum('wrong field count' in line for line in node.log.lines) == 1
    assert sum("Unknown serial frame tag 'x'" in line for line in node.log.lines) == 1


def test_the_reader_publishes_the_link_report_once_a_second(controller, monkeypatch):
    port = _Port([STATE_LINE] * 3)
    node, clock = _reader(controller, monkeypatch, port, iterations=5)
    # Nothing waiting after the three lines: the loop sleeps 5 ms a turn.
    node.read_serial_loop()
    assert node.published == []
    clock.t += 1.0
    flags = iter([True])
    monkeypatch.setattr(controller, 'rclpy', SimpleNamespace(ok=lambda: next(flags, False)))
    node.read_serial_loop()
    assert len(node.published) == 1
    (status,) = node.published[0].status
    assert status.name == controller.controller_link.STATUS_NAME
    assert status.hardware_id == '/dev/osrbot_base'
    assert status.level == bytes([controller.controller_link.OK])
    values = {kv.key: kv.value for kv in status.values}
    assert values['frames'] == '3' and values['reconnects'] == '0'
    assert float(values[controller.controller_link.RATE_KEY]) > 0.0


def test_a_read_error_closes_the_port_and_opens_it_again(controller, monkeypatch):
    failed = _Port([STATE_LINE, controller.serial.SerialException('device disconnected')])
    # The board is away for the first reopen attempt, then back; its first
    # line is cut where the stream was joined.
    fresh = _Port([b'0.0 9.81 0.0 0.0 0.0\n', STATE_LINE, STATE_LINE])
    opens = []

    def open_port(name, baud, timeout):
        opens.append((name, baud, timeout))
        if len(opens) == 1:
            raise controller.serial.SerialException('could not open port')
        return fresh

    # The stand-in serial module has no Serial; the car's pyserial does.
    monkeypatch.setattr(controller.serial, 'Serial', open_port, raising=False)
    node, clock = _reader(controller, monkeypatch, failed, iterations=6)
    node.read_serial_loop()
    assert failed.closed == 1 and node.serial is fresh
    assert opens == [('/dev/osrbot_base', 115200, 0.1)] * 2
    assert clock.sleeps == [1.0, 1.0]
    assert node.dispatched == ['s', 's', 's']
    assert node._link.counts == {
        'frames': 3,
        'parse_failures': 0,
        'unknown_lines': 0,
        'reconnects': 1,
    }
    assert any('reconnecting' in line for line in node.log.lines)
    assert any('retrying every 1 s' in line for line in node.log.lines)
    # The reopened port reads the board's firmware version again.
    assert node._board_timer.resets == 1


def test_the_version_reply_goes_to_the_command_not_the_chatter_filter(controller, monkeypatch):
    port = _Port([b'FW NEORACER banner\n', FW_VERSION_REPLY.encode() + b'\n', STATE_LINE])
    node, _clock = _reader(controller, monkeypatch, port, iterations=3)
    node.read_serial_loop()
    assert node.replies == [FW_VERSION_REPLY]
    assert node.dispatched == ['s']
    assert node._link.counts['unknown_lines'] == 0 and node._link.counts['frames'] == 1


def test_the_link_report_carries_the_firmware_version_once_known(controller, monkeypatch):
    node, clock = _reader(controller, monkeypatch, _Port([]), iterations=1)
    clock.t += 1.0
    node.read_serial_loop()
    (status,) = node.published[0].status
    values = {kv.key: kv.value for kv in status.values}
    assert values['firmware'] == '' and values['protocol'] == ''
    node._board_firmware = FW_VERSION_FIELDS
    clock.t += 1.0
    flags = iter([True])
    monkeypatch.setattr(controller, 'rclpy', SimpleNamespace(ok=lambda: next(flags, False)))
    node.read_serial_loop()
    (status,) = node.published[1].status
    values = {kv.key: kv.value for kv in status.values}
    assert values['firmware'] == 'NEORACER_V1.2-20260714-gab06ac4'
    assert values['protocol'] == '1.1' and values['frames'] == '0'


def test_the_report_fails_while_the_port_is_closed(controller, monkeypatch):
    node, clock = _reader(controller, monkeypatch, None, iterations=1)

    def open_port(*args, **kwargs):
        raise OSError('gone')

    monkeypatch.setattr(controller.serial, 'Serial', open_port, raising=False)
    clock.t += 1.5
    node.read_serial_loop()
    (status,) = node.published[0].status
    assert status.level == bytes([controller.controller_link.ERROR])
    assert status.message == 'no frames'


def test_the_writers_skip_a_closed_port(controller, monkeypatch):
    node = controller.ControllerNode.__new__(controller.ControllerNode)
    node.serial = None
    node.serial_lock = threading.Lock()
    node.max_speed_mps, node.max_steering_angle_deg, node.steering_trim_deg = 6.0, 30.0, 0.0
    node._last_motion = -math.inf
    node.get_clock = lambda: SimpleNamespace(now=lambda: 0)
    log = _Log()
    node.get_logger = lambda: log
    node.motor_callback(SimpleNamespace(drive=SimpleNamespace(speed=0.5, steering_angle=0.0)))
    node._board_cmd_lock = threading.Lock()
    node._board_waiting = None
    node._BOARD_REPLY_TIMEOUT = 0.01
    assert node._board_command('trim get\n', ('TRIM:',)) is None
    assert log.lines == []


class _ParamNode:
    """declare_parameter() and get_logger() for the parameter guards, under test control."""

    def __init__(self, value):
        self.value = value
        self.log = _Log()

    def declare_parameter(self, name, default, descriptor=None):
        return SimpleNamespace(value=self.value)

    def get_logger(self):
        return self.log


@pytest.mark.parametrize('bad', [0.0, -1.0, math.nan, math.inf])
def test_a_reopen_wait_that_is_not_a_finite_number_above_zero_uses_the_default(controller, bad):
    # 0 would spin the open attempts; time.sleep() raises on a negative
    # value or NaN, which would end the reader thread.
    node = _ParamNode(bad)
    assert controller.declare_positive_param(node, 'reconnect_period_sec', 1.0) == 1.0
    assert node.log.lines == [
        f'reconnect_period_sec must be a finite number above 0, got {bad:g}; using 1'
    ]


def test_a_good_reopen_wait_is_kept_without_an_error(controller):
    node = _ParamNode(0.5)
    assert controller.declare_positive_param(node, 'reconnect_period_sec', 1.0) == 0.5
    assert node.log.lines == []


def test_the_drive_scales_are_read_through_the_guard():
    # A NaN max_speed_mps would send `v nan` to the board for every command.
    source = (ROOT / 'neoracer_ros2_driver' / 'controller.py').read_text()
    for name, default in (('max_speed_mps', '6.0'), ('max_steering_angle_deg', '30.0')):
        assert f"declare_positive_param(self, '{name}', {default})" in source


@pytest.mark.parametrize('bad', [math.nan, math.inf, -math.inf])
def test_a_steering_trim_that_is_not_finite_uses_the_default(controller, bad):
    # A NaN trim would send `v 0.000 nan` to the board for every command.
    node = _ParamNode(bad)
    assert controller.declare_finite_param(node, 'steering_trim_deg', 0.0) == 0.0
    assert node.log.lines == [f'steering_trim_deg must be a finite number, got {bad:g}; using 0']


@pytest.mark.parametrize('value', [-2.5, 0.0, 4.0, 3])
def test_a_finite_steering_trim_is_kept_without_an_error(controller, value):
    node = _ParamNode(value)
    trim = controller.declare_finite_param(node, 'steering_trim_deg', 0.0)
    assert trim == value and isinstance(trim, float)
    assert node.log.lines == []


def test_the_steering_trim_is_read_through_the_finite_guard():
    source = (ROOT / 'neoracer_ros2_driver' / 'controller.py').read_text()
    assert "declare_finite_param(self, 'steering_trim_deg', 0.0)" in source


def test_an_integer_value_is_read_as_a_number(controller):
    # A YAML `reconnect_period_sec: 2` arrives as an int; a strictly typed
    # double parameter would stop the node at start, before any guard ran.
    node = _ParamNode(2)
    value = controller.declare_positive_param(node, 'reconnect_period_sec', 1.0)
    assert value == 2.0 and isinstance(value, float)
    assert node.log.lines == []


@pytest.mark.parametrize('bad', [True, 'abc', '0.5'])
def test_a_bool_or_a_string_is_not_a_number(controller, bad):
    # float(True) is 1.0, so a YAML `max_speed_forward: true` would read as
    # full scale; a quoted number is a string.
    node = _ParamNode(bad)
    assert controller.declare_float_param(node, 'max_speed_forward', 0.17) == 0.17
    assert node.log.lines == [
        f"parameter 'max_speed_forward' must be a number, got {bad!r}; using the default 0.17"
    ]


@pytest.mark.parametrize('value', [1, 0.5])
def test_an_int_or_a_float_is_kept_without_an_error(controller, value):
    node = _ParamNode(value)
    result = controller.declare_float_param(node, 'max_speed_forward', 0.17)
    assert result == value and isinstance(result, float)
    assert node.log.lines == []


def test_the_positive_guard_falls_back_once_on_a_bool(controller):
    # The float guard replaces the bool by the default, and the positive
    # guard reads the default, so one error line names the value.
    node = _ParamNode(True)
    assert controller.declare_positive_param(node, 'max_speed_forward', 0.17) == 0.17
    assert node.log.lines == [
        "parameter 'max_speed_forward' must be a number, got True; using the default 0.17"
    ]


def test_the_reopen_wait_is_under_the_watchdogs_freshness_window():
    # The watchdog restarts the controller when /imu/fused is stale past its
    # freshness window; the reopen must land first (plan D8).
    yaml_cfg = yaml.safe_load((ROOT / 'config' / 'controller.yaml').read_text())
    wait = yaml_cfg['controller_node']['ros__parameters']['reconnect_period_sec']
    source = (ROOT / 'neoracer_ros2_driver' / 'controller.py').read_text()
    default = re.search(
        r"declare_positive_param\(self, 'reconnect_period_sec', ([0-9.]+)\)", source
    )
    assert default and float(default.group(1)) == wait == 1.0
    watchdog = load_script('watchdog')
    assert wait < watchdog.NODES['controller']['freshness_sec'] == 2.0


# ---- The subscriber gate ----
#
# Upstream's TestSubscriberGate over pit_node's gate, on the controller's, and
# what the NeoRacer's gate holds: /imu/fused, /odom and /encoder/speed only,
# never the transform.


def _gate(controller, pubs):
    """Return the controller's subscriber gate over plain publishers."""
    node = controller.ControllerNode

    class _Gate:
        _refresh_listeners = node._refresh_listeners
        _wanted = node._wanted

        def __init__(self):
            self._listened = {}
            self._listeners_at = 0.0

        def _gated_publishers(self):
            return pubs

    return _Gate()


def _frame_node(controller):
    """Return a controller with only what pub_imu, pub_odom and pub_encoder touch."""
    node = controller.ControllerNode.__new__(controller.ControllerNode)
    node.imu_pub, node.odom_pub, node.encoder_pub = _Pub(0), _Pub(0), _Pub(0)
    transforms = []
    node.tf_broadcaster = SimpleNamespace(sent=transforms, sendTransform=transforms.append)
    node.imu_frame, node.odom_frame, node.base_frame = 'imu_link', 'odom', 'base_link'
    node._orientation_valid = True
    node._ag_order = list(cl.IDENTITY_AXIS_ORDER)
    node._ag_sign = list(cl.IDENTITY_AXIS_SIGN)
    node._listened = {}
    node.get_clock = lambda: SimpleNamespace(
        now=lambda: controller.Time(nanoseconds=1_000_000_000)
    )
    return node


def _state():
    """Return the parsed STATE_LINE: the car level and still, moving at 0.5 m/s."""
    data, tag = cl.parse_serial_data(STATE_LINE.decode().strip())
    assert tag == 's'
    return data


class TestSubscriberGate:
    def test_publishes_until_the_first_count(self, controller):
        pub = _Pub(0)
        assert _gate(controller, [pub])._wanted(pub)

    def test_topic_with_no_subscriber_is_skipped(self, controller, monkeypatch):
        listened, idle = _Pub(1), _Pub(0)
        gate = _gate(controller, [listened, idle])
        monkeypatch.setattr(controller, 'time', SimpleNamespace(monotonic=lambda: 100.0))
        gate._refresh_listeners()
        assert gate._wanted(listened) and not gate._wanted(idle)
        assert not gate._wanted(None)

    def test_new_subscriber_is_seen_at_the_next_refresh(self, controller, monkeypatch):
        pub = _Pub(0)
        gate = _gate(controller, [pub])
        clock = [100.0]
        monkeypatch.setattr(controller, 'time', SimpleNamespace(monotonic=lambda: clock[0]))
        gate._refresh_listeners()
        pub.subscribers = 1
        clock[0] = 100.5
        gate._refresh_listeners()
        assert not gate._wanted(pub)
        clock[0] = 101.0
        gate._refresh_listeners()
        assert gate._wanted(pub)

    def test_only_the_three_200_hz_topics_are_gated(self, controller):
        # racecar status reads these three rates from the link report and
        # counts every other topic over its 5 s window, where a gated start
        # would read short. No other publisher consults the gate.
        node = _frame_node(controller)
        assert node._gated_publishers() == [node.imu_pub, node.odom_pub, node.encoder_pub]
        source = (ROOT / 'neoracer_ros2_driver' / 'controller.py').read_text()
        consulted = sorted(set(re.findall(r'self\._wanted\(self\.(\w+)\)', source)))
        assert consulted == ['encoder_pub', 'imu_pub', 'odom_pub']

    def test_a_frame_skips_the_unread_topics_and_sends_the_transform(self, controller):
        node = _frame_node(controller)
        node._listened = {id(p): False for p in node._gated_publishers()}
        data = _state()
        imu = node.pub_imu(data)
        node.pub_odom(data)
        node.pub_encoder(data)
        assert node.imu_pub.sent == node.odom_pub.sent == node.encoder_pub.sent == []
        # Built either way: pub_odom_integrated takes its stamp and gyro.
        assert imu.header.frame_id == 'imu_link' and imu.linear_acceleration.z == 9.81
        assert len(node.tf_broadcaster.sent) == 1

    def test_a_frame_reaches_every_subscribed_topic(self, controller):
        node = _frame_node(controller)
        node._listened = {id(p): True for p in node._gated_publishers()}
        data = _state()
        node.pub_imu(data)
        node.pub_odom(data)
        node.pub_encoder(data)
        assert [len(p.sent) for p in node._gated_publishers()] == [1, 1, 1]
        (odom,), (tf,) = node.odom_pub.sent, node.tf_broadcaster.sent
        assert (odom.header.stamp.sec, odom.header.stamp.nanosec) == (1, 0)
        assert (tf.header.stamp.sec, tf.header.stamp.nanosec) == (1, 0)
        assert odom.twist.twist.linear.x == node.encoder_pub.sent[0].data == 0.5


def test_the_reader_refreshes_the_listeners_and_reports_the_link_either_way(
    controller, monkeypatch
):
    port = _Port([STATE_LINE] * 2)
    node, clock = _reader(controller, monkeypatch, port, iterations=3)
    node.encoder_pub.subscribers = 1
    node.read_serial_loop()
    assert [node._wanted(p) for p in node._gated_publishers()] == [False, False, True]
    node.imu_pub.subscribers = 1
    clock.t += 1.0
    flags = iter([True])
    monkeypatch.setattr(controller, 'rclpy', SimpleNamespace(ok=lambda: next(flags, False)))
    node.read_serial_loop()
    assert [node._wanted(p) for p in node._gated_publishers()] == [True, False, True]
    # The link report is no gated publisher: it went out with /odom unread.
    assert len(node.published) == 1
