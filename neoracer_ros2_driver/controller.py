#!/usr/bin/env python3

"""
ESP32 serial bridge for the Seeed OSRbot board on the Neoracer.

A single node that owns the USB-serial link to the ESP32, which carries the
IMU, wheel odometry, FlySky RC receiver, and the motor/steering ESC. It:

- subscribes to ``/motor`` (ackermann_msgs/AckermannDriveStamped, normalized
  [-1, 1]) from the throttle node and writes the firmware drive command
  ``v <speed_mps> <steer_deg>``,
- publishes ``/imu/fused`` (sensor_msgs/Imu), ``/odom`` (nav_msgs/Odometry),
  ``/mag`` (sensor_msgs/MagneticField), and ``/battery/state``
  (sensor_msgs/BatteryState, the racecar_neo name) parsed from the board,
- publishes ``/joy`` (sensor_msgs/Joy) synthesized from the FlySky RC channels,
  so the same software pipeline (gamepad -> mux -> throttle) and the student
  controller API both work without a USB gamepad, and
- republishes ``/encoder/speed``, ``/battery/voltage`` (std_msgs/Float32) and
  ``/rc/channels`` (std_msgs/Float32MultiArray), the scalar sensor topics
  ``rc.physics`` reads on the racecar_neo platform, and ``/rc/link``
  (std_msgs/Bool), whether the transmitter is present, and
- publishes ``/odom/integrated`` (nav_msgs/Odometry) and TF odom -> base_link
  from each ``s`` frame, either the ESP32's own pose or odometry.py's
  integration of the speed and gyro yaw rate (``odometry.source``, odom.yaml),
  and
- counts the serial link (controller_link.py) and publishes the report on
  ``/diagnostics`` (diagnostic_msgs/DiagnosticArray) once a second.

``/imu/fused``, ``/odom`` and ``/encoder/speed`` are published only while each
has a subscriber, read once a second (LISTENER_REFRESH_SEC); every other topic
and the transform are never gated.

The exact FlySky channel order depends on the transmitter mixer and is exposed
entirely as ROS parameters (see config/controller.yaml) for on-car tuning.

Dependencies: pyserial (``serial``), controller_lib, controller_link, odometry.
"""

from collections.abc import Sequence
import math
from typing import Any

# ===== IMPORT ROS2 CORE ======
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rcl_interfaces.msg import ParameterDescriptor, ParameterType

# ===== IMPORT ROS2 MESSAGE TYPES =====
from sensor_msgs.msg import BatteryState, Imu, Joy, MagneticField
from std_msgs.msg import Bool, Float32, Float32MultiArray, String
from nav_msgs.msg import Odometry
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from ackermann_msgs.msg import AckermannDriveStamped

# ===== IMPORT OTHER DEPENDENCIES ======
import serial
import sys
import threading
import time
from . import controller_lib
from . import controller_link
from .odometry import OdomIntegrator, OdomState, yaw_quaternion
from .params import (
    declare_finite_param,
    declare_float_param,
    declare_params,
    declare_positive_param,
)
from .qos import LATCHED
from .spin import run_node

_INT_ARRAY = ParameterDescriptor(type=ParameterType.PARAMETER_INTEGER_ARRAY)

# Where /odom/integrated takes its pose from (odometry.source).
ODOM_SOURCES = ('firmware', 'integrated')
# Odometry: logged when the gyro bias estimate moves by more than this.
ODOM_BIAS_LOG_STEP = math.radians(0.05)
# The three 200 Hz topics, /imu/fused, /odom and /encoder/speed, are not
# published while they have no subscriber, which is most of the per-frame
# work. Subscriber counts are read this often, so a new subscriber gets data
# within this time. Every other topic, the transform, /battery/state and
# /diagnostics are never gated: racecar status counts the other topics over a
# 5 s window, where a gated start would read short, and takes the three gated
# topics' rate from the link report.
LISTENER_REFRESH_SEC = 1.0


def build_battery_state(volts: float, v_min: float, v_max: float) -> BatteryState:
    """
    Build a BatteryState from one pack voltage reading.

    The OSRbot base has no current shunt, so current is NaN (ROS counts
    discharge as negative; nothing here has a sign to give). percentage is the
    3S charge fraction between v_min and v_max, which the dashboard shows. The
    frame arrives at about 0.5 Hz, so there is nothing to average.
    """
    msg = BatteryState()
    msg.voltage = float(volts)
    msg.current = math.nan
    msg.charge = msg.capacity = msg.design_capacity = math.nan
    msg.temperature = math.nan
    msg.percentage = controller_lib.battery_fraction(volts, v_min, v_max)
    msg.present = True
    msg.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LIPO
    msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
    return msg


def build_integrated_odom(
    state: OdomState, odom_frame: str, base_frame: str
) -> tuple[TransformStamped, Odometry]:
    """Return the odom -> base_link transform and its Odometry message for a pose."""
    assert state.t is not None
    stamp = Time(nanoseconds=round(state.t * 1e9)).to_msg()
    qx, qy, qz, qw = yaw_quaternion(state.theta)

    tf = TransformStamped()
    tf.header.stamp = stamp
    tf.header.frame_id = odom_frame
    tf.child_frame_id = base_frame
    tf.transform.translation.x = state.x
    tf.transform.translation.y = state.y
    tf.transform.rotation.x, tf.transform.rotation.y = qx, qy
    tf.transform.rotation.z, tf.transform.rotation.w = qz, qw

    odom = Odometry()
    odom.header.stamp = stamp
    odom.header.frame_id = odom_frame
    odom.child_frame_id = base_frame
    odom.pose.pose.position.x = state.x
    odom.pose.pose.position.y = state.y
    odom.pose.pose.orientation.x, odom.pose.pose.orientation.y = qx, qy
    odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = qz, qw
    odom.twist.twist.linear.x = state.v
    odom.twist.twist.angular.z = state.omega
    return tf, odom


# Parameters and their defaults; values come from the launch YAML. The doubles
# the guards check (reconnect_period_sec, max_speed_mps, max_steering_angle_deg,
# steering_trim_deg, the odometry.* scales and times) and the parameters that
# carry a descriptor (the imu.* remaps, aux_button_channels and
# aux_button_indices, board.steering_trim_deg) are declared where they are read.
DEFAULTS: dict[str, Any] = {
    # Serial link. /dev/osrbot_base is a stable udev symlink to the ESP32.
    # Baud is irrelevant for the native USB-CDC port but kept for clarity.
    'port_name': '/dev/osrbot_base',
    'baud_rate': 115200,
    # Frames.
    'imu_frame': 'imu_link',
    'odom_frame': 'odom',
    'base_frame': 'base_link',
    # Broadcast odom -> base_link alongside /odom. SLAM and Nav2 need the
    # transform, and this node is the single odometry source (the vendor
    # chassis node broadcast it the same way).
    'publish_tf': True,
    # /mag feeds rc.physics.get_magnetic_field(); off only on a car whose
    # firmware does not emit the `m` frame.
    'publish_mag': True,
    'publish_joy': True,
    # Integrated odometry (odometry.py, config/odom.yaml). TF on by default:
    # slam_toolbox and AMCL read odom -> base_link from here.
    'odometry.enable': True,
    'odometry.source': 'firmware',
    'odometry.publish_tf': True,
    'odometry.topic': '/odom/integrated',
    'odometry.yaw_rate_axis': 2,
    # FlySky RC -> Joy mapping (all tunable on-hardware; see config/controller.yaml).
    'rc_min': 240,
    'rc_center': 1023,
    'rc_max': 1807,
    'rc_deadband': 0.05,
    'rc_failsafe_below': 0,
    'joy_num_axes': 6,
    'joy_num_buttons': 11,
    'joy_trigger_axes': [2, 5],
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
    'aux_button_thresh': 0.5,
}


class ControllerNode(Node):
    """ROS2 node bridging the ESP32 serial firmware to the ROS graph."""

    def __init__(self):
        super().__init__('controller_node')

        # ===== DECLARE PARAMETERS =====
        declare_params(self, DEFAULTS)
        # Serial link.
        self.port_name = self.get_parameter('port_name').value
        self.baud_rate = self.get_parameter('baud_rate').value
        # After a read error the reader closes the port, waits this long and
        # opens it again. The wait is under the watchdog's 2.0 s freshness
        # window for /imu/fused (scripts/watchdog.py), so the port is back
        # before the watchdog restarts the whole node. Upstream waits 2.0 s.
        # 0 would spin the open attempts and a negative value would end the
        # reader thread, so the value must be a finite number above 0.
        self._reconnect_period = declare_positive_param(self, 'reconnect_period_sec', 1.0)

        # Drive command mapping (normalized /motor -> firmware m/s + degrees).
        self.max_speed_mps = declare_positive_param(self, 'max_speed_mps', 6.0)
        self.max_steering_angle_deg = declare_positive_param(self, 'max_steering_angle_deg', 30.0)
        # The trim is added to every steering command, so it must be a finite
        # number; the car's trim lives in the firmware and this stays 0.
        self.steering_trim_deg = declare_finite_param(self, 'steering_trim_deg', 0.0)

        # Frames.
        self.imu_frame = self.get_parameter('imu_frame').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.publish_tf = self.get_parameter('publish_tf').value

        # IMU axes: /imu/fused and /mag are REP-103 body axes (x forward, y
        # left, z up). out[i] = sign[i] * in[order[i]] on the firmware's
        # values; identity on the NeoRacer, see config/controller.yaml.
        self._ag_order, self._ag_sign = self._declare_axis_remap('imu.accel_gyro_axis')
        self._mag_order, self._mag_sign = self._declare_axis_remap('imu.mag_axis')
        # The firmware fuses its orientation in the board's own axes, so a
        # remap that moves them leaves that orientation in the wrong frame.
        self._orientation_valid = controller_lib.is_identity_remap(self._ag_order, self._ag_sign)
        if not self._orientation_valid:
            self.get_logger().warn(
                'imu.accel_gyro_axis remap is not the identity; /imu/fused marks the '
                "firmware's orientation unknown (orientation_covariance[0] = -1)"
            )

        self.publish_mag = self.get_parameter('publish_mag').value
        self.publish_joy = self.get_parameter('publish_joy').value

        # FlySky RC -> Joy mapping (all tunable on-hardware; see config/controller.yaml).
        self._joy_cfg = self._declare_joy_params()

        # ===== INITIALIZE SERIAL PORT =====
        self.serial: serial.Serial | None = None
        self.serial_lock = threading.Lock()
        problem = self._open_serial()
        if problem:
            self.get_logger().fatal(
                f"[ERROR] Could not connect to device '{self.port_name}': {problem}"
            )
            rclpy.shutdown()
            return

        # ===== SET UP SUBSCRIBERS =====
        # /motor is the throttle node output (normalized, BEST_EFFORT).
        self.motor_sub = self.create_subscription(
            AckermannDriveStamped, '/motor', self.motor_callback, qos_profile_sensor_data
        )

        # ===== SET UP PUBLISHERS =====
        # /imu/fused and /odom are RELIABLE. A reliable publisher satisfies
        # RELIABLE subscribers and every BEST_EFFORT subscriber (student
        # library, dashboard, rviz). The vendor EKF, which subscribed
        # reliable, left the driver with plan D1.
        self.imu_pub = self.create_publisher(Imu, '/imu/fused', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None
        # /battery/state is the racecar_neo name, which library v0.9.0-neobotics
        # and the battery guard read.
        self.battery_state_pub = self.create_publisher(BatteryState, '/battery/state', 10)
        # The scalar racecar_neo sensor topics. They carry no information
        # /battery/state, /odom, and /joy do not already hold; they exist so the
        # same names work on both platforms. rc.physics reads /encoder/speed and /rc/channels, and
        # `racecar status` reads /battery/voltage.
        # /battery/current has no counterpart: the OSRbot base has no current
        # shunt, so nothing publishes it and rc.physics raises there.
        self.voltage_pub = self.create_publisher(
            Float32, '/battery/voltage', qos_profile_sensor_data
        )
        self.encoder_pub = self.create_publisher(
            Float32, '/encoder/speed', qos_profile_sensor_data
        )
        self.rc_pub = self.create_publisher(
            Float32MultiArray, '/rc/channels', qos_profile_sensor_data
        )
        # Link state from the raw SBUS counts; see controller_lib.rc_link_up.
        self.rc_link_pub = self.create_publisher(Bool, '/rc/link', qos_profile_sensor_data)
        self._unknown_tags = set()
        # The link report (controller_link.py), RELIABLE like the inference
        # node's diagnostics. Touched only by the reader thread, which also
        # publishes it.
        self._link = controller_link.LinkStats(time.monotonic())
        self._pub_diagnostics = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        # /joy is RELIABLE so the student controller API (a RELIABLE subscriber)
        # connects; BEST_EFFORT pipeline subscribers accept a reliable publisher.
        self.joy_pub = self.create_publisher(Joy, '/joy', 10) if self.publish_joy else None
        self.mag_pub = (
            self.create_publisher(MagneticField, '/mag', qos_profile_sensor_data)
            if self.publish_mag
            else None
        )
        self._setup_odometry()
        # Which gated publisher had a subscriber at the last count
        # (_refresh_listeners). The reader thread alone reads and writes it.
        self._listened: dict[int, bool] = {}
        self._listeners_at = 0.0
        self._setup_board_trim()
        self._setup_board_version()

        # ===== STATE + SERIAL READ THREAD =====
        self.last_cmd_time = self.get_clock().now()
        self.read_thread = threading.Thread(target=self.read_serial_loop, daemon=True)
        self.read_thread.start()

        self.get_logger().info('[DEBUG] Controller node initialized; entering main loop')

    def _declare_axis_remap(self, prefix):
        """Declare <prefix>_order and <prefix>_sign; return them, or the identity if invalid."""
        dynamic = ParameterDescriptor(dynamic_typing=True)
        order = self.declare_parameter(
            f'{prefix}_order', list(controller_lib.IDENTITY_AXIS_ORDER), dynamic
        ).value
        sign = self.declare_parameter(
            f'{prefix}_sign', list(controller_lib.IDENTITY_AXIS_SIGN), dynamic
        ).value
        problem = controller_lib.axis_remap_problem(order, sign)
        if problem:
            self.get_logger().error(f'{prefix}: {problem}; using the identity')
            return list(controller_lib.IDENTITY_AXIS_ORDER), list(
                controller_lib.IDENTITY_AXIS_SIGN
            )
        return [int(i) for i in order], [float(s) for s in sign]

    def _setup_odometry(self) -> None:
        """
        Declare the odometry.* parameters (config/odom.yaml) and set up /odom/integrated.

        A bad value is logged and replaced by its default rather than stopping
        the node, because this node also carries the drive commands. A wrong
        type, for example 2.0 for the axis, still stops the node at startup.
        """
        enable = bool(self.get_parameter('odometry.enable').value)
        source = str(self.get_parameter('odometry.source').value)
        publish_tf = bool(self.get_parameter('odometry.publish_tf').value)
        topic = str(self.get_parameter('odometry.topic').value)
        axis = self.get_parameter('odometry.yaw_rate_axis').value
        yaw_rate_sign = declare_float_param(self, 'odometry.yaw_rate_sign', 1.0)
        speed_scale = declare_float_param(self, 'odometry.speed_scale', 1.0)
        yaw_rate_scale = declare_float_param(self, 'odometry.yaw_rate_scale', 1.0)
        rate_hz = declare_float_param(self, 'odometry.publish_rate_hz', 50.0)
        stale_sec = declare_float_param(self, 'odometry.stale_input_sec', 0.25)
        zero_hold_sec = declare_float_param(self, 'odometry.zero_hold_sec', 1.0)
        zero_max_rate_dps = declare_float_param(self, 'odometry.zero_max_rate_dps', 2.0)
        bias_tau_sec = declare_float_param(self, 'odometry.bias_tau_sec', 30.0)
        turn_gain = declare_float_param(self, 'odometry.turn_gain', 0.0)
        wheelbase_m = declare_float_param(self, 'odometry.wheelbase_m', 0.28764)
        max_steer_deg = declare_float_param(self, 'odometry.max_steer_deg', 30.0)

        self._odometry: OdomIntegrator | None = None
        self._pub_odom_integrated = None
        self._odom_tf = None
        self._odom_frames_warned = False
        if not enable:
            return
        if source not in ODOM_SOURCES:
            self.get_logger().error(
                f'odometry.source must be one of {ODOM_SOURCES}, got {source!r}; using firmware'
            )
            source = 'firmware'
        if axis not in (0, 1, 2):
            self.get_logger().error(
                f'odometry.yaw_rate_axis must be 0, 1 or 2, got {axis}; using 2'
            )
            axis = 2
        if rate_hz <= 0.0:
            self.get_logger().error('odometry.publish_rate_hz must be positive; using 50')
            rate_hz = 50.0
        if stale_sec <= 0.0:
            self.get_logger().error('odometry.stale_input_sec must be positive; using 0.25')
            stale_sec = 0.25
        if bias_tau_sec <= 0.0:
            self.get_logger().error('odometry.bias_tau_sec must be positive; using 30')
            bias_tau_sec = 30.0
        if zero_hold_sec < 0.0:
            self.get_logger().error('odometry.zero_hold_sec must not be negative; using 1')
            zero_hold_sec = 1.0
        self._yaw_axis = int(axis)
        self._yaw_gain = yaw_rate_sign * yaw_rate_scale
        self._speed_scale = speed_scale
        if source == 'integrated':
            self._odometry = OdomIntegrator(
                zero_hold_sec=zero_hold_sec,
                zero_max_rate=math.radians(zero_max_rate_dps),
                bias_tau_sec=bias_tau_sec,
                stale_sec=stale_sec,
                turn_gain=turn_gain,
                wheelbase=wheelbase_m,
                max_steer=math.radians(max_steer_deg),
            )
        # Published from the serial reader thread, not a timer, on a running
        # deadline at publish_rate_hz.
        self._odom_period = 1.0 / rate_hz
        self._odom_next_pub: float | None = None
        self._odom_gaps_logged = 0
        self._odom_rejected_logged = 0
        self._odom_bias_logged = 0.0
        self._pub_odom_integrated = self.create_publisher(Odometry, topic, qos_profile_sensor_data)
        if publish_tf:
            self._odom_tf = TransformBroadcaster(self)
            if self.tf_broadcaster is not None:
                # One writer for odom -> base_link: the firmware /odom TF steps aside.
                self.get_logger().warn(
                    'publish_tf and odometry.publish_tf are both on; '
                    f'odom -> base_link comes from {topic} only'
                )
                self.tf_broadcaster = None
        self.get_logger().info(
            f"{topic} from the {source} pose; TF odom -> base_link {'on' if publish_tf else 'off'}"
        )

    def _declare_joy_params(self):
        """Read the FlySky->Joy mapping parameters (DEFAULTS) and return them as a dict."""
        p = self.get_parameter
        cfg = {
            'rc_min': p('rc_min').value,
            'rc_center': p('rc_center').value,
            'rc_max': p('rc_max').value,
            'rc_deadband': p('rc_deadband').value,
            'rc_failsafe_below': p('rc_failsafe_below').value,
            'num_axes': p('joy_num_axes').value,
            'num_buttons': p('joy_num_buttons').value,
            'trigger_axes': list(p('joy_trigger_axes').value),
            'throttle_axis': p('throttle_axis').value,
            'throttle_channel': p('throttle_channel').value,
            'throttle_sign': p('throttle_sign').value,
            'steering_axis': p('steering_axis').value,
            'steering_channel': p('steering_channel').value,
            'steering_sign': p('steering_sign').value,
            'mode_channel': p('mode_channel').value,
            'mode_mid_thresh': p('mode_mid_thresh').value,
            'mode_high_thresh': p('mode_high_thresh').value,
            'mode_idle_button': p('mode_idle_button').value,
            'mode_manual_button': p('mode_manual_button').value,
            'mode_autonomy_button': p('mode_autonomy_button').value,
            # An empty list fixes no type, so these two carry a descriptor.
            'aux_button_channels': list(
                self.declare_parameter('aux_button_channels', [], _INT_ARRAY).value or []
            ),
            'aux_button_indices': list(
                self.declare_parameter('aux_button_indices', [], _INT_ARRAY).value or []
            ),
            'aux_button_thresh': p('aux_button_thresh').value,
        }
        return cfg

    # Firmware lines that are expected but carry nothing we publish: admin
    # chatter (FW/DIAG/LINK banners, link acks). The reply to `fw version`
    # starts with FW too, but the reader hands every board reply to
    # _board_reply before this filter sees it (controller_lib.is_board_reply).
    _IGNORED_EXACT = frozenset({'link', 'OK', 'ERROR'})
    _IGNORED_PREFIXES = ('FW', 'DIAG', 'LINK')

    # 3S LiPo bounds for the reported charge fraction.
    _BATTERY_V_MIN = controller_lib.BATTERY_3S_V_MIN
    _BATTERY_V_MAX = controller_lib.BATTERY_3S_V_MAX

    def read_serial_loop(self):
        """
        Read incoming serial lines and fan them out to the sensor topics.

        The loop also counts the link (controller_link.py), publishes the
        report once a second and reads the gated topics' subscriber counts
        as often (_refresh_listeners). On a read error it closes the port, counts a
        reconnect, waits reconnect_period_sec and opens the port again, so a
        board that is unplugged and plugged back comes back without a restart,
        and the reopened port reads the board's firmware version again.
        The board stops the motor 0.5 s after the last `v` line it received,
        so a read error while driving reads as a stop, and the reopen as a
        restart under the live /motor stream: the first /motor message after
        the port is open drives the car again.
        """
        while rclpy.ok():
            self._report_link()
            self._refresh_listeners()
            if self.serial is None or not self.serial.is_open:
                time.sleep(self._reconnect_period)
                problem = self._open_serial()
                if problem:
                    self.get_logger().warn(
                        f'Could not open {self.port_name}: {problem}; '
                        f'retrying every {self._reconnect_period:g} s',
                        throttle_duration_sec=10.0,
                    )
                else:
                    # The reopened port may face another board or a new firmware.
                    self._read_board_version_again()
                continue
            try:
                if self.serial.in_waiting == 0:
                    time.sleep(0.005)  # ~200 Hz idle poll
                    continue
                line = self.serial.readline().decode('utf-8').strip()
            except (serial.SerialException, OSError) as exc:
                self.get_logger().warn(f'Serial read failed: {exc}; reconnecting')
                self._close_serial()
                self._link.reconnect()
                continue
            except UnicodeDecodeError as e:
                self.get_logger().warn(f'Could not decode message: {e}')
                continue
            if not line:
                continue
            if controller_lib.is_board_reply(line):
                self._board_reply(line)
                continue
            try:
                data, tag = controller_lib.parse_serial_data(line)
            except (ValueError, IndexError) as e:
                self._link.parse_failure()
                self.get_logger().warn(f'Unable to parse message: [{line}], reason: {e}')
                continue
            if tag is None:
                self._note_unknown_line(line)
            else:
                self._link.frame(time.monotonic(), tag)
                self._dispatch(data, tag)

    def _open_serial(self):
        """Open the board's port; return '' when it is open, else why it is not."""
        try:
            port = serial.Serial(self.port_name, self.baud_rate, timeout=0.1)
            # The stream is joined mid-line, so the first line is cut short:
            # drop it rather than count it as an unknown line.
            port.readline()
        except (serial.SerialException, OSError) as exc:
            return str(exc) or exc.__class__.__name__
        with self.serial_lock:
            self.serial = port
        self.get_logger().info(f'[DEBUG] Connected to: {self.port_name}')
        return ''

    def _close_serial(self):
        """Close the board's port; the reader opens it again after reconnect_period_sec."""
        with self.serial_lock:
            port, self.serial = self.serial, None
        if port is None:
            return
        try:
            port.close()
        except (serial.SerialException, OSError):
            pass

    def _gated_publishers(self) -> list[Any]:
        # The three 200 Hz topics only. racecar status reads their rate from
        # the link report; it counts every other topic over a 5 s window,
        # where a gated start would read short.
        return [self.imu_pub, self.odom_pub, self.encoder_pub]

    def _refresh_listeners(self) -> None:
        """Read each gated topic's subscriber count once a LISTENER_REFRESH_SEC."""
        now = time.monotonic()
        if now - self._listeners_at < LISTENER_REFRESH_SEC:
            return
        self._listeners_at = now
        self._listened = {id(p): p.get_subscription_count() > 0 for p in self._gated_publishers()}

    def _wanted(self, pub: Any) -> bool:
        """Return True when `pub` has a subscriber, or before the first count."""
        return pub is not None and self._listened.get(id(pub), True)

    def _report_link(self):
        """Publish the link statistics and the board's firmware version once a second."""
        now = time.monotonic()
        if not self._link.due(now):
            return
        report = self._link.report(now)
        status = DiagnosticStatus()
        status.level = bytes([report['level']])
        status.name = controller_link.STATUS_NAME
        status.message = report['message']
        status.hardware_id = str(self.port_name)
        # The board's firmware version rides with the counters. The executor
        # replaces the dict whole when the board answers, so this thread reads
        # one answer or the other, never a half.
        values = {
            **report['values'],
            'firmware': self._board_firmware.get('ProjectVer', ''),
            'protocol': self._board_firmware.get('Proto', ''),
        }
        status.values = [KeyValue(key=k, value=v) for k, v in values.items()]
        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.status = [status]
        self._pub_diagnostics.publish(msg)

    def _note_unknown_line(self, line):
        """
        Count a line the parser did not take, and warn once per unknown frame tag.

        A firmware protocol change stays visible in the log instead of being
        silently binned (the V1.1 's' frame went unnoticed exactly this way).
        """
        tag = line.split(None, 1)[0]
        if tag in self._IGNORED_EXACT or tag.startswith(self._IGNORED_PREFIXES):
            return
        if tag in controller_lib.FRAME_TAGS:
            # A known tag with the wrong field count: a line cut short.
            self._link.parse_failure()
            self.get_logger().warn(
                f'Unable to parse message: [{line}], reason: wrong field count',
                throttle_duration_sec=10.0,
            )
            return
        self._link.unknown_line()
        if tag not in self._unknown_tags:
            self._unknown_tags.add(tag)
            self.get_logger().warn(
                f"Unknown serial frame tag '{tag}' (first line: [{line}]); "
                "firmware protocol may be newer than this driver"
            )

    def _dispatch(self, data, tag):
        """Route a parsed serial record to the matching publisher."""
        if data is None:
            return
        if tag == 's':
            # V1.1 firmware state frame carries both sensor sets.
            imu = self.pub_imu(data)
            self.pub_odom(data)
            self.pub_encoder(data)
            self.pub_odom_integrated(data, imu)
        elif tag == 'i':
            self.pub_imu(data)
        elif tag == 'o':
            self.pub_odom(data)
            self.pub_encoder(data)
            self._note_split_frames()
        elif tag == 'r':
            if self.joy_pub is not None:
                self.pub_joy(data)
            self.pub_rc(data)
            self.pub_rc_link(data)
        elif tag == 'm' and self.mag_pub is not None:
            self.pub_mag(data)
        elif tag == 'b':
            self.pub_battery(data)

    def pub_battery(self, data):
        """Publish the pack voltage from the firmware's battery frame on every battery topic."""
        msg = build_battery_state(data['voltage'], self._BATTERY_V_MIN, self._BATTERY_V_MAX)
        msg.header.stamp = self.get_clock().now().to_msg()
        self.battery_state_pub.publish(msg)
        self.voltage_pub.publish(Float32(data=msg.voltage))

    def pub_encoder(self, data):
        """Publish the forward speed (m/s) from a parsed record while /encoder/speed is read."""
        # Signed body-frame x velocity, so reverse reads negative. The OSRbot
        # firmware integrates this from the same wheel encoder the Teensy
        # reports on the reference platform.
        if self._wanted(self.encoder_pub):
            self.encoder_pub.publish(Float32(data=float(data['v_x'])))

    def pub_imu(self, data):
        """
        Build the Imu message from a parsed ``i`` or ``s`` record, publish it if wanted, return it.

        The message is built either way: pub_odom_integrated takes its stamp
        and gyro, so /odom/integrated runs with no subscriber on /imu/fused.
        """
        imu_msg = Imu()
        imu_msg.header.stamp = self.get_clock().now().to_msg()
        imu_msg.header.frame_id = self.imu_frame

        imu_msg.orientation.x = data['q_x']
        imu_msg.orientation.y = data['q_y']
        imu_msg.orientation.z = data['q_z']
        imu_msg.orientation.w = data['q_w']

        if not self._orientation_valid:
            imu_msg.orientation_covariance[0] = -1.0

        accel = controller_lib.remap_axes(
            (data['a_x'], data['a_y'], data['a_z']), self._ag_order, self._ag_sign
        )
        gyro = controller_lib.remap_axes(
            (data['g_x'], data['g_y'], data['g_z']), self._ag_order, self._ag_sign
        )
        a = imu_msg.linear_acceleration
        a.x, a.y, a.z = accel
        g = imu_msg.angular_velocity
        g.x, g.y, g.z = gyro

        if self._wanted(self.imu_pub):
            self.imu_pub.publish(imu_msg)
        return imu_msg

    def pub_odom(self, data):
        """
        Publish an Odometry message from a parsed ``o`` or ``s`` record, and its transform.

        /odom goes out only while it has a subscriber. The transform, with
        publish_tf on, goes out on every frame: a transform is never gated.
        """
        stamp = self.get_clock().now().to_msg()
        q = controller_lib.quaternion_from_euler(0, 0, data['yaw'])

        if self._wanted(self.odom_pub):
            odom_msg = Odometry()
            odom_msg.header.stamp = stamp
            odom_msg.header.frame_id = self.odom_frame
            odom_msg.child_frame_id = self.base_frame

            odom_msg.pose.pose.position.x = data['p_x']
            odom_msg.pose.pose.position.y = data['p_y']
            odom_msg.pose.pose.position.z = data['p_z']
            odom_msg.pose.pose.orientation.x = q[0]
            odom_msg.pose.pose.orientation.y = q[1]
            odom_msg.pose.pose.orientation.z = q[2]
            odom_msg.pose.pose.orientation.w = q[3]

            odom_msg.twist.twist.linear.x = data['v_x']
            odom_msg.twist.twist.linear.y = data['v_y']
            odom_msg.twist.twist.linear.z = data['v_z']
            odom_msg.twist.twist.angular.x = 0.0
            odom_msg.twist.twist.angular.y = 0.0
            odom_msg.twist.twist.angular.z = 0.0
            self.odom_pub.publish(odom_msg)

        if self.tf_broadcaster is not None:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = data['p_x']
            t.transform.translation.y = data['p_y']
            t.transform.translation.z = data['p_z']
            t.transform.rotation.x = q[0]
            t.transform.rotation.y = q[1]
            t.transform.rotation.z = q[2]
            t.transform.rotation.w = q[3]
            self.tf_broadcaster.sendTransform(t)

    def pub_odom_integrated(self, data, imu):
        """
        Feed /odom/integrated from an ``s`` record and the /imu/fused message made from it.

        The speed is the frame's body speed vx and the yaw rate is the
        published gyro, after the REP-103 remap, on one stamp.
        """
        if self._pub_odom_integrated is None:
            return
        stamp_ns = imu.header.stamp.sec * 10**9 + imu.header.stamp.nanosec
        g = imu.angular_velocity
        gyro = (g.x, g.y, g.z)
        if self._odometry is not None:
            self._integrate_odometry(stamp_ns, float(data['v_x']), gyro)
        else:
            self._firmware_odometry(stamp_ns, data, gyro)

    def _integrate_odometry(self, stamp_ns: int, speed: float, gyro: Sequence[float]) -> None:
        assert self._odometry is not None
        omega = float(gyro[self._yaw_axis]) * self._yaw_gain
        t = stamp_ns * 1e-9
        self._odometry.step(t, speed * self._speed_scale, omega)
        if self._odometry_due(t):
            self._publish_odometry(self._odometry.state)
        gaps, bias = self._odometry.gaps, self._odometry.bias
        if gaps != self._odom_gaps_logged:
            self._odom_gaps_logged = gaps
            self.get_logger().warn(
                f'Odometry input gap over {self._odometry.stale_sec:g} s; pose held '
                f'({gaps} so far)'
            )
        rejected = self._odometry.rejected
        if rejected != self._odom_rejected_logged:
            self._odom_rejected_logged = rejected
            self.get_logger().warn(
                f'Odometry sample with a non-finite speed or yaw rate dropped ({rejected} so far)',
                throttle_duration_sec=5.0,
            )
        if abs(bias - self._odom_bias_logged) > ODOM_BIAS_LOG_STEP:
            self._odom_bias_logged = bias
            self.get_logger().info(f'Gyro bias estimate {math.degrees(bias):+.3f} deg/s')

    def _firmware_odometry(self, stamp_ns: int, data, gyro: Sequence[float]) -> None:
        """Publish the ESP32's own pose, with the gyro yaw rate unscaled (source firmware)."""
        t = stamp_ns * 1e-9
        if self._odometry_due(t):
            state = OdomState(
                x=float(data['p_x']),
                y=float(data['p_y']),
                theta=float(data['yaw']),
                v=float(data['v_x']),
                omega=float(gyro[self._yaw_axis]),
                t=t,
            )
            self._publish_odometry(state)

    def _odometry_due(self, t: float) -> bool:
        """
        Return whether a sample at time t is published, and move the deadline.

        A running deadline holds the average at the configured rate; after a
        gap it restarts from now rather than publishing a burst.
        """
        due = self._odom_next_pub
        if due is not None and t < due:
            return False
        self._odom_next_pub = (
            t + self._odom_period
            if due is None or t - due > self._odom_period
            else due + self._odom_period
        )
        return True

    def _publish_odometry(self, state: OdomState) -> None:
        assert self._pub_odom_integrated is not None
        if state.t is None:
            return
        tf, odom = build_integrated_odom(state, self.odom_frame, self.base_frame)
        if self._odom_tf is not None:
            self._odom_tf.sendTransform(tf)
        self._pub_odom_integrated.publish(odom)

    def _note_split_frames(self):
        """Warn once that /odom/integrated needs the V1.1 ``s`` frame, not ``o`` and ``i``."""
        if self._pub_odom_integrated is None or self._odom_frames_warned:
            return
        self._odom_frames_warned = True
        self.get_logger().warn(
            'The firmware sends separate o and i frames; /odom/integrated is published '
            'from the NEORACER_V1.1 s frame only'
        )

    def pub_joy(self, data):
        """Publish a Joy message synthesized from a parsed ``r`` (FlySky) record."""
        axes, buttons = controller_lib.rc_to_joy(data['channels'], self._joy_cfg)
        joy_msg = Joy()
        joy_msg.header.stamp = self.get_clock().now().to_msg()
        joy_msg.axes = [float(a) for a in axes]
        joy_msg.buttons = [int(b) for b in buttons]
        self.joy_pub.publish(joy_msg)

    def pub_rc(self, data):
        """Publish the raw FlySky channels from an ``r`` record, normalized."""
        # The student library reads the first eight; publishing all ten keeps
        # the aux switches reachable through `ros2 topic echo` while mapping them.
        msg = Float32MultiArray()
        msg.data = controller_lib.rc_to_channels(data['channels'], self._joy_cfg)
        self.rc_pub.publish(msg)

    def pub_rc_link(self, data):
        """Publish whether the transmitter link is up, from the raw ``r`` channels."""
        up = controller_lib.rc_link_up(data['channels'])
        self.rc_link_pub.publish(Bool(data=up))

    def pub_mag(self, data):
        """Publish a MagneticField message (Gauss -> Tesla) from an ``m`` record."""
        mag_msg = MagneticField()
        mag_msg.header.stamp = self.get_clock().now().to_msg()
        mag_msg.header.frame_id = self.imu_frame
        field = controller_lib.remap_axes(
            (data['mag_x'], data['mag_y'], data['mag_z']), self._mag_order, self._mag_sign, 1e-4
        )
        f = mag_msg.magnetic_field
        f.x, f.y, f.z = field
        self.mag_pub.publish(mag_msg)

    def motor_callback(self, msg: AckermannDriveStamped):
        """Map a normalized ``/motor`` command to the firmware ``v`` command."""
        command = controller_lib.motor_to_command(
            msg.drive.speed,
            msg.drive.steering_angle,
            self.max_speed_mps,
            self.max_steering_angle_deg,
            self.steering_trim_deg,
        )

        if controller_lib.motor_moving(msg.drive.speed):
            self._last_motion = time.monotonic()

        with self.serial_lock:
            # A closed port is being opened again by the reader; the v lines
            # resume once it is.
            if self.serial is not None:
                try:
                    self.serial.write(command.encode('utf-8'))
                except (serial.SerialException, OSError) as e:
                    self.get_logger().error(f'[ERROR] Could not send [{command.strip()}]: {e}')

        self.last_cmd_time = self.get_clock().now()

    # ===== BOARD STEERING TRIM =====
    # board.steering_trim_deg mirrors the ESP32's own trim (`trim get`), read
    # once the serial link is up. Setting it sends `trim set` and is accepted
    # only when the board reads the new value back; a value that is not a
    # finite number of degrees inside the board's range is never sent, because
    # the firmware saves NaN as it is. See docs/esp32_protocol.md.
    _BOARD_PARAM = 'board.steering_trim_deg'
    # Seconds to wait for one reply; the board answers within a few ms.
    _BOARD_REPLY_TIMEOUT = 0.3
    # Attempts at start for `trim get`, then for `fw version`, _BOARD_READ_PERIOD apart.
    _BOARD_READ_TRIES = 5
    _BOARD_READ_PERIOD = 2.0
    # Board commands are sent only when the /motor speed has been 0 this
    # long. The executor waits for each reply and sends no v lines meanwhile;
    # a board that does not answer would pause them past the board's 500 ms
    # serial timeout, which stops the car and centres the steering. `trim
    # set` also centres the steering until the next v line.
    _BOARD_STILL_SEC = 1.0

    def _setup_board_trim(self):
        """Declare board.steering_trim_deg, unknown until the board answers `trim get`."""
        # ignore_override: a value in a parameter file never shows as the board's.
        self.declare_parameter(
            self._BOARD_PARAM,
            math.nan,
            ParameterDescriptor(
                dynamic_typing=True,
                description=(
                    "The ESP32's steering trim in degrees (positive steers left), read "
                    'from the board at start. Setting it writes the board, only while '
                    'the car is still.'
                ),
            ),
            ignore_override=True,
        )
        self._board_trim = math.nan
        self._board_range = controller_lib.TRIM_RANGE_DEFAULT
        self._board_known = False
        self._board_syncing = False
        self._board_cmd_lock = threading.Lock()
        self._board_waiting = None
        self._board_tries = 0
        self._last_motion = -math.inf
        self.add_on_set_parameters_callback(self._on_set_parameters)
        self._board_timer = self.create_timer(self._BOARD_READ_PERIOD, self._read_board_at_start)

    def _car_moving(self):
        """Return whether a /motor speed in the last _BOARD_STILL_SEC was not 0."""
        return time.monotonic() - self._last_motion < self._BOARD_STILL_SEC

    def _board_command(self, line, prefixes):
        """Send one board command line; return the first reply with one of `prefixes`, or None."""
        event = threading.Event()
        box = []
        with self._board_cmd_lock:
            self._board_waiting = (prefixes, event, box)
            try:
                with self.serial_lock:
                    if self.serial is not None:
                        self.serial.write(line.encode('utf-8'))
                event.wait(self._BOARD_REPLY_TIMEOUT)
            except (serial.SerialException, OSError) as e:
                self.get_logger().error(f'[ERROR] Could not send [{line.strip()}]: {e}')
            finally:
                self._board_waiting = None
        return box[0] if box else None

    def _board_reply(self, line):
        """Hand a reply line from the serial reader to the command waiting for it."""
        waiting = self._board_waiting
        if waiting is not None and line.startswith(waiting[0]) and not waiting[1].is_set():
            waiting[2].append(line)
            waiting[1].set()
        elif line.startswith('ERROR:'):
            # Not a reply to a waiting command: a late reply, or an ERROR
            # line about something else, such as v lines during an update.
            self.get_logger().warn(f'ESP32: {line}', throttle_duration_sec=10.0)

    def _show_board_trim(self, trim_deg):
        """Show a trim in the parameter without writing the board."""
        from rclpy.parameter import Parameter

        self._board_syncing = True
        try:
            self.set_parameters([Parameter(self._BOARD_PARAM, value=float(trim_deg))])
        finally:
            self._board_syncing = False

    def _store_board_trim(self, trim_deg, low, high):
        """Record the board's trim and show it in the parameter without writing the board."""
        self._board_trim = trim_deg
        self._board_range = (low, high)
        self._board_known = True
        self._show_board_trim(trim_deg)

    def _read_board_trim(self):
        """Read the board's trim at start; give up after _BOARD_READ_TRIES attempts."""
        if self._car_moving():
            return  # the attempt waits until the car is still; it is not counted
        self._board_tries += 1
        reply = self._board_command('trim get\n', ('TRIM:',))
        read = controller_lib.parse_trim_reply(reply) if reply else None
        if read is not None:
            self._store_board_trim(*read)
            if math.isfinite(read[0]):
                self.get_logger().info(
                    f'Board steering trim {read[0]:+.2f} deg '
                    f'(range {read[1]:g} to {read[2]:g} deg)'
                )
            else:
                self.get_logger().error(
                    "The board's steering trim is not a number, which turns the steering to "
                    'full lock. Set a trim to replace it: ros2 param set /controller_node '
                    f'{self._BOARD_PARAM} 0.0'
                )
        elif self._board_tries >= self._BOARD_READ_TRIES:
            self._show_board_trim(math.nan)
            self.get_logger().warn(
                'The ESP32 did not answer trim get. board.steering_trim_deg stays unknown '
                'and cannot be set until teleop restarts.'
            )

    def _read_board_trim_again(self):
        """Mark the board's trim unknown and read it again with the start attempts."""
        self._board_known = False
        self._board_trim = math.nan
        self._board_tries = 0
        self._board_timer.reset()

    def _trim_settled(self):
        """Return whether the trim's start read is over: answered, or out of attempts."""
        return self._board_known or self._board_tries >= self._BOARD_READ_TRIES

    def _read_board_at_start(self):
        """
        Read the trim, then the firmware version, on the start timer.

        Each read keeps its own attempts; the version is asked once the trim
        read is over, on the same tick. The timer stops when both are over,
        and runs again when either read is marked unknown.
        """
        if not self._trim_settled():
            self._read_board_trim()
        if self._trim_settled() and not self._version_settled():
            self._read_board_version()
        if self._trim_settled() and self._version_settled():
            self._board_timer.cancel()

    def _on_set_parameters(self, params):
        """Write board.steering_trim_deg to the board; other parameters pass as before."""
        from rcl_interfaces.msg import SetParametersResult

        for param in params:
            if param.name != self._BOARD_PARAM or self._board_syncing:
                continue
            ok, reason = self._write_board_trim(param.value)
            if not ok:
                self.get_logger().error(f'{self._BOARD_PARAM} not set: {reason}')
                return SetParametersResult(successful=False, reason=reason)
        return SetParametersResult(successful=True)

    def _write_board_trim(self, value):
        """Send `trim set`, confirm with `trim get`; return (accepted, reason)."""
        if self._car_moving():
            return False, (
                'the car is driving: the trim is set only when the /motor speed has been 0 '
                f'for {self._BOARD_STILL_SEC:g} s'
            )
        if not self._board_known:
            return False, "the board's trim is unknown: the ESP32 has not answered trim get"
        problem = controller_lib.trim_problem(value, *self._board_range)
        if problem:
            return False, problem
        old = self._board_trim
        requested = float(value)
        set_reply = self._board_command(
            controller_lib.trim_set_command(requested), ('OK:', 'ERROR:')
        )
        get_reply = self._board_command('trim get\n', ('TRIM:',))
        ok, reason = controller_lib.trim_write_outcome(requested, set_reply, get_reply)
        read = controller_lib.parse_trim_reply(get_reply) if get_reply else None
        if ok and read is not None:
            self._board_trim = read[0]
            self.get_logger().info(
                f'Board steering trim {old:+.2f} -> {read[0]:+.2f} deg, saved on the board'
            )
            return True, ''
        tol = controller_lib.TRIM_CONFIRM_TOL_DEG
        if read is not None and abs(read[0] - old) <= tol:
            return False, reason  # the board still holds the old trim
        if not math.isfinite(old):
            # NaN is never sent, so a board that held NaN is not set back.
            self._read_board_trim_again()
            return False, reason + "; the controller reads the board's trim again"
        # The change is rejected, so the board must keep the old trim: put it back.
        self._board_command(controller_lib.trim_set_command(old), ('OK:', 'ERROR:'))
        back = self._board_command('trim get\n', ('TRIM:',))
        back_read = controller_lib.parse_trim_reply(back) if back else None
        if back_read is None or abs(back_read[0] - old) > tol:
            self._read_board_trim_again()
            reason += (
                f'; the board may not hold {old:+.2f} deg now. The controller reads the '
                "board's trim again before it can be set"
            )
        return False, reason

    # ===== BOARD FIRMWARE VERSION =====
    # The board answers `fw version` with one line naming its firmware build
    # and its protocol version (controller_lib.parse_fw_version). The
    # controller asks once after the port opens and again after each reopen,
    # on the start timer after `trim get` and under the same stillness rule,
    # and latches the answer on /controller/firmware and in the link report's
    # values, so the pages the car serves can show which firmware a car runs.
    # No version is hard-coded: an older board shows what it answers, or
    # nothing. This is the only `fw` line the driver sends; the board's
    # firmware update commands are never sent.

    def _setup_board_version(self):
        """Create the latched /controller/firmware publisher; empty until the board answers."""
        latched = LATCHED
        self._pub_firmware = self.create_publisher(String, '/controller/firmware', latched)
        # The last answer's fields, read by the reader thread for the link report.
        self._board_firmware: dict[str, str] = {}
        self._version_known = False
        self._version_tries = 0

    def _version_settled(self):
        """Return whether the version's start read is over: answered, or out of attempts."""
        return self._version_known or self._version_tries >= self._BOARD_READ_TRIES

    def _read_board_version(self):
        """Ask the board its firmware version; give up after _BOARD_READ_TRIES attempts."""
        if self._car_moving():
            return  # the attempt waits until the car is still; it is not counted
        self._version_tries += 1
        reply = self._board_command('fw version\n', (controller_lib.FW_VERSION_PREFIX,))
        fields = controller_lib.parse_fw_version(reply) if reply else {}
        if fields:
            self._board_firmware = fields
            self._version_known = True
            self._pub_firmware.publish(String(data=controller_lib.fw_version_payload(reply)))
            self.get_logger().info(
                f"Board firmware {fields.get('ProjectVer', '?')}, "
                f"protocol {fields.get('Proto', '?')}"
            )
        elif self._version_tries >= self._BOARD_READ_TRIES:
            self.get_logger().warn(
                'The ESP32 did not answer fw version; its firmware version stays as last '
                'read, or unknown, until the port reopens or teleop restarts.'
            )

    def _read_board_version_again(self):
        """
        Start the firmware version read again with the start attempts.

        The last answer stands until the board answers.
        """
        self._version_known = False
        self._version_tries = 0
        self._board_timer.reset()


# ===== INITIALIZE SYSTEM - DO NOT MODIFY ======


def _build_node() -> ControllerNode:
    """Build the node; a start that fails names the usual cause before the traceback."""
    try:
        return ControllerNode()
    except Exception as exc:
        print(
            f'[controller_node] failed to start: {exc}\n'
            'Check config/controller.yaml. A common cause is a float parameter '
            'written as an integer: use -5.0, not -5.',
            file=sys.stderr,
        )
        rclpy.try_shutdown()
        raise


def main(args=None):
    """Spin the controller node until shutdown."""
    run_node(_build_node, args)


if __name__ == '__main__':
    main()
