"""
Topic contract: what the student library and the lab dashboards read and write.

The student library at tag v0.9.3-neobotics (Neobotics-Foundation-Inc/
racecar-neo-library: upstream's v0.9.3-bot with the NeoRacer's changes, the
version racecar library install installs), and the seven NeoRacer lab dashboards
(camlabel, eps, linefollow, pursuit, smartfollow, wallfollow, webteleop; in
scripts/dashboards/ since F33, so their references are checked like the
driver's) reach the car only through the topics,
services and TF frames below. A
topic the library reads that nothing publishes does not fail: the library
reads zeros. So every row is checked against the driver's own sources: the
driver side exists with the message type, and the QoS on each end lets the
two connect (a RELIABLE subscriber hears nothing from a BEST_EFFORT
publisher; a TRANSIENT_LOCAL subscriber needs a TRANSIENT_LOCAL publisher).
The library refs are lines in that tag. The library raises
NotImplementedError for the depth camera, the dot matrix pixels and the LED
strip instead of using a topic, so those rows have no library end. The
driver's own readers of these topics (the 8080 page, the map viewer, the Car
Profile app, racecar check, racecar health, the navigator and the Planner) are
listed as well, so a QoS change on a publisher is checked against each reader listed.

Evidence is matched against code only: comments, docstrings and YAML or
XML comments are stripped first, so a commented-out publisher does not count.
A `path:line` reference into this repo must point at the line that sets the
topic up, so the references cannot drift. The readers' QoS comes from their
sources at the refs named in each End.
Publishers outside this repo are checked against the 0.6.1 baseline bag
recorded on the dev car on 2026-11-11 (BASELINE). Rows a later port feature
adds are skipped with that feature's name until it lands, so the table grows
as the port does.
"""

from dataclasses import dataclass
import io
from pathlib import Path
import re
import tokenize

import pytest

ROOT = Path(__file__).resolve().parent.parent

BE, REL = 'best_effort', 'reliable'
VOL, TL = 'volatile', 'transient_local'

LIB = 'library v0.9.3-neobotics'
AUTONOMY_NODE = 'neoracer_ros2_driver/autonomy_node.py'
NAV_NODE = 'neoracer_ros2_driver/nav_server_node.py'
NAV_LINK = 'neoracer_ros2_driver/nav_link.py'
PLANNER = 'scripts/planner_app.py'
PROFILE = 'scripts/profile_app.py'
CHECK = 'scripts/neoracer_check.py'
DASH = 'dashboard'


@dataclass(frozen=True)
class End:
    """One side of a topic: who it is, where it is set up, and the QoS it uses."""

    who: str
    source: str
    reliability: str
    durability: str = VOL


@dataclass(frozen=True)
class Row:
    """One topic, service, action or TF frame and everything that has to hold for it."""

    name: str
    msg_type: str
    publishers: tuple[End, ...] = ()
    subscribers: tuple[End, ...] = ()
    # (repo path, text) pairs that must appear in the driver's sources; spaces
    # and line breaks are ignored, so a call split over lines still matches.
    evidence: tuple[tuple[str, str], ...] = ()
    kind: str = 'topic'  # topic, service, action or frame
    pending: str = ''  # the port feature that adds the driver side
    absent: str = ''  # why the row does not exist on the NeoRacer
    note: str = ''


def _sensor(who, source):
    return End(who, source, BE)


# The mux subscribes to the RC topics only with rc_authority_enable (off by default).
MUX_RC = End('mux_node (rc_authority_enable)', 'neoracer_ros2_driver/mux_node.py:283', BE)
MUX_RC_LINK = End('mux_node (rc_authority_enable)', 'neoracer_ros2_driver/mux_node.py:280', BE)


def _dash(name, script, line, note='', reliability=BE):
    # A lab dashboard in scripts/dashboards/<name>/ (F33).
    ref = f'scripts/dashboards/{name}/{script}.py:{line}' + (f' ({note})' if note else '')
    return End(f'{DASH} {name}', ref, reliability)


def _viewer(line, qos, reliability=REL, durability=VOL):
    # The map viewer on 8088 (F26): subscribed only while a browser polls it.
    return End('map viewer', f'scripts/mapview.py:{line} ({qos})', reliability, durability)


def _overview(line):
    # The 8080 server's sensor panels (F30): opened while the page asks.
    return End('8080 dashboard', f'scripts/overview.py:{line} (qos_profile_sensor_data)', BE)


CAMERA_READERS = (
    End(LIB, 'library/real/camera_real.py:96 (depth 1, on the first read)', BE),
    _dash('camlabel', 'camlabel', 79),
    _dash('linefollow', 'linefollow', 181),
    _dash('pursuit', 'pursuit', 124),
    _dash('smartfollow', 'smartfollow', 297),
    _dash('webteleop', 'teleop', 213),
    End('inference_node', 'neoracer_ros2_driver/inference_node.py:281', BE),
    _overview(69),
    End('racecar check', f'{CHECK}:172 (qos_profile_sensor_data, raw)', BE),
)
ODOM_READERS = (
    _dash('eps', 'eps', 427),
    _dash('linefollow', 'linefollow', 182),
    _dash('smartfollow', 'smartfollow', 296),
    _dash('webteleop', 'teleop', 222),
    _dash('wallfollow', 'wallfollow', 105),
)
SCAN_READERS = (
    End(LIB, 'library/real/lidar_real.py:49 (qos_profile_sensor_data)', BE),
    _dash('eps', 'eps', 426),
    _dash('smartfollow', 'smartfollow', 295),
    _dash('webteleop', 'teleop', 221),
    _dash('wallfollow', 'wallfollow', 104),
    _overview(70),
    End(
        'racecar health shake and poke',
        'scripts/health_watch.py:250 (qos_profile_sensor_data)',
        BE,
    ),
    End('autonomy_node', f'{AUTONOMY_NODE}:185 (raw)', BE),
    End('racecar check', f'{CHECK}:168 (qos_profile_sensor_data)', BE),
    End('slam_toolbox', 'launch/autonomy.launch.py (sensor data QoS)', BE),
    End('AMCL', 'launch/autonomy.launch.py localizer:=amcl (sensor data QoS)', BE),
    _viewer(449, 'qos_profile_sensor_data', BE),
)
DRIVE_WRITERS = (
    End(LIB, 'library/real/drive_real.py:47 (depth 1)', REL),
    *(
        _dash(name, script, line, 'depth 1', REL)
        for name, script, line in (
            ('eps', 'eps', 424),
            ('linefollow', 'linefollow', 179),
            ('pursuit', 'pursuit', 122),
            ('smartfollow', 'smartfollow', 293),
            ('webteleop', 'teleop', 211),
            ('wallfollow', 'wallfollow', 102),
        )
    ),
    _viewer(415, 'depth 1'),
    # The Planner's Drive panel is the map viewer's code in the Planner's process.
    End('Planner (Drive panel)', 'scripts/mapview.py:415 (depth 1)', REL),
    End('nav_bridge_node', 'neoracer_ros2_driver/nav_bridge_node.py:113 (SENSOR_LATEST)', BE),
    # The steering step drives through the dynamics step's publisher.
    End(
        'calibrate_dynamics and calibrate_steering',
        'scripts/calibration/calibrate_dynamics.py:776 (depth 10)',
        REL,
    ),
)
# Driver-side writers added since the baseline bag; it could not record their QoS.
SINCE_BASELINE = ('nav_bridge_node',)
CONTROLLER = 'neoracer_ros2_driver/controller.py'
PHYSICS = 'library/real/physics_real.py:59 (depth 1)'
AUTONOMY = 'launch/autonomy.launch.py'
FRAMES_URDF = 'urdf/neoracer.urdf.xacro'
TELEOP = 'launch/teleop.launch.py'
# The autonomy launch runs slam_toolbox under its own name and with no
# namespace while mapping (test_autonomy.py checks both), and map_server with
# AMCL, or the slam_toolbox localizer, in localization.
SLAM_NODE = (
    AUTONOMY,
    "'package': 'slam_toolbox', 'executable': 'async_slam_toolbox_node', 'name': 'slam_toolbox'",
)
SLAM_LOCALIZER = (
    AUTONOMY,
    "'package': 'slam_toolbox', 'executable': 'localization_slam_toolbox_node', "
    "'name': 'slam_toolbox'",
)
MAP_SERVER = (AUTONOMY, "'package': 'nav2_map_server', 'executable': 'map_server'")
AMCL_NODE = (AUTONOMY, "'package': 'nav2_amcl', 'executable': 'amcl'")
SLAM = 'live while the autonomy launch runs (racecar launch autonomy, neoracer-autonomy)'

TABLE = (
    # -- read by the library --
    Row(
        '/camera/color',
        'sensor_msgs/msg/Image',
        publishers=(End('camera_node', 'neoracer_ros2_driver/camera.py:78', BE),),
        subscribers=CAMERA_READERS,
        evidence=(
            (
                'neoracer_ros2_driver/camera.py',
                "create_publisher(Image, '/camera/color', qos_profile_sensor_data)",
            ),
        ),
    ),
    Row(
        '/camera/depth',
        'sensor_msgs/msg/Image',
        absent='no depth camera; the library raises NotImplementedError and subscribes to nothing',
    ),
    Row(
        '/joy',
        'sensor_msgs/msg/Joy',
        publishers=(End('controller_node', f'{CONTROLLER}:302', REL),),
        subscribers=(
            End(LIB, 'library/real/controller_real.py:88 (depth 1)', REL),
            End('mux_node', 'neoracer_ros2_driver/mux_node.py:274', BE),
            End('gamepad_node', 'neoracer_ros2_driver/gamepad_node.py:54', BE),
        ),
        evidence=(
            (CONTROLLER, "create_publisher(Joy, '/joy', 10)"),
            ('config/controller.yaml', 'publish_joy: true'),
        ),
        note='the library subscribes RELIABLE, so /joy must stay RELIABLE',
    ),
    Row(
        '/scan',
        'sensor_msgs/msg/LaserScan',
        publishers=(End('lakibeam1 scan node', 'launch/lidar.launch.py', REL),),
        subscribers=SCAN_READERS,
        evidence=(
            ('launch/lidar.launch.py', 'lakibeam1'),
            (
                'launch/lidar.launch.py',
                "DeclareLaunchArgument('output_topic', default_value='scan')",
            ),
            ('scripts/health_watch.py', "SCAN_TOPIC = '/scan'"),
            ('scripts/health_watch.py', 'create_subscription(LaserScan, SCAN_TOPIC,'),
        ),
    ),
    Row(
        '/imu/fused',
        'sensor_msgs/msg/Imu',
        publishers=(End('controller_node', f'{CONTROLLER}:271', REL),),
        subscribers=(
            End(LIB, PHYSICS, BE),
            _overview(71),
            _dash('webteleop', 'teleop', 224, 'qos_profile_sensor_data, raw'),
            End(
                'racecar health shake and poke',
                'scripts/health_watch.py:249 (qos_profile_sensor_data)',
                BE,
            ),
            End('racecar check', f'{CHECK}:166 (qos_profile_sensor_data)', BE),
        ),
        evidence=(
            (CONTROLLER, "create_publisher(Imu, '/imu/fused', 10)"),
            ('scripts/health_watch.py', "LINK_TOPIC = '/imu/fused'"),
            (
                'scripts/health_watch.py',
                'create_subscription(Imu, LINK_TOPIC, on_imu, qos_profile_sensor_data)',
            ),
        ),
        note='racecar health shake and poke read the gaps between frames (0.9.1 F11)',
    ),
    Row(
        '/mag',
        'sensor_msgs/msg/MagneticField',
        publishers=(End('controller_node', f'{CONTROLLER}:303', BE),),
        subscribers=(
            End(LIB, PHYSICS, BE),
            _dash('webteleop', 'teleop', 224, 'qos_profile_sensor_data, raw'),
        ),
        evidence=(
            (CONTROLLER, "create_publisher(MagneticField, '/mag', qos_profile_sensor_data)"),
            ('config/controller.yaml', 'publish_mag: true'),
        ),
    ),
    Row(
        '/encoder/speed',
        'std_msgs/msg/Float32',
        publishers=(End('controller_node', f'{CONTROLLER}:286', BE),),
        subscribers=(End(LIB, PHYSICS, BE), _overview(72)),
        evidence=(
            (CONTROLLER, "create_publisher(Float32, '/encoder/speed', qos_profile_sensor_data)"),
        ),
    ),
    Row(
        '/battery/state',
        'sensor_msgs/msg/BatteryState',
        publishers=(End('controller_node', f'{CONTROLLER}:276', REL),),
        subscribers=(
            End(LIB, 'library/real/physics_real.py:82 (depth 10)', REL),
            _dash('webteleop', 'teleop', 228, 'depth 10', REL),
            End('8080 dashboard', 'scripts/dashboard.py:197 (depth 10)', REL),
            End('battery guard', 'scripts/battery_guard.py:385 (depth 10)', REL),
            End('racecar health', 'scripts/health.py:281 (depth 10)', REL),
        ),
        evidence=(
            (CONTROLLER, "create_publisher(BatteryState, '/battery/state', 10)"),
            (
                'scripts/dashboard.py',
                "create_subscription(BatteryState, '/battery/state', self._record_battery, 10)",
            ),
            (
                'scripts/battery_guard.py',
                "create_subscription(BatteryState, '/battery/state', self._on_state, 10)",
            ),
            (
                'scripts/health.py',
                "create_subscription(BatteryState, '/battery/state', record, 10)",
            ),
        ),
        note=(
            'added by 0.9.0 F07; the library subscribes RELIABLE, so /battery/state must stay '
            'RELIABLE. The 8080 page reads it since 0.9.1 F07, in place of /battery'
        ),
    ),
    Row(
        '/rc/channels',
        'std_msgs/msg/Float32MultiArray',
        publishers=(End('controller_node', f'{CONTROLLER}:289', BE),),
        subscribers=(End(LIB, PHYSICS, BE), MUX_RC),
        evidence=(
            (
                CONTROLLER,
                "create_publisher(Float32MultiArray, '/rc/channels', qos_profile_sensor_data)",
            ),
            (
                'neoracer_ros2_driver/mux_node.py',
                "'rc_channels_topic': '/rc/channels'",
            ),
            (
                'neoracer_ros2_driver/mux_node.py',
                "create_subscription(Float32MultiArray, self.get_parameter('rc_channels_topic')",
            ),
            ('config/mux.yaml', 'rc_channels_topic: "/rc/channels"'),
        ),
        note='the mux reads it only with rc_authority_enable, off by default (F12)',
    ),
    Row(
        '/edgetpu/inference',
        'vision_msgs/msg/Detection2DArray',
        publishers=(End('inference_node', 'neoracer_ros2_driver/inference_node.py:164', REL),),
        subscribers=(
            End(LIB, 'library/real/vision_real.py:39 (depth 10)', BE),
            _dash('pursuit', 'pursuit', 125, 'depth 10', REL),
            _dash('smartfollow', 'smartfollow', 298, 'depth 10', REL),
            _dash('webteleop', 'teleop', 218, 'qos_profile_sensor_data'),
        ),
        evidence=(
            (
                'neoracer_ros2_driver/inference_node.py',
                'create_publisher(Detection2DArray, det_topic, 10)',
            ),
            (
                'neoracer_ros2_driver/inference_node.py',
                "'detections_topic': '/edgetpu/inference'",
            ),
            ('config/inference.yaml', 'detections_topic: "/edgetpu/inference"'),
        ),
        note='pursuit and smartfollow subscribe RELIABLE, so detections must stay RELIABLE',
    ),
    Row(
        '/diagnostics',
        'diagnostic_msgs/msg/DiagnosticArray',
        publishers=(
            End('inference_node', 'neoracer_ros2_driver/inference_node.py:168', REL),
            End('controller_node', f'{CONTROLLER}:299 (the ESP32 link report, 1 Hz)', REL),
        ),
        subscribers=(
            End(LIB, 'library/real/telemetry_real.py:38 (depth 10)', BE),
            End('racecar status', 'scripts/diagnose.py:920 (best effort)', BE),
            End('8080 dashboard', 'scripts/dashboard.py:179 (depth 10)', REL),
            End('racecar health', 'scripts/health.py:336 (depth 10)', REL),
            End('racecar health shake and poke', 'scripts/health_watch.py:256 (depth 10)', REL),
            End('racecar check', f'{CHECK}:169 (depth 10)', REL),
            End('Car Profile app', f'{PROFILE}:468 (depth 10)', REL),
        ),
        evidence=(
            (
                'neoracer_ros2_driver/inference_node.py',
                "create_publisher(DiagnosticArray, '/diagnostics', 10)",
            ),
            (CONTROLLER, "create_publisher(DiagnosticArray, '/diagnostics', 10)"),
            (
                'scripts/health.py',
                "create_subscription(DiagnosticArray, '/diagnostics', record, 10)",
            ),
            (
                'scripts/health_watch.py',
                "create_subscription(DiagnosticArray, '/diagnostics', on_diagnostics, 10)",
            ),
            (CHECK, "create_subscription(DiagnosticArray, '/diagnostics', on_diag, 10)"),
            (
                PROFILE,
                "create_subscription(DiagnosticArray, '/diagnostics', self._on_diagnostics, 10)",
            ),
        ),
        note=(
            'the controller publishes its ESP32 link report once a second (0.9.1 F03); '
            'racecar status, the 8080 page and the Car Profile app read the 200 Hz board '
            'rates from it, and racecar check reads the link rate'
        ),
    ),
    Row(
        '/controller/firmware',
        'std_msgs/msg/String',
        publishers=(End('controller_node', f'{CONTROLLER}:1119 (latched)', REL, TL),),
        subscribers=(
            End('8080 dashboard', 'scripts/dashboard.py:204 (latched)', REL, TL),
            End('Car Profile app', f'{PROFILE}:438 (latched)', REL, TL),
        ),
        evidence=(
            (CONTROLLER, "create_publisher(String, '/controller/firmware', latched)"),
            (
                'scripts/dashboard.py',
                "create_subscription(String, '/controller/firmware', self._record_firmware, "
                'latched)',
            ),
            (PROFILE, "FIRMWARE_TOPIC = '/controller/firmware'"),
            (PROFILE, 'create_subscription(String, FIRMWARE_TOPIC, self._on_firmware, LATCHED)'),
        ),
        note=(
            "the board's answer to `fw version`, read once after the port opens and after "
            'each reopen; the 8080 page latches it for /api/about and the footer on every '
            "page, and the Car Profile app shows it on the drive board's part"
        ),
    ),
    Row(
        '/pit/firmware',
        'std_msgs/msg/String',
        absent=(
            "no Teensy; the board's firmware version is the controller's answer on "
            '/controller/firmware'
        ),
    ),
    Row(
        '/pit/stall',
        'diagnostic_msgs/msg/DiagnosticStatus',
        absent=(
            'no Teensy, and the board reports no stall protection state; a stalled link shows '
            'as the gap values and the level of the controller: esp32 link report on /diagnostics'
        ),
        note=(
            "nav_server_node subscribes to it as upstream's navigator does; with no publisher "
            'the stall pause never happens'
        ),
    ),
    Row(
        '/autonomy/status',
        'diagnostic_msgs/msg/DiagnosticStatus',
        publishers=(End('autonomy_node', f'{AUTONOMY_NODE}:198 (latched)', REL, TL),),
        subscribers=(
            End(LIB, 'library/real/slam_real.py:50 (latched)', REL, TL),
            End('throttle_node', 'neoracer_ros2_driver/throttle_node.py:73 (latched)', REL, TL),
            End('8080 dashboard', 'scripts/dashboard.py:185 (latched)', REL, TL),
            _viewer(446, 'latched', REL, TL),
            End('inference_node', 'neoracer_ros2_driver/inference_node.py:176 (latched)', REL, TL),
            End('Planner', f'{PLANNER}:130 (latched)', REL, TL),
            End('nav_server_node', f'{NAV_NODE}:63 (latched)', REL, TL),
        ),
        evidence=(
            (AUTONOMY_NODE, "create_publisher(DiagnosticStatus, '/autonomy/status', latched)"),
            (
                NAV_NODE,
                "create_subscription(DiagnosticStatus, '/autonomy/status', self._on_status, "
                'LATCHED)',
            ),
            (
                'neoracer_ros2_driver/throttle_node.py',
                "create_subscription(DiagnosticStatus, '/autonomy/status', self._status_cb, "
                'latched)',
            ),
            (
                'scripts/dashboard.py',
                "create_subscription(DiagnosticStatus, '/autonomy/status', self._record_autonomy, "
                'latched)',
            ),
            (
                'neoracer_ros2_driver/inference_node.py',
                "create_subscription(DiagnosticStatus, '/autonomy/status', self._status_cb, "
                'latched)',
            ),
        ),
        note=(
            'added by F23; the throttle node reads it for the mapping caps (F14), the '
            'inference node for its pause while mapping (F27), the 8080 page for its '
            'Autonomy card (F32), the navigator for whether the car is localized and '
            "the Planner for the loaded map's name"
        ),
    ),
    Row(
        '/autonomy/pose',
        'geometry_msgs/msg/PoseWithCovarianceStamped',
        publishers=(End('autonomy_node', f'{AUTONOMY_NODE}:197', REL),),
        subscribers=(
            End(LIB, 'library/real/slam_real.py:53 (depth 10)', REL),
            _viewer(447, 'depth 10'),
            End('Planner', f'{PLANNER}:133 (depth 10)', REL),
            End('nav_server_node', f'{NAV_NODE}:65 (depth 10)', REL),
        ),
        evidence=(
            (AUTONOMY_NODE, "create_publisher(PoseWithCovarianceStamped, '/autonomy/pose', 10)"),
            (
                NAV_NODE,
                "create_subscription(PoseWithCovarianceStamped, '/autonomy/pose', "
                'self._on_pose, 10)',
            ),
        ),
        note=(
            'added by F23; the navigator reads it to tell when the car reaches a waypoint '
            "and to stamp its events, and the Planner measures a recording's distance from it"
        ),
    ),
    Row(
        '/map',
        'nav_msgs/msg/OccupancyGrid',
        publishers=(
            End('slam_toolbox', f'{AUTONOMY} mode:=mapping', REL, TL),
            End('nav2 map_server', f'{AUTONOMY} mode:=localization', REL, TL),
            End('slam_toolbox localizer', f'{AUTONOMY} localizer:=slam_toolbox', REL, TL),
        ),
        subscribers=(
            End(LIB, 'library/real/slam_real.py:56 (latched)', REL, TL),
            End('autonomy_node', f'{AUTONOMY_NODE}:194 (latched, localization)', REL, TL),
            _viewer(448, 'latched', REL, TL),
        ),
        evidence=(SLAM_NODE, SLAM_LOCALIZER, MAP_SERVER, ('config/amcl.yaml', 'topic_name: map')),
        note=f'{SLAM}; slam_toolbox and map_server publish it latched, as upstream',
    ),
    Row(
        '/autonomy/save_map',
        'std_srvs/srv/Trigger',
        publishers=(End('autonomy_node', f'{AUTONOMY_NODE}:200 (server)', REL),),
        subscribers=(End(LIB, 'library/real/slam_real.py:59 (client)', REL),),
        evidence=(
            (
                AUTONOMY_NODE,
                "create_service(Trigger, '/autonomy/save_map', self._on_save_map, "
                'callback_group=clients)',
            ),
        ),
        kind='service',
        note='added by F23',
    ),
    Row(
        '/autonomy/global_localization',
        'std_srvs/srv/Trigger',
        publishers=(End('autonomy_node', f'{AUTONOMY_NODE}:206 (server)', REL),),
        subscribers=(_viewer(452, 'client'),),
        evidence=(
            (
                AUTONOMY_NODE,
                "create_service(Trigger, '/autonomy/global_localization', self._on_global, "
                'callback_group=clients)',
            ),
        ),
        kind='service',
        note='added by F23; called by the map viewer (Find me) and the SLAM validation (F41)',
    ),
    Row(
        '/nav/cmd_vel',
        'geometry_msgs/msg/Twist',
        publishers=(
            End('nav2 controller_server', f'{AUTONOMY}:162 (cmd_vel remapped, depth 1)', REL),
        ),
        subscribers=(
            End('nav_bridge_node', 'neoracer_ros2_driver/nav_bridge_node.py:115 (depth 10)', REL),
        ),
        evidence=(
            (AUTONOMY, "spec['remappings'] = [('cmd_vel', '/nav/cmd_vel')]"),
            (
                'neoracer_ros2_driver/nav_bridge_node.py',
                "create_subscription(Twist, '/nav/cmd_vel', self._cmd_cb, 10)",
            ),
        ),
        note=(
            'live while localization runs with nav:=true and a steering table; the bridge '
            'turns it into /drive under the drive lease'
        ),
    ),
    Row(
        '/nav/command',
        'std_msgs/msg/String',
        publishers=(
            End('racecar nav (NavLink)', f'{NAV_LINK}:73 (depth 10)', REL),
            End('Planner (NavLink)', f'{NAV_LINK}:73 (depth 10)', REL),
            End(LIB, 'library/real/nav_real.py:88 (NavLink, depth 10)', REL),
        ),
        subscribers=(End('nav_server_node', f'{NAV_NODE}:62 (depth 10)', REL),),
        evidence=(
            (NAV_LINK, "COMMAND_TOPIC = '/nav/command'"),
            (
                NAV_NODE,
                'create_subscription(String, nav_link.COMMAND_TOPIC, self._on_command, 10)',
            ),
        ),
        note=(
            'JSON commands with an id, the verbs of nav_runner.py, from racecar nav and the '
            'Planner; live while localization runs with Nav2'
        ),
    ),
    Row(
        '/nav/state',
        'std_msgs/msg/String',
        publishers=(End('nav_server_node', f'{NAV_NODE}:57 (latched)', REL, TL),),
        subscribers=(
            End('racecar nav (NavLink)', f'{NAV_LINK}:74 (latched)', REL, TL),
            End('Planner (NavLink)', f'{NAV_LINK}:74 (latched)', REL, TL),
            End(LIB, 'library/real/nav_real.py:88 (NavLink, latched)', REL, TL),
        ),
        evidence=(
            (NAV_LINK, "STATE_TOPIC = '/nav/state'"),
            (NAV_NODE, 'create_publisher(String, nav_link.STATE_TOPIC, LATCHED)'),
        ),
        note='the mission state and the answers to the last commands by id, five times a second',
    ),
    Row(
        '/nav/mission',
        'std_msgs/msg/String',
        publishers=(End('nav_server_node', f'{NAV_NODE}:58 (latched)', REL, TL),),
        subscribers=(
            End('racecar nav (NavLink)', f'{NAV_LINK}:75 (latched)', REL, TL),
            End('Planner (NavLink)', f'{NAV_LINK}:75 (latched)', REL, TL),
            End(LIB, 'library/real/nav_real.py:88 (NavLink, latched)', REL, TL),
        ),
        evidence=(
            (NAV_LINK, "MISSION_TOPIC = '/nav/mission'"),
            (NAV_NODE, 'create_publisher(String, nav_link.MISSION_TOPIC, LATCHED)'),
        ),
        note='the mission and its version, when it changes',
    ),
    Row(
        '/nav/event',
        'std_msgs/msg/String',
        publishers=(
            End('nav_server_node', f'{NAV_NODE}:59 (transient local, depth 200)', REL, TL),
        ),
        subscribers=(End('Planner', f'{PLANNER}:303 (transient local, depth 200)', REL, TL),),
        evidence=(
            (NAV_LINK, "EVENT_TOPIC = '/nav/event'"),
            (NAV_NODE, 'create_publisher(String, nav_link.EVENT_TOPIC, nav_link.event_qos())'),
            (
                PLANNER,
                'create_subscription(String, nav_link.EVENT_TOPIC, self._on_event, '
                'nav_link.event_qos())',
            ),
        ),
        note=(
            'what happened, kept for a recorder that subscribes late; the Planner reads it '
            'while a mission records and writes events.jsonl beside the bag'
        ),
    ),
    Row(
        '/plan',
        'nav_msgs/msg/Path',
        publishers=(End('nav2 planner_server', 'nav2_planner (plan, depth 1)', REL),),
        subscribers=(
            End('Planner', f'{PLANNER}:142 (depth 10)', REL),
            End('Planner (recording)', f'{PLANNER}:300 (depth 10)', REL),
            End(LIB, 'library/real/nav_real.py:91 (depth 10)', REL),
        ),
        evidence=(
            (PLANNER, "create_subscription(PathMsg, '/plan', self._on_path, 10)"),
            (PLANNER, "create_subscription(PathMsg, '/plan', self._on_leg_plan, 10)"),
        ),
        note=(
            "Nav2's path to the current goal; the Planner shows it while a page polls and, "
            'while a mission records, logs the first path to each waypoint'
        ),
    ),
    Row(
        '/global_costmap/costmap',
        'nav_msgs/msg/OccupancyGrid',
        publishers=(End('nav2 global_costmap', 'nav2_costmap_2d (latched, depth 1)', REL, TL),),
        subscribers=(End('Planner', f'{PLANNER}:166 (latched, depth 1)', REL, TL),),
        evidence=(
            (
                PLANNER,
                "create_subscription(OccupancyGrid, '/global_costmap/costmap', "
                'self._on_costmap, qos)',
            ),
        ),
        note="Nav2's global costmap; the Planner subscribes only while a page has Costmap on",
    ),
    Row(
        '/speed_limit',
        'nav2_msgs/msg/SpeedLimit',
        publishers=(End('nav_server_node', f'{NAV_NODE}:60 (depth 1)', REL),),
        subscribers=(
            End(
                'nav2 controller_server',
                f'{AUTONOMY} (speed_limit_topic, the Humble default)',
                REL,
            ),
        ),
        evidence=((NAV_NODE, "create_publisher(SpeedLimit, '/speed_limit', 1)"),),
        note='absolute m/s for a waypoint with a speed; 0 lifts the limit at the end of a mission',
    ),
    Row(
        'navigate_to_pose',
        'nav2_msgs/action/NavigateToPose',
        publishers=(End('nav2 bt_navigator', f'{AUTONOMY} (server)', REL),),
        subscribers=(End('nav_server_node', f'{NAV_NODE}:61 (client)', REL),),
        evidence=(
            (NAV_NODE, "ACTION = 'navigate_to_pose'"),
            (NAV_NODE, 'ActionClient(self, NavigateToPose, ACTION)'),
        ),
        kind='action',
        note=(
            'one goal per waypoint; the next preempts it. racecar nav cancel also cancels every '
            'goal through navigate_to_pose/_action/cancel_goal'
        ),
    ),
    Row(
        'compute_path_to_pose',
        'nav2_msgs/action/ComputePathToPose',
        publishers=(End('nav2 planner_server', f'{AUTONOMY} (server)', REL),),
        subscribers=(End('Planner', f'{PLANNER}:121 (client)', REL),),
        evidence=(
            (PLANNER, "PREVIEW_ACTION = 'compute_path_to_pose'"),
            (PLANNER, 'ActionClient(self.node, ComputePathToPose, PREVIEW_ACTION)'),
        ),
        kind='action',
        note=(
            "the Planner's path preview before Go, one goal per leg; Humble's result has no "
            'error code, so a path of two points or more is the preview'
        ),
    ),
    # -- written by the library and the dashboards --
    Row(
        '/drive',
        'ackermann_msgs/msg/AckermannDriveStamped',
        publishers=DRIVE_WRITERS,
        subscribers=(End('mux_node', 'neoracer_ros2_driver/mux_node.py:276', BE),),
        evidence=(
            (
                'neoracer_ros2_driver/mux_node.py',
                "create_subscription(AckermannDriveStamped, '/drive', self._auto_cb, qos)",
            ),
            ('neoracer_ros2_driver/mux_node.py', 'qos = SENSOR_LATEST'),
            ('neoracer_ros2_driver/mux_node.py', 'self._programs = ProgramFilter()'),
            (
                'neoracer_ros2_driver/mux_node.py',
                'if not self._programs.allows(msg.header.frame_id):',
            ),
        ),
        note=(
            'the drive lease (drive_lease.py, a record in /run/racecar, no topic) lets one '
            "Jetson source publish at a time; the mux drops a student program's commands "
            '(frame base_link) while another source holds it'
        ),
    ),
    Row(
        '/dotmatrix/text',
        'std_msgs/msg/String',
        publishers=(
            End(LIB, 'library/real/display_real.py:53 (depth 1)', REL),
            _dash('webteleop', 'teleop', 229, 'depth 1', REL),
        ),
        subscribers=(End('led_matrix_node', 'neoracer_ros2_driver/led_matrix_node.py:104', REL),),
        evidence=(
            (
                'neoracer_ros2_driver/led_matrix_node.py',
                'create_subscription(String, self.input_topic, self._on_text, 10)',
            ),
            (
                'neoracer_ros2_driver/led_matrix_node.py',
                "'input_topic': '/dotmatrix/text'",
            ),
            ('config/led_matrix.yaml', 'input_topic: "/dotmatrix/text"'),
        ),
    ),
    Row(
        '/dotmatrix/alert',
        'std_msgs/msg/String',
        publishers=(End('battery_guard', 'scripts/battery_guard.py:386', REL),),
        subscribers=(End('led_matrix_node', 'neoracer_ros2_driver/led_matrix_node.py:105', REL),),
        evidence=(
            ('scripts/battery_guard.py', "create_publisher(String, '/dotmatrix/alert', 1)"),
            (
                'neoracer_ros2_driver/led_matrix_node.py',
                'create_subscription(String, self.alert_topic, self._on_alert, 10)',
            ),
            (
                'neoracer_ros2_driver/led_matrix_node.py',
                "'alert_topic': '/dotmatrix/alert'",
            ),
            ('config/led_matrix.yaml', 'alert_topic: "/dotmatrix/alert"'),
        ),
        note=(
            "added by F06: the battery guard's words, written ahead of /dotmatrix/text while "
            'under alert_timeout_sec old'
        ),
    ),
    Row(
        '/dotmatrix/pixels',
        'std_msgs/msg/UInt8MultiArray',
        absent=(
            'the LED matrix node takes text only; the library raises NotImplementedError '
            'for pixels'
        ),
    ),
    Row(
        '/led/pixels',
        'std_msgs/msg/UInt8MultiArray',
        absent='no addressable LED strip; the library raises NotImplementedError for it',
    ),
    Row(
        '/led/alert',
        'std_msgs/msg/UInt8MultiArray',
        absent=(
            "no addressable LED strip; upstream's battery guard flashes it from here, and the "
            "NeoRacer's guard sends the dot matrix words only"
        ),
    ),
    # -- read by the dashboards --
    Row(
        '/odom',
        'nav_msgs/msg/Odometry',
        publishers=(End('controller_node', f'{CONTROLLER}:272', REL),),
        subscribers=(
            *ODOM_READERS,
            # The firmware pose beside the integrated estimate, on either source.
            End('calibrate_odom (F37)', 'scripts/calibration/calibrate_odom.py:513', BE),
        ),
        evidence=((CONTROLLER, "create_publisher(Odometry, '/odom', 10)"),),
    ),
    # -- the drive path and the other driver topics in the feature map --
    Row(
        '/gamepad_drive',
        'ackermann_msgs/msg/AckermannDriveStamped',
        publishers=(End('gamepad_node', 'neoracer_ros2_driver/gamepad_node.py:53', BE),),
        subscribers=(End('mux_node', 'neoracer_ros2_driver/mux_node.py:275', BE),),
        evidence=(
            (
                'neoracer_ros2_driver/gamepad_node.py',
                "create_publisher(AckermannDriveStamped, '/gamepad_drive', qos)",
            ),
        ),
    ),
    Row(
        '/mux_out',
        'ackermann_msgs/msg/AckermannDriveStamped',
        publishers=(End('mux_node', 'neoracer_ros2_driver/mux_node.py:273', BE),),
        subscribers=(End('throttle_node', 'neoracer_ros2_driver/throttle_node.py:71', BE),),
        evidence=(
            (
                'neoracer_ros2_driver/mux_node.py',
                "create_publisher(AckermannDriveStamped, '/mux_out', qos)",
            ),
            (
                'neoracer_ros2_driver/throttle_node.py',
                "create_subscription(AckermannDriveStamped, '/mux_out', self._drive_cb, qos)",
            ),
        ),
    ),
    Row(
        '/motor',
        'ackermann_msgs/msg/AckermannDriveStamped',
        publishers=(End('throttle_node', 'neoracer_ros2_driver/throttle_node.py:70', BE),),
        subscribers=(End('controller_node', f'{CONTROLLER}:262', BE),),
        evidence=(
            (
                'neoracer_ros2_driver/throttle_node.py',
                "create_publisher(AckermannDriveStamped, '/motor', qos)",
            ),
            (
                CONTROLLER,
                "create_subscription(AckermannDriveStamped, '/motor', self.motor_callback, "
                'qos_profile_sensor_data)',
            ),
        ),
    ),
    Row(
        '/battery/estimate',
        'diagnostic_msgs/msg/DiagnosticStatus',
        publishers=(End('battery guard', 'scripts/battery_guard.py:384 (latched)', REL, TL),),
        subscribers=(End('8080 dashboard', 'scripts/dashboard.py:190 (latched)', REL, TL),),
        evidence=(
            (
                'scripts/battery_guard.py',
                "create_publisher(DiagnosticStatus, '/battery/estimate', latched)",
            ),
            ('scripts/battery_guard.py', 'latched = LATCHED'),
            (
                'scripts/dashboard.py',
                "create_subscription(DiagnosticStatus, '/battery/estimate', "
                'self._record_estimate, latched)',
            ),
        ),
        note=(
            "added by 0.9.1 F05 and F07: the guard's level (ok, warn, floor) with the voltage and "
            'the cell count; soc, power_w and minutes_left are empty strings without a current'
        ),
    ),
    Row(
        '/battery/cancel_shutdown',
        'std_msgs/msg/Empty',
        absent=(
            'the battery guard only warns: nothing counts down, so nothing is canceled, and the '
            '8080 page has no Cancel button'
        ),
    ),
    Row(
        '/battery/voltage',
        'std_msgs/msg/Float32',
        publishers=(End('controller_node', f'{CONTROLLER}:283', BE),),
        subscribers=(End('racecar status', 'scripts/diagnose.py:122 (best effort)', BE),),
        evidence=(
            (CONTROLLER, "create_publisher(Float32, '/battery/voltage', qos_profile_sensor_data)"),
        ),
        note='racecar status reads it; the library reads /battery/state since v0.9.0-neobotics',
    ),
    Row(
        '/rc/link',
        'std_msgs/msg/Bool',
        publishers=(End('controller_node', f'{CONTROLLER}:293', BE),),
        subscribers=(MUX_RC_LINK,),
        evidence=(
            (CONTROLLER, "create_publisher(Bool, '/rc/link', qos_profile_sensor_data)"),
            ('neoracer_ros2_driver/mux_node.py', "'rc_link_topic': '/rc/link'"),
            (
                'neoracer_ros2_driver/mux_node.py',
                "create_subscription(Bool, self.get_parameter('rc_link_topic').value",
            ),
            ('config/mux.yaml', 'rc_link_topic: "/rc/link"'),
        ),
        note=(
            'added by F08; the mux reads it only with rc_authority_enable, off by default (F12)'
        ),
    ),
    Row(
        '/odom/integrated',
        'nav_msgs/msg/Odometry',
        publishers=(End('controller_node', f'{CONTROLLER}:413', BE),),
        subscribers=(
            End(
                'calibrate_odom (F37)',
                'scripts/calibration/calibrate_odom.py:492',
                BE,
            ),
            End('racecar check', f'{CHECK}:167 (qos_profile_sensor_data)', BE),
        ),
        evidence=(
            (CONTROLLER, 'create_publisher(Odometry, topic, qos_profile_sensor_data)'),
            ('config/odom.yaml', 'odometry.topic: "/odom/integrated"'),
            ('launch/controller.launch.py', "('odom_config', 'odom.yaml')"),
        ),
        note=(
            'added by F09; read by calibrate_odom (F37), calibrate_dynamics (F39), '
            'analyze_odom (F40) and racecar check (the odometry holding still)'
        ),
    ),
    Row(
        'TF base_link -> laser',
        'tf2_msgs/msg/TFMessage',
        publishers=(End('robot_state_publisher (frames, /tf_static)', FRAMES_URDF, REL, TL),),
        subscribers=(
            End('slam_toolbox and AMCL', AUTONOMY, REL, TL),
            End(LIB, 'library/real/lidar_real.py:58 (latched)', REL, TL),
        ),
        evidence=((FRAMES_URDF, '<child link="laser" />'), (TELEOP, "'frames': 'true'")),
        kind='frame',
        note=(
            'added by F05; its yaw is laser_yaw_deg, which the lidar calibration (F36) '
            'writes to the car profile; the library turns its lidar samples by it'
        ),
    ),
    # -- used by the autonomy node --
    Row(
        'TF map -> base_link',
        'tf2_msgs/msg/TFMessage',
        publishers=(
            End(
                'TransformBroadcaster (controller_node, odom -> base_link)',
                f'{CONTROLLER}:415',
                REL,
            ),
            End('slam_toolbox (map -> odom)', f'{AUTONOMY} mode:=mapping', REL),
            End('AMCL (map -> odom)', f'{AUTONOMY} mode:=localization', REL),
            End(
                'slam_toolbox localizer (map -> odom)',
                f'{AUTONOMY} localizer:=slam_toolbox',
                REL,
            ),
        ),
        subscribers=(
            End('lookup_transform (autonomy_node)', f'{AUTONOMY_NODE}:338', REL),
            End('lookup_transform (racecar nav move)', 'scripts/neoracer_nav.py:257', REL),
        ),
        evidence=(
            (CONTROLLER, 'self._odom_tf = TransformBroadcaster(self)'),
            ('config/odom.yaml', 'odometry.publish_tf: true'),
            ('launch/controller.launch.py', "('odom_config', 'odom.yaml')"),
            SLAM_NODE,
            SLAM_LOCALIZER,
            AMCL_NODE,
            ('config/amcl.yaml', 'tf_broadcast: true'),
        ),
        kind='frame',
        note=(
            f'{SLAM}; autonomy_node turns it into /autonomy/pose, which the library reads; '
            'racecar nav move reads it for the pose its goal is set from'
        ),
    ),
    Row(
        '/slam_toolbox/serialize_map',
        'slam_toolbox/srv/SerializePoseGraph',
        subscribers=(End('autonomy_node', f'{AUTONOMY_NODE}:212 (client, saves)', REL),),
        evidence=(SLAM_NODE,),
        kind='service',
        note=f'{SLAM} in mapping; autonomy_node saves through it',
    ),
)

# Topics the car published on 0.6.1, from the baseline bag's metadata.yaml
# (dev car, 2026-11-11): type and the publisher's offered reliability.
BASELINE = {
    '/odom': ('nav_msgs/msg/Odometry', REL),
    '/battery/voltage': ('std_msgs/msg/Float32', BE),
    '/camera/color': ('sensor_msgs/msg/Image', BE),
    '/diagnostics': ('diagnostic_msgs/msg/DiagnosticArray', REL),
    '/gamepad_drive': ('ackermann_msgs/msg/AckermannDriveStamped', BE),
    '/imu/fused': ('sensor_msgs/msg/Imu', REL),
    '/joy': ('sensor_msgs/msg/Joy', REL),
    '/mux_out': ('ackermann_msgs/msg/AckermannDriveStamped', BE),
    '/drive': ('ackermann_msgs/msg/AckermannDriveStamped', REL),
    '/mag': ('sensor_msgs/msg/MagneticField', BE),
    '/motor': ('ackermann_msgs/msg/AckermannDriveStamped', BE),
    '/rc/channels': ('std_msgs/msg/Float32MultiArray', BE),
    '/encoder/speed': ('std_msgs/msg/Float32', BE),
    '/scan': ('sensor_msgs/msg/LaserScan', REL),
    '/edgetpu/inference': ('vision_msgs/msg/Detection2DArray', REL),
}

# The rows the 0.9.0 feature map's F44 block lists, less /battery, which 0.9.1
# F07 removed.
FEATURE_MAP_ROWS = {
    '/scan', '/imu/fused', '/odom', '/odom/integrated', '/encoder/speed', '/battery/state',
    '/battery/voltage', '/mag', '/camera/color', '/rc/channels', '/rc/link', '/joy',
    '/drive', '/gamepad_drive', '/mux_out', '/motor', '/edgetpu/inference', '/dotmatrix/text',
    '/autonomy/status', '/autonomy/pose', '/map', '/autonomy/save_map',
    '/autonomy/global_localization',
}  # fmt: skip

# Topics a Planner mission records (config/mission_data.yaml) that have no
# row. /tf and /tf_static carry the two TF rows. /local_costmap/costmap and
# /particle_cloud are Nav2's and AMCL's own. /amcl_pose is AMCL's, and
# autonomy_node also reads it in localization.
RECORDED_ONLY = {'/tf', '/tf_static', '/local_costmap/costmap', '/particle_cloud', '/amcl_pose'}

LIVE = [r for r in TABLE if not r.pending and not r.absent]


def _squash(text):
    return re.sub(r'\s+', '', text)


def _python_code(text):
    """Return Python source without comments, docstrings or bare string statements."""
    tokens = list(tokenize.generate_tokens(io.StringIO(text).readline))
    skip = {tokenize.NL, tokenize.COMMENT}
    starts = {None, tokenize.NEWLINE, tokenize.INDENT, tokenize.DEDENT}
    kept, prev = [], None
    for i, tok in enumerate(tokens):
        if tok.type == tokenize.COMMENT:
            continue
        if tok.type == tokenize.STRING and prev in starts:
            after = i + 1
            nxt = next((n for n in tokens[after:] if n.type not in skip), None)
            if nxt is None or nxt.type in (tokenize.NEWLINE, tokenize.ENDMARKER):
                prev = tok.type
                continue
        kept.append(tok.string)
        if tok.type not in skip:
            prev = tok.type
    return ' '.join(kept)


def _yaml_code(text):
    """Return YAML without `#` comments (a `#` at a line start or after a space)."""
    lines = []
    for line in text.splitlines():
        quote, cut = None, len(line)
        for i, ch in enumerate(line):
            if quote:
                quote = None if ch == quote else quote
            elif ch in '"\'':
                quote = ch
            elif ch == '#' and (i == 0 or line[i - 1].isspace()):
                cut = i
                break
        lines.append(line[:cut])
    return '\n'.join(lines)


def _code_text(path):
    """Return a source file's text with its comments and docstrings removed."""
    text = Path(path).read_text()
    name = Path(path).name
    if name.endswith('.py'):
        return _python_code(text)
    if name.endswith(('.yaml', '.yml')):
        return _yaml_code(text)
    if name.endswith(('.xacro', '.urdf', '.xml', '.launch')):
        return re.sub(r'<!--.*?-->', '', text, flags=re.S)
    if name.endswith('.sh'):
        return '\n'.join(ln for ln in text.splitlines() if not ln.lstrip().startswith('#'))
    return text


def _skip_unless_live(row):
    if row.absent:
        pytest.skip(f'{row.name}: not on the NeoRacer ({row.absent})')
    if row.pending:
        pytest.skip(f'{row.name}: arrives with {row.pending}')


def connects(publisher, subscriber):
    """Report whether a DDS subscriber with these QoS hears this publisher."""
    if subscriber.reliability == REL and publisher.reliability == BE:
        return False
    if subscriber.durability == TL and publisher.durability == VOL:
        return False
    return True


def test_qos_rule():
    pub_be, pub_rel = End('p', '', BE), End('p', '', REL)
    assert connects(pub_rel, End('s', '', BE))
    assert connects(pub_rel, End('s', '', REL))
    assert connects(pub_be, End('s', '', BE))
    assert not connects(pub_be, End('s', '', REL))
    assert not connects(pub_rel, End('s', '', REL, TL))
    assert connects(End('p', '', REL, TL), End('s', '', REL, TL))


@pytest.mark.parametrize('row', TABLE, ids=lambda r: r.name)
def test_the_driver_side_is_in_the_sources(row):
    # A pending row may already name a reader in this repo (as the throttle
    # node did on /autonomy/status before F23); that reader is checked before
    # the publisher lands.
    if not (row.pending and row.evidence):
        _skip_unless_live(row)
    assert row.evidence, f'{row.name} has no evidence in the driver sources'
    for path, text in row.evidence:
        source = _squash(_code_text(ROOT / path))
        assert _squash(text) in source, f'{row.name}: {path} lacks {text!r}'


@pytest.mark.parametrize('row', TABLE, ids=lambda r: r.name)
def test_every_reader_connects_to_every_writer(row):
    _skip_unless_live(row)
    if row.kind != 'topic':
        return
    assert row.publishers, f'{row.name} has no publisher'
    for pub in row.publishers:
        for sub in row.subscribers:
            assert connects(pub, sub), (
                f'{row.name}: {sub.who} ({sub.reliability}, {sub.durability}) hears nothing '
                f'from {pub.who} ({pub.reliability}, {pub.durability})'
            )


@pytest.mark.parametrize('row', [r for r in LIVE if r.name in BASELINE], ids=lambda r: r.name)
def test_the_table_matches_what_the_car_published(row):
    msg_type, reliability = BASELINE[row.name]
    assert row.msg_type == msg_type
    driver_side = [p for p in row.publishers if not p.who.startswith((LIB, DASH, *SINCE_BASELINE))]
    for pub in driver_side:
        assert pub.reliability == reliability, (row.name, pub.who)


def test_rows_the_port_has_not_added_name_their_feature():
    for row in TABLE:
        if row.pending:
            assert re.fullmatch(r'F\d\d', row.pending), row.name


def test_every_library_read_is_covered():
    library_reads = {
        '/camera/color', '/joy', '/scan', '/imu/fused', '/mag',
        '/encoder/speed', '/battery/state', '/rc/channels', '/edgetpu/inference',
        '/diagnostics', '/autonomy/status', '/autonomy/pose', '/map', '/autonomy/save_map',
        '/nav/state', '/nav/mission', '/plan',
        'TF base_link -> laser',
    }  # fmt: skip
    rows = {r.name: r for r in TABLE}
    for name in library_reads:
        assert name in rows, name
        assert any(s.who == LIB for s in rows[name].subscribers), name
        # Cars run this library: a read with nothing behind it reads zeros.
        assert rows[name] in LIVE, f'{name}: the library reads it'
    for row in TABLE:
        if any(s.who == LIB for s in row.subscribers):
            assert row.name in library_reads, row.name


def test_every_library_write_reaches_the_driver():
    library_writes = {'/drive', '/dotmatrix/text', '/nav/command'}
    rows = {r.name: r for r in TABLE}
    for name in library_writes:
        row = rows[name]
        assert any(p.who == LIB for p in row.publishers), name
        assert row in LIVE and row.subscribers, name
    for row in TABLE:
        if any(p.who == LIB for p in row.publishers):
            assert row.name in library_writes, row.name


def test_comments_and_docstrings_do_not_count(tmp_path):
    py = tmp_path / 'node.py'
    py.write_text(
        '"""Module: create_publisher(Joy, \'/joy\', 10)."""\n\n\n'
        'def make(node):\n'
        '    """create_publisher(Imu, \'/imu/fused\', 10)"""\n'
        "    # node.create_publisher(Odometry, '/odom', 10)\n"
        "    return node.create_publisher(Bool, '/rc/link', 1)  # live\n"
    )
    code = _squash(_code_text(py))
    assert _squash("create_publisher(Joy, '/joy', 10)") not in code
    assert _squash("create_publisher(Imu, '/imu/fused', 10)") not in code
    assert _squash("create_publisher(Odometry, '/odom', 10)") not in code
    assert _squash("create_publisher(Bool, '/rc/link', 1)") in code
    yml = tmp_path / 'node.yaml'
    yml.write_text('# publish_joy: true\nlabel: "a # b"  # trailing\npublish_mag: true\n')
    code = _squash(_code_text(yml))
    assert 'publish_joy:true' not in code
    assert 'publish_mag:true' in code and 'label:"a#b"' in code
    xacro = tmp_path / 'car.urdf.xacro'
    xacro.write_text('<robot><!-- <child link="laser" /> --><child link="base_link" /></robot>')
    code = _squash(_code_text(xacro))
    assert '<childlink="laser"/>' not in code and '<childlink="base_link"/>' in code


def _repo_line_refs():
    for row in TABLE:
        for end in row.publishers + row.subscribers:
            m = re.match(r'([\w./-]+\.(?:py|yaml|xacro|sh)):(\d+)', end.source)
            if m and (ROOT / m.group(1)).is_file():
                yield row, end, m.group(1), int(m.group(2))


@pytest.mark.parametrize(
    'row,end,path,line',
    list(_repo_line_refs()),
    ids=lambda v: v if isinstance(v, (str, int)) else getattr(v, 'name', getattr(v, 'who', '')),
)
def test_line_references_point_at_the_topic(row, end, path, line):
    # The referenced line names the topic, the message type or the node. A
    # call split over lines opens on the referenced line, and the two after
    # it count; a reference one line early no longer passes on its neighbour.
    lines = (ROOT / path).read_text().splitlines()
    first, last = line - 1, line + 2
    window = lines[first]
    if window.rstrip().endswith('('):
        window = ' '.join(lines[first:last])
    needles = {row.name, row.msg_type.rsplit('/', 1)[-1], end.who.split()[0]}
    if row.kind == 'service':
        # Services of one type sit side by side, so only the name counts.
        needles = {row.name}
    assert any(n in window for n in needles), f'{path}:{line} for {row.name} ({end.who})'


def test_the_table_covers_the_feature_map():
    assert FEATURE_MAP_ROWS <= {r.name for r in TABLE}


def test_the_table_covers_what_a_mission_records():
    # Every topic a mission's recording groups name is a row here or in
    # RECORDED_ONLY, so a group that gains a topic is seen.
    import yaml

    groups = yaml.safe_load((ROOT / 'config/mission_data.yaml').read_text())
    recorded = {t for g in groups['mission_data']['groups'].values() for t in g['topics']}
    live = {r.name for r in LIVE}
    assert recorded <= live | RECORDED_ONLY, sorted(recorded - live - RECORDED_ONLY)
    assert not RECORDED_ONLY & {r.name for r in TABLE}


def test_names_are_unique():
    names = [r.name for r in TABLE]
    assert len(names) == len(set(names))
