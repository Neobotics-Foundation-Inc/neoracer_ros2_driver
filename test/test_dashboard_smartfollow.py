"""
Controller and arbiter tests for the smart follow dashboard (smartfollow.py).

Runs without a ROS graph: Node.__init__ and the create_* factories are
stubbed, so the real SmartFollowNode.__init__ still sets every field and the
callbacks are driven with hand-built messages. Scans follow the LakiBeam's
pattern: 1440 points over 360 degrees, scan zero at the nose.
"""

import copy
import math
import re
import time
import urllib.error

from conftest import load_dashboard, post_json
import cv2
import numpy as np
import pytest
from sensor_msgs.msg import Image, LaserScan
from vision_msgs.msg import (
    BoundingBox2D,
    Detection2D,
    Detection2DArray,
    ObjectHypothesis,
    ObjectHypothesisWithPose,
    Point2D,
    Pose2D,
)

# Loaded by the module fixture below, after the session fixtures have moved
# the data root and the car profile to temporary folders.
sf = None


@pytest.fixture(scope='module', autouse=True)
def _smartfollow():
    global sf
    sf = load_dashboard('smartfollow')
    return sf


class Recorder:
    """Stands in for the /drive publisher."""

    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


@pytest.fixture(autouse=True)
def params(monkeypatch, tmp_path):
    """Fresh parameters per test; saves go to a temporary car profile file and log folder."""
    monkeypatch.setattr(sf.TUNING, 'path', tmp_path / 'profile' / 'smartfollow.yaml')
    monkeypatch.setattr(sf.LOG, 'dir', tmp_path / 'logs')
    # The shipped mount; the module read this car's profile at import.
    monkeypatch.setattr(sf, 'LASER_YAW', 0.0)
    sf._params.clear()
    sf._marks.clear()
    sf.LOG.rows.clear()
    sf.LOG.hist.clear()
    sf.TUNING.load()
    return sf._params


@pytest.fixture
def node(monkeypatch):
    monkeypatch.setattr(sf.Node, '__init__', lambda self, name: None)
    monkeypatch.setattr(
        sf.SmartFollowNode, 'create_publisher', lambda self, *a, **k: Recorder(), raising=False
    )
    monkeypatch.setattr(
        sf.SmartFollowNode, 'create_subscription', lambda self, *a, **k: None, raising=False
    )
    monkeypatch.setattr(
        sf.SmartFollowNode, 'create_timer', lambda self, *a, **k: None, raising=False
    )
    n = sf.SmartFollowNode()
    n._enc_stamp = time.monotonic()  # pretend odometry is fresh
    return n


def make_scan(range_at):
    """Build a LakiBeam scan of 1440 samples; range_at(student_deg) gives meters."""
    msg = LaserScan()
    msg.angle_min = -math.pi
    msg.angle_increment = 2 * math.pi / 1440
    msg.range_min = 0.05
    msg.range_max = 25.0
    ranges = []
    for i in range(1440):
        raw = msg.angle_min + i * msg.angle_increment
        ranges.append(float(range_at(-math.degrees(raw))))
    msg.ranges = ranges
    return msg


def make_dets(boxes):
    """Build a Detection2DArray from (cx, cy, w, h, score, label) boxes."""
    dets = []
    for cx, cy, w, h, score, label in boxes:
        d = Detection2D()
        d.bbox = BoundingBox2D()
        d.bbox.center = Pose2D()
        d.bbox.center.position = Point2D(x=float(cx), y=float(cy))
        d.bbox.size_x = float(w)
        d.bbox.size_y = float(h)
        hyp = ObjectHypothesisWithPose()
        hyp.hypothesis = ObjectHypothesis()
        hyp.hypothesis.score = float(score)
        hyp.hypothesis.class_id = label
        d.results = [hyp]
        dets.append(d)
    msg = Detection2DArray()
    msg.detections = dets
    return msg


def jpeg_msg(width, height):
    """Build a camera frame of one grey as the camera sends it: a JPEG Image."""
    msg = Image()
    msg.encoding = 'jpeg'
    msg.width, msg.height = width, height
    msg.data = cv2.imencode('.jpg', np.full((height, width, 3), 120, np.uint8))[1].tobytes()
    return msg


# ---- parameters ----


def test_speed_is_capped():
    assert sf.labkit.clamp_speed(5.0) == sf.labkit.MAX_SPEED
    assert sf.labkit.clamp_speed(-1.0) == 0.0


def test_shipped_yaml_cannot_drive(params):
    assert params['wall_speed'] == 0.0
    assert params['car_speed'] == 0.0


def test_save_keeps_comments_and_block_scoping(params):
    shipped = sf.TUNING.defaults.read_text()
    params['wall_speed_kp'] = 0.11
    params['car_speed_kp'] = 0.99
    params['target_hold'] = 1.5
    sf.TUNING.save()
    assert sf.TUNING.defaults.read_text() == shipped  # defaults untouched
    text = sf.TUNING.path.read_text()
    assert '# damper. Raise this if the car wobbles.' in text  # comments survive
    # The file keeps its blocks; the flat names stay in memory and on the wire.
    assert 'wall:\n' in text and 'car:\n' in text and 'wall_speed_kp' not in text
    assert '  speed_kp: 0.11 ' in text and '  speed_kp: 0.99 ' in text
    sf._params.clear()
    sf.TUNING.load()
    # The colliding key lands back in the block it came from.
    assert sf._params['wall_speed_kp'] == 0.11
    assert sf._params['car_speed_kp'] == 0.99
    assert sf._params['target_hold'] == 1.5
    assert sf._params['camera_topic'] == '/camera/color'  # non-numeric untouched


def test_update_namespaces_colliding_keys(params):
    sf.TUNING.update({'wall_speed': 0.3})
    assert params['wall_speed'] == 0.3
    assert params['car_speed'] == 0.0
    changed = sf.TUNING.update({'car_speed': 0.4})
    assert changed == ['car_speed 0.4']
    assert params['wall_speed'] == 0.3


def test_update_clamps_speed(params):
    sf.TUNING.update({'car_speed': 9.0})
    assert params['car_speed'] == sf.labkit.MAX_SPEED


def test_update_cleans_the_hold_and_the_detection_count(params):
    # max_detections is a whole number of at least 1; target_hold never goes negative.
    assert sf.TUNING.update({'car_max_detections': 3.0}) == ['car_max_detections 3']
    assert params['car_max_detections'] == 3 and isinstance(params['car_max_detections'], int)
    sf.TUNING.update({'car_max_detections': 0, 'target_hold': -2.0})
    assert params['car_max_detections'] == 1
    assert params['target_hold'] == 0.0


def test_a_posted_value_that_is_not_a_finite_number_is_skipped(params):
    # The clamp alone would turn a NaN speed into MAX_SPEED.
    before = copy.deepcopy(params)
    body = {'target_hold': math.nan, 'wall_speed': math.inf, 'wall_kp': 0.9, 'car_speed': math.nan}
    assert post_json(sf.Handler, '/params', body) == b'ok'
    assert params['wall_kp'] == 0.9
    params['wall_kp'] = before['wall_kp']
    assert params == before


def test_a_post_from_another_site_is_refused(params):
    before, foreign = copy.deepcopy(params), {'Origin': 'http://evil.example'}
    with pytest.raises(urllib.error.HTTPError) as err:
        post_json(sf.Handler, '/params', {'wall_kp': 0.9}, headers=foreign)
    assert err.value.code == 403
    assert params == before


# ---- wall following ----


def test_gap_follower_steers_toward_the_open_side(node):
    node._scan_cb(make_scan(lambda deg: 3.5 if deg > 5 else 0.6))
    assert node._wall_error > 0  # student convention: positive is right
    assert node._wall_steer_cmd > 0
    node._scan_cb(make_scan(lambda deg: 3.5 if deg < -5 else 0.6))
    assert node._wall_error < 0


def test_gap_follower_centers_in_a_symmetric_corridor(node):
    node._scan_cb(make_scan(lambda deg: 3.5 if abs(deg) < 45 else 0.6))
    assert abs(node._wall_error) < 0.1


def test_gap_follower_publishes_the_overlay(node, params):
    node._scan_cb(make_scan(lambda deg: 3.5))
    ov = sf._state['overlay']
    assert ov['width'] == params['wall_width']
    assert ov['la'] == params['wall_lookahead']
    assert 'target_deg' in ov


def test_the_scan_turns_by_the_lidar_yaw(node, monkeypatch):
    # laser_yaw_deg 3: the lidar is turned 3 deg left, so the nose is raw -3,
    # which this scan builder places at a lab angle of +3 at a yaw of 0.
    msg = make_scan(lambda deg: 1.0 if abs(deg - 3) < 1 else 3.5)
    assert node._mean_at(msg, 3, 1.0) == pytest.approx(1.0)
    monkeypatch.setattr(sf, 'LASER_YAW', math.radians(3.0))
    assert node._mean_at(msg, 0, 1.0) == pytest.approx(1.0)
    node._scan_cb(msg)
    # The page's scan is in the lab convention too, turned by the same yaw.
    near = [deg for deg, r in sf._state['scan'] if r == 1.0]
    assert near and max(abs(d) for d in near) <= 1.0


def test_zero_speed_gains_hold_the_slider_command(node, params):
    params.update(wall_speed=0.4, wall_speed_kp=0.0, wall_speed_kd=0.0)
    scan = make_scan(lambda deg: 3.5)
    for _ in range(5):
        node._enc_stamp = time.monotonic()
        node._scan_cb(scan)
    assert node._wall_speed_cmd == 0.4


def test_stale_odometry_falls_back_to_the_slider_command(node, params):
    params.update(wall_speed=0.4, wall_speed_kp=0.08, wall_speed_kd=0.03)
    node._enc_stamp = time.monotonic() - 5.0
    node._scan_cb(make_scan(lambda deg: 3.5))
    assert node._wall_speed_cmd == 0.4


def test_speed_gains_trim_toward_the_road_target(node, params):
    params.update(wall_speed=1.0, wall_speed_kp=0.08, wall_speed_kd=0.03)
    node._enc = 2.0  # measured speed above the road target: trim pulls down
    scan = make_scan(lambda deg: 1.0)
    for _ in range(20):
        node._enc_stamp = time.monotonic()
        node._scan_cb(scan)
    assert node._wall_speed_cmd < 1.0


# ---- camera ----


def test_a_camera_frame_becomes_the_preview_through_imaging(node, monkeypatch):
    monkeypatch.setattr(sf, '_preview', b'')
    node._last_preview = 0.0
    node._image_cb(jpeg_msg(64, 48))
    assert node._res == (64, 48)
    assert sf._preview[:2] == b'\xff\xd8'  # a JPEG, scaled to preview_width
    # A frame in an encoding imaging.bgr does not read is dropped.
    kept = sf._preview
    odd = jpeg_msg(32, 24)
    odd.encoding = 'mono16'
    node._last_preview = 0.0
    node._image_cb(odd)
    assert sf._preview is kept and node._res == (64, 48)


# ---- car following ----


def test_largest_box_above_threshold_becomes_the_target(node):
    node._res = (640, 480)
    node._det_cb(
        make_dets(
            [
                (100, 240, 40, 40, 0.9, 'car'),  # high score, small
                (500, 240, 200, 160, 0.8, 'car'),  # slightly lower score, largest
                (320, 240, 300, 300, 0.1, 'car'),  # biggest but below threshold
            ]
        )
    )
    assert sf._state['target']['w'] == 200
    assert node._car_error > 0  # target is right of center


def test_detections_below_threshold_leave_no_target(node):
    node._res = (640, 480)
    node._det_cb(make_dets([(320, 240, 100, 100, 0.1, 'car')]))
    assert sf._state['target'] is None
    assert sf._state['car_error'] is None


def test_pursuit_holds_its_command_when_the_target_vanishes(node):
    node._res = (640, 480)
    node._det_cb(make_dets([(500, 240, 200, 160, 0.9, 'car')]))
    steer, speed = node._car_steer_cmd, node._car_speed_cmd
    node._det_cb(make_dets([]))
    assert (node._car_steer_cmd, node._car_speed_cmd) == (steer, speed)


def test_throttle_stops_at_the_safety_area(node, params):
    params['car_speed'] = 1.0
    node._res = (640, 480)
    # Just past the stop size, so the target speed clamps to zero.
    big = int(math.sqrt(params['car_safety_area'] * 640 * 480)) + 2
    for _ in range(30):
        node._det_cb(make_dets([(320, 240, big, big, 0.9, 'car')]))
    assert node._car_speed_cmd == pytest.approx(0.0, abs=1e-3)


# ---- arbiter ----


def test_wall_follower_drives_when_nothing_was_ever_detected(node, params):
    params['wall_speed'] = params['car_speed'] = 1.0
    node._wall_steer_cmd, node._wall_speed_cmd = 0.4, 0.3
    node._car_steer_cmd, node._car_speed_cmd = -0.9, 0.8
    node._actuate()
    assert sf._state['state'] == 'wall'
    assert sf._state['since'] is None
    msg = node._pub.msgs[-1]
    assert msg.drive.speed == 0.3
    assert msg.drive.steering_angle == pytest.approx(-0.4)  # negated on the wire


def test_a_wall_slider_at_zero_publishes_steering_zero(node, params):
    # The servo holds still until the car is asked to move; the page keeps
    # the controller's own command.
    params['wall_speed'], params['car_speed'] = 0.0, 1.0
    node._wall_steer_cmd, node._wall_speed_cmd = 0.4, 0.3
    node._actuate()
    msg = node._pub.msgs[-1]
    assert msg.drive.speed == 0.0 and msg.drive.steering_angle == 0.0
    assert sf._state['steer'] == 0.4


def test_the_car_slider_governs_the_steering_while_following_the_car(node, params):
    node._wall_steer_cmd, node._wall_speed_cmd = 0.4, 0.3
    node._car_steer_cmd, node._car_speed_cmd = -0.9, 0.8
    # The car slider at 0 holds the steering while the car follower is active.
    params['wall_speed'], params['car_speed'] = 1.0, 0.0
    node._last_target_stamp = time.monotonic()
    node._actuate()
    msg = node._pub.msgs[-1]
    assert msg.drive.speed == 0.0 and msg.drive.steering_angle == 0.0
    # The wall slider at 0 does not, while the car follower is active.
    params['wall_speed'], params['car_speed'] = 0.0, 1.0
    node._car_speed_cmd = 0.8
    node._last_target_stamp = time.monotonic()
    node._actuate()
    msg = node._pub.msgs[-1]
    assert msg.drive.speed == 0.8 and msg.drive.steering_angle == pytest.approx(0.9)


def test_a_fresh_target_hands_over_to_car_following(node, params):
    params['wall_speed'] = params['car_speed'] = 1.0
    node._wall_steer_cmd, node._wall_speed_cmd = 0.4, 0.3
    node._car_steer_cmd, node._car_speed_cmd = -0.9, 0.8
    node._last_target_stamp = time.monotonic()
    node._actuate()
    assert sf._state['state'] == 'car'
    msg = node._pub.msgs[-1]
    assert msg.drive.speed == 0.8
    assert msg.drive.steering_angle == pytest.approx(0.9)


def test_the_wall_follower_takes_back_over_after_target_hold(node, params):
    params['target_hold'] = 0.2
    params['wall_speed'] = params['car_speed'] = 1.0
    node._wall_steer_cmd, node._wall_speed_cmd = 0.4, 0.3
    node._car_steer_cmd, node._car_speed_cmd = -0.9, 0.8
    node._last_target_stamp = time.monotonic() - 0.1
    node._actuate()
    assert sf._state['state'] == 'car'
    node._last_target_stamp = time.monotonic() - 0.3
    node._actuate()
    assert sf._state['state'] == 'wall'
    assert node._pub.msgs[-1].drive.speed == 0.3


def test_arbiter_output_is_capped(node, params):
    params['wall_speed'] = 1.0
    node._wall_speed_cmd = 99.0
    node._actuate()
    assert node._pub.msgs[-1].drive.speed == sf.labkit.MAX_SPEED


def test_each_row_records_the_driving_controller(node):
    node._actuate()
    node._last_target_stamp = time.monotonic()
    node._actuate()
    assert [r.strip().split(',')[-1] for r in sf.LOG.rows] == ['0', '1']
    assert [h[2] for h in sf.LOG.hist] == [0, 1]
    assert sf._state['hist'] == list(sf.LOG.hist)


def test_a_saved_log_keeps_the_state_column_and_the_marks(node, params):
    sf.TUNING.update({'wall_kp': 0.7})
    node._actuate()
    assert post_json(sf.Handler, '/logs/save', {}) == b'Log1.csv'
    lines = (sf.LOG.dir / 'Log1.csv').read_text().splitlines()
    assert lines[0] == 't,error,steer,speed_cmd,speed_ms,state'
    assert lines[1].startswith('# mark,') and lines[1].endswith(',wall_kp 0.7')
    assert lines[2].endswith(',0')
    assert sf.LOG.names() == ['Log1.csv']


# ---- car profile and model ----


def test_a_car_profile_block_merges_over_the_defaults(params):
    sf.TUNING.path.parent.mkdir(parents=True)
    sf.TUNING.path.write_text('wall:\n  kp: 0.9\ntarget_hold: 1.0\n')
    sf.TUNING.load()
    assert sf._params['wall_kp'] == 0.9
    assert sf._params['wall_kd'] == 4.0  # the rest of the block from the defaults
    assert sf._params['car_angle_kp'] == 1.0
    assert sf._params['target_hold'] == 1.0
    assert [m[1] for m in sf._marks] == ['Settings loaded']


def test_logs_go_to_the_data_root(data_root_dir, monkeypatch):
    monkeypatch.undo()  # the module's own value, not the per-test folder
    assert sf.LOG.dir == data_root_dir / 'dashboards' / 'smartfollow'


def test_the_model_name_takes_the_profile_override(tmp_path, car_profile_dir):
    (tmp_path / 'inference.yaml').write_text(
        'inference_node:\n  ros__parameters:\n    model_path: models/yolo.pt\n'
    )
    (car_profile_dir / 'params').mkdir(parents=True)
    (car_profile_dir / 'params' / 'inference.yaml').write_text(
        'inference_node:\n  ros__parameters:\n    model_path: cars.engine\n'
    )
    assert sf.read_model_name(tmp_path) == 'cars.engine'


def test_the_profile_skips_a_value_that_is_not_a_finite_number(params):
    shipped = copy.deepcopy(params)
    sf.TUNING.path.parent.mkdir(parents=True)
    sf.TUNING.path.write_text('wall:\n  speed: .nan\n  kp: 0.9\ntarget_hold: .inf\n')
    sf.TUNING.load()
    assert sf._params['wall_speed'] == shipped['wall_speed'] == 0.0
    assert sf._params['wall_kp'] == 0.9
    assert sf._params['target_hold'] == shipped['target_hold']


def test_an_empty_block_in_the_profile_keeps_the_shipped_one(params):
    shipped_car = {k: v for k, v in sf._params.items() if k.startswith('car_')}
    sf.TUNING.path.parent.mkdir(parents=True)
    sf.TUNING.path.write_text('car:\nwall:\n  kp: 0.7\n')
    sf.TUNING.load()
    assert {k: v for k, v in sf._params.items() if k.startswith('car_')} == shipped_car
    assert sf._params['wall_kp'] == 0.7


def test_a_slider_at_zero_stops_a_held_command(node, params):
    # The car follower holds its last command while it waits for a target.
    params['car_speed'] = 0.0
    node._car_steer_cmd, node._car_speed_cmd = -0.5, 0.6
    node._last_target_stamp = time.monotonic()
    node._actuate()
    assert node._pub.msgs[-1].drive.speed == 0.0


def test_a_lowered_car_slider_caps_a_held_command(node, params):
    params['car_speed'] = 0.2
    node._car_steer_cmd, node._car_speed_cmd = -0.5, 0.6
    node._last_target_stamp = time.monotonic()
    node._actuate()
    assert node._pub.msgs[-1].drive.speed == pytest.approx(0.2)


def test_a_wall_slider_at_zero_stops_a_held_wall_command(node, params):
    # With no scans arriving the wall follower holds its last command.
    params['wall_speed'] = 0.0
    node._wall_steer_cmd, node._wall_speed_cmd = 0.4, 0.5
    node._actuate()
    assert node._pub.msgs[-1].drive.speed == 0.0


def blind_rear_scan():
    """Walls 0.6 m away all round the live span, with the rear 90 degrees blank."""
    return make_scan(lambda deg: float('inf') if abs(deg) > 135 else 0.6)


def test_no_wall_heading_is_taken_from_the_blind_rear(node, params):
    params['wall_width'] = 170.0
    node._scan_cb(blind_rear_scan())
    assert abs(sf._state['overlay']['target_deg']) <= sf.LIVE_HALF_DEG


def test_a_wall_width_of_zero_does_not_stop_the_scan_callback(node, params):
    params['wall_width'] = 0.0
    node._scan_cb(blind_rear_scan())
    assert sf._state['overlay']['width'] == sf.SEARCH_STEP


def test_a_car_slider_raised_after_stop_keeps_zero_until_a_new_detection(node, params):
    params['car_speed'] = 0.0
    node._car_steer_cmd, node._car_speed_cmd = -0.5, 0.6
    node._last_target_stamp = time.monotonic()
    node._actuate()
    params['car_speed'] = 0.6  # the slider raised before a new detection
    node._actuate()
    assert node._pub.msgs[-1].drive.speed == 0.0


# ---- the page ----


def test_the_page_runs_on_the_kit_and_keeps_no_copy_of_its_own():
    text = (sf.BASE / 'smartfollow.html').read_text()
    for script in ('ui.js', 'api.js', 'tune.js', 'logs.js', 'lidar.js'):
        assert f'ui/{script}?v={{{{asset}}}}' in text, script
    # lidar.js reads the theme's colors through the kit, so ui.js loads first.
    assert text.index('ui/ui.js') < text.index('ui/lidar.js')
    for kit in (
        'NrApi.poll(',
        'NrLogs.mount(',
        'NrTune.sliders(',
        'NrLidar.view(',
        'NrUi.frames(',
        'NrUi.toast(',
    ):
        assert kit in text, kit
    # The home shortcut and the footer arrive through webui.read_page.
    for gone in (
        'id="home"',
        'function post(',
        'function toast(',
        'liveLoop',
        'Apply',
        'type="number"',
        'let busy = false',
        'function loadLog(',
        'getComputedStyle(',
        'Space Grotesk',
    ):
        assert gone not in text, gone


def test_every_slider_is_a_setting_the_app_takes():
    text = (sf.BASE / 'smartfollow.html').read_text()
    keys = set(re.findall(r"\{ key: '(\w+)'", text))
    assert keys == set(sf.TUNE_KEYS)


def test_the_gate_is_built_for_this_app(node):
    # One lease for every /drive publisher: taken as smartfollow, named as
    # config/apps.yaml names the app, and held while the service runs.
    assert node.drive_gate.lease.owner == 'smartfollow'
    assert node.drive_gate.lease.name == 'Smart Follow'
    assert node.drive_gate.keep


def test_without_the_lease_nothing_is_published(node, params, monkeypatch):
    # The gate is asked before every publish, with whether the command moves
    # the car; refused, the message is not published.
    asked = []
    monkeypatch.setattr(node.drive_gate, 'allow', lambda moving: asked.append(moving) or False)
    params['wall_speed'] = 1.0
    node._wall_steer_cmd, node._wall_speed_cmd = 0.4, 0.3
    node._actuate()
    params['wall_speed'] = 0.0
    node._actuate()
    assert asked == [True, False]
    assert node._pub.msgs == []
