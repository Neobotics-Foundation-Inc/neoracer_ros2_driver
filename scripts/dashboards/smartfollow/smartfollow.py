#!/usr/bin/env python3
"""
NeoRacer smart-follow service: wall following and car following in one.

Same pattern as the wallfollow and pursuit dashboards (stdlib HTTP + rclpy)
on port 8085, and the two controllers are those dashboards' code unchanged:

  wall following: the wallfollow dynamic gap follower on /scan. Steer toward
      the most open heading in a front arc, with obstacles inflated by the
      car's half-width. The slider is the throttle: with speed_kp and
      speed_kd at zero the car holds that constant command; nonzero gains
      bend it toward a target derived from how much road the chosen line has.
  car following: the pursuit controller on the driver inference node's
      detections (vision_msgs/Detection2DArray on /edgetpu/inference). PD
      steering on the target box's horizontal offset; throttle brakes as the
      box area grows toward safety_area.

Both run all the time and each keeps its own state; an arbiter picks which
one reaches /drive. A target seen within target_hold seconds hands the car
to the pursuit controller, otherwise the wall follower drives. The hold
bridges dropped detection frames so the state does not flicker.

CAUTION: the NeoRacer mux forwards /drive with no ROS deadman. The handset's
mode switch is the physical gate: with the handset on, the ESP32 follows
/drive only with the switch down. With the handset off or out of range it
follows /drive too, so keep the handset on and flip the switch up to stop.
The shipped yaml has both speeds at 0.0 so the car cannot drive until a
slider is raised.

Angles use the lab convention (0 = nose, positive = right), turned from raw
scan angles by the car's calibrated lidar yaw; see LASER_YAW. /drive steering
is negated on publish: positive on the wire turns this car left (REP-103,
physically verified). Speed feedback comes from /odom.

Tuning and run logs come from the lab kit (scripts/labkit.py). Saved tuning
goes to the car profile (dashboards/smartfollow.yaml) over the shipped
smartfollow.yaml, and logs go to dashboards/smartfollow/ under the data
root. The yaml keeps the wall follower's and the car follower's settings in
a `wall:` and a `car:` block; in memory and on the wire each key carries
its block as a prefix (wall_speed, car_speed_kp).
"""

from collections.abc import Sequence
import json
import math
from pathlib import Path
import re
import sys
import threading
import time
from typing import Any

from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from neoracer_ros2_driver import apps, car_profile, frames, imaging, limits
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from vision_msgs.msg import Detection2DArray
import yaml

PORT = apps.port('smartfollow')
BASE = Path(__file__).resolve().parent
# The shared styles, fonts and logos are served from scripts/web/ (webui.py).
sys.path.insert(0, str(BASE.parents[1]))
import labkit  # noqa: E402, I100
import webui  # noqa: E402

SEARCH_STEP = 2  # degrees between candidate headings (wall following)
HALF_CLEAR = 0.21  # meters, car half-width plus margin, inflates obstacles
CENTER_BIAS = 0.006  # score penalty per degree off-center, stops ping-pong
# The LakiBeam's live span is 135 degrees either side of the nose. Its rear
# rays are blank and read as open space, so no heading is taken from there.
LIVE_HALF_DEG = 135.0
PUBLISH_RATE_HZ = 15.0  # arbiter and /drive rate
PREVIEW_RATE_HZ = 15.0

# The lidar's yaw in base_link from the car's frames (config/frames.yaml, with
# the car profile's calibrated value on top): about 0 on the NeoRacer, whose
# LakiBeam faces forward. Lab angles are 0 at the nose and positive to the
# car's right (frames.student_deg); nothing here assumes a sweep width.
# Indices wrap modulo the point count, which is right for the LakiBeam's full
# turn; its blank rear rays read as open space.
LASER_YAW = frames.laser_mount()[2]

# The yaml's two blocks. A tunable's flat name is the block plus the key:
# wall_speed is `speed` under `wall:`.
BLOCKS = ('wall', 'car')
# Tunable from the dashboard, in the order each panel shows them.
WALL_KEYS = (
    'speed',
    'kp',
    'kd',
    'speed_kp',
    'speed_kd',
    'window',
    'lookahead',
    'width',
    'side_weight',
)
CAR_KEYS = (
    'speed',
    'speed_kp',
    'safety_area',
    'angle_kp',
    'angle_kd',
    'score_threshold',
    'max_detections',
)
TUNE_KEYS = (
    'target_hold',
    *(f'wall_{k}' for k in WALL_KEYS),
    *(f'car_{k}' for k in CAR_KEYS),
)

_lock = threading.Lock()
_marks = labkit.Marks()
_state: dict = {
    'scan': [],
    'hist': [],
    'overlay': {},
    'enc_speed': 0.0,
    'marks': [],
    'state': 'wall',
    'since': None,
    'steer': 0.0,
    'speed_cmd': 0.0,
    'error': 0.0,
    'detections': [],
    'target': None,
    'car_error': None,
    'area': None,
    'car_steer': 0.0,
    'car_speed_cmd': 0.0,
    'res': [0, 0],
    'model': '?',
    'cam_fps': 0.0,
}
_preview = b''

_BLOCK = re.compile(r'^([A-Za-z_]\w*):[ \t]*(#.*)?$')
_SCALAR = re.compile(r'^([ \t]*)([A-Za-z_]\w*):([ \t]*)[-\d.eE+]+(.*)$')


class BlockTuning(labkit.Tuning):
    """
    labkit.Tuning for a yaml that keeps its tunables in blocks.

    smartfollow.yaml holds the wall follower's and the car follower's settings
    in a `wall:` and a `car:` block, key for key with the dashboards they come
    from, so `speed` and `speed_kp` can mean one thing in each. In memory and
    on the wire a key carries its block as a prefix (`wall_speed`), which is
    what the kit's update() and the page's sliders take; load() and save()
    translate at the file. Save rewrites the numbers in place, so a key the
    file lacks is not appended, unlike the kit's save of a flat file.
    """

    def __init__(
        self,
        name: str,
        defaults: Path,
        keys: Sequence[str],
        lock: threading.Lock,
        marks: labkit.Marks,
        blocks: Sequence[str],
        **kwargs: Any,
    ) -> None:
        super().__init__(name, defaults, keys, lock, marks, **kwargs)
        self.blocks = tuple(blocks)

    def _flat(self, data: dict[str, Any]) -> dict[str, Any]:
        """Return `data` with each block's keys prefixed by the block name."""
        out: dict[str, Any] = {}
        for key, value in data.items():
            if key in self.blocks:
                # A block left empty in the car file keeps the shipped one.
                if isinstance(value, dict):
                    out.update({f'{key}_{k}': v for k, v in value.items()})
            else:
                out[key] = value
        return out

    def load(self) -> None:
        """Read the shipped file, then the profile file on top; mark a reload that changed."""
        with self._lock:
            before = json.dumps(self.params, sort_keys=True)
            # Both files pass through the NeoRacer's guard, as in the kit, so
            # a `.nan` in the profile file leaves the shipped value.
            shipped = self._flat(yaml.safe_load(self.defaults.read_text()))
            self.params.update(limits.drop_non_finite(shipped))
            if self.path.exists():
                saved = self._flat(yaml.safe_load(self.path.read_text()) or {})
                self.params.update(limits.drop_non_finite(saved))
            self._clean(self.params)
            if before != '{}' and before != json.dumps(self.params, sort_keys=True):
                self._marks.add('Settings loaded')

    def save(self) -> None:
        """
        Write the current values into the profile file, each into the block it came from.

        Walks the file line by line tracking which block it is inside, so a
        key that exists in both blocks (speed, speed_kp) is written back to
        the one it came from. Comments and spacing survive.
        """
        if not self.path.exists():
            car_profile.write_text(self.path, self.defaults.read_text())
        out: list[str] = []
        block = None
        with self._lock:
            for raw in self.path.read_text().splitlines(keepends=True):
                line = raw.rstrip('\n')
                header = _BLOCK.match(line)
                if header:
                    block = header.group(1)
                    out.append(raw)
                    continue
                m = _SCALAR.match(line)
                if m:
                    indent, key, gap, tail = m.groups()
                    if not indent:
                        block = None
                    name = f'{block}_{key}' if indent else key
                    v = None if indent and block not in self.blocks else self.params.get(name)
                    if (
                        name not in self.fixed
                        and isinstance(v, (int, float))
                        and not isinstance(v, bool)
                    ):
                        out.append(f'{indent}{key}:{gap}{v}{tail}\n')
                        continue
                out.append(raw)
        car_profile.write_text(self.path, ''.join(out))


def _clean(p: dict[str, Any]) -> None:
    """Clamp the two speeds, target_hold and max_detections into range. Caller holds _lock."""
    for block in BLOCKS:
        p[f'{block}_speed'] = labkit.clamp_speed(p[f'{block}_speed'])
    p['target_hold'] = max(0.0, float(p['target_hold']))
    p['car_max_detections'] = max(1, int(p['car_max_detections']))


# Shipped defaults in smartfollow.yaml; saved tuning in the car profile
# (dashboards/smartfollow.yaml), loaded on top.
TUNING = BlockTuning(
    'smartfollow',
    BASE / 'smartfollow.yaml',
    TUNE_KEYS,
    _lock,
    _marks,
    BLOCKS,
    clean=_clean,
    int_keys=('car_max_detections',),
)
_params = TUNING.params
# Each row ends in the controller that drove it: 1 car following, 0 wall following.
LOG = labkit.RunLog('smartfollow', 't,error,steer,speed_cmd,speed_ms,state', _marks)


def _block(name: str) -> dict[str, Any]:
    """Return one block's settings by their bare names (wall_kp -> kp). Caller holds _lock."""
    prefix, n = f'{name}_', len(name) + 1
    return {k[n:]: v for k, v in _params.items() if k.startswith(prefix)}


def read_model_name(config_dir=None):
    """
    Return the model file the driver's inference node is serving.

    It is inference.yaml's model_path with the car profile's
    params/inference.yaml on top, as the node reads it at launch. config_dir
    None reads the installed config.
    """
    try:
        if config_dir is None:
            from ament_index_python.packages import get_package_share_directory

            config_dir = Path(get_package_share_directory('neoracer_ros2_driver')) / 'config'
        params = car_profile.node_params('inference', 'inference_node', config_dir)
        return Path(params['model_path']).name
    except (OSError, KeyError, TypeError, yaml.YAMLError):
        return 'unknown'


class SmartFollowNode(Node):
    def __init__(self):
        super().__init__('smartfollow')
        with _lock:
            cam_topic = _params['camera_topic']
            det_topic = _params['detections_topic']
        self._pub = self.create_publisher(AckermannDriveStamped, '/drive', 1)
        self.drive_gate = labkit.drive_gate('smartfollow')
        self.create_subscription(LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self._odom_cb, qos_profile_sensor_data)
        self.create_subscription(Image, cam_topic, self._image_cb, qos_profile_sensor_data)
        self.create_subscription(Detection2DArray, det_topic, self._det_cb, 10)
        # The arbiter actuates at a fixed rate whether or not either sensor
        # is producing, so the mux never sees a gap.
        self.create_timer(1.0 / PUBLISH_RATE_HZ, self._actuate)

        self._enc = 0.0
        self._enc_stamp = 0.0
        # wall follower
        self._last_error = 0.0
        self._last_speed_error = 0.0
        self._trim = 0.0
        self._wall_speed_cmd = 0.0
        self._wall_steer_cmd = 0.0
        self._wall_error = 0.0
        # car follower
        self._last_car_error = 0.0
        self._car_speed_cmd = 0.0
        self._car_steer_cmd = 0.0
        self._car_error = 0.0
        self._res = (640, 480)
        self._last_target_stamp = -1e9
        self._last_preview = 0.0
        self._frame_stamps = []
        with _lock:
            _state['model'] = read_model_name()

    def _odom_cb(self, msg):
        self._enc = msg.twist.twist.linear.x
        self._enc_stamp = time.monotonic()

    # ---- wall following: /scan -> steering and throttle ----

    def _mean_at(self, msg, deg, window):
        """Average range (m) in a `window`-deg cone at `deg` (0 = nose, + = right)."""
        n = len(msg.ranges)
        center = round((frames.raw_rad(deg, LASER_YAW) - msg.angle_min) / msg.angle_increment)
        half = max(1, round(math.radians(window / 2) / msg.angle_increment))
        vals = [msg.ranges[(center + k) % n] for k in range(-half, half + 1)]
        vals = [r for r in vals if msg.range_min < r < msg.range_max]
        # No return means open space, not zero. Zero would pull toward gaps.
        return sum(vals) / len(vals) if vals else msg.range_max

    def _scan_cb(self, msg):
        with _lock:
            p = _block('wall')
        # Headings stay inside the lidar's live span, and a width of 0 or less
        # does not raise in the callback.
        p['width'] = max(SEARCH_STEP, min(float(p['width']), LIVE_HALF_DEG))

        la = max(p['lookahead'], 0.1)
        degs = list(range(-int(p['width']), int(p['width']) + 1, SEARCH_STEP))
        dists = [min(self._mean_at(msg, d, p['window']), la) for d in degs]
        # An obstacle at d blocks every heading within atan(HALF_CLEAR/d)
        # of it. The car body would sideswipe it there.
        corridor = list(dists)
        for j, d in enumerate(dists):
            if d >= la:
                continue
            block = math.degrees(math.atan2(HALF_CLEAR, d))
            span = int(block // SEARCH_STEP) + 1
            for i in range(max(0, j - span), min(len(degs), j + span + 1)):
                if abs(degs[i] - degs[j]) <= block and d < corridor[i]:
                    corridor[i] = d
        best = max(
            range(len(degs)),
            key=lambda i: corridor[i] - CENTER_BIAS * abs(degs[i]) + p['side_weight'] * degs[i],
        )
        error = degs[best] / p['width']

        cmd = p['kp'] * error + p['kd'] * (error - self._last_error)
        self._last_error = error
        cmd = max(-1.0, min(1.0, cmd))

        # Speed, kept simple: the slider IS the throttle. With speed_kp
        # and speed_kd at zero the car holds that constant command, exactly
        # like rc.drive.set_speed_angle. Nonzero gains bend the throttle
        # toward the road-shaped target using measured speed: slower into
        # corners, corrected for battery and surface. Stale odometry just
        # falls back to the constant command.
        road = corridor[best]  # the chosen heading's furthest distance
        target = p['speed'] * p['max_mps'] * min(road / la, 1.0)
        serr = target - self._enc
        gains_off = p['speed_kp'] == 0 and p['speed_kd'] == 0
        odom_stale = time.monotonic() - self._enc_stamp > 0.5
        if p['speed'] <= 1e-3:
            self._trim = 0.0
            self._wall_speed_cmd = 0.0
        elif gains_off or odom_stale:
            self._trim = 0.0
            self._wall_speed_cmd = p['speed']
        else:
            # Never integrate up while commanded but not moving (gated).
            blocked = self._enc < 0.05 and self._wall_speed_cmd > 0.3
            if serr < 0 or not blocked:
                self._trim += p['speed_kp'] * serr + p['speed_kd'] * (
                    serr - self._last_speed_error
                )
            self._trim = max(-1.0, min(0.3, self._trim))
            self._wall_speed_cmd = max(0.0, min(1.0, p['speed'] + self._trim))
        self._last_speed_error = serr
        self._wall_steer_cmd = cmd
        self._wall_error = error

        overlay = {
            'width': p['width'],
            'target_deg': degs[best],
            'la': la,
            'error': round(error, 4),
            'steer': round(cmd, 3),
            'speed_cmd': round(self._wall_speed_cmd, 3),
        }
        scan = frames.student_scan(msg, LASER_YAW)
        with _lock:
            _state.update({'scan': scan, 'overlay': overlay})

    # ---- camera: preview + fps only ----

    def _image_cb(self, msg):
        global _preview
        now = time.monotonic()
        self._frame_stamps.append(now)
        self._frame_stamps = [t for t in self._frame_stamps if now - t < 2.0]
        with _lock:
            _state['cam_fps'] = round(len(self._frame_stamps) / 2.0, 1)
        if now - self._last_preview < 1.0 / PREVIEW_RATE_HZ:
            return
        self._last_preview = now
        arr = imaging.bgr(msg)
        if arr is None:
            return
        self._res = (arr.shape[1], arr.shape[0])
        with _lock:
            width, quality = int(_params['preview_width']), int(_params['preview_quality'])
        data = imaging.jpeg(imaging.fit_width(arr, width), quality)
        with _lock:
            _preview = data

    # ---- car following: detections -> steering and throttle ----

    def _det_cb(self, msg):
        with _lock:
            p = _block('car')
        dets = []
        for d in msg.detections:
            score, label = 1.0, ''
            if d.results:
                score = float(d.results[0].hypothesis.score)
                label = str(d.results[0].hypothesis.class_id)
            dets.append(
                {
                    'cx': d.bbox.center.position.x,
                    'cy': d.bbox.center.position.y,
                    'w': d.bbox.size_x,
                    'h': d.bbox.size_y,
                    'score': round(score, 3),
                    'label': label,
                }
            )
        # Candidates: above threshold, best scores first, capped at max_detections.
        dets = [d for d in dets if d['score'] >= p['score_threshold']]
        dets.sort(key=lambda d: d['score'], reverse=True)
        dets = dets[: int(p['max_detections'])]
        target = max(dets, key=lambda d: d['w'] * d['h'], default=None)

        if target is None:
            # Hold the last pursuit command. Once target_hold expires the
            # arbiter hands the car to the wall follower instead.
            self._update_car_state(dets, None, None, None)
            return

        W, H = self._res
        error = (target['cx'] - W / 2) / (W / 2)  # -1 left .. +1 right
        cmd = p['angle_kp'] * error + p['angle_kd'] * (error - self._last_car_error)
        self._last_car_error = error
        self._car_steer_cmd = max(-1.0, min(1.0, cmd))

        # Brake as the box area approaches safety_area; stop at or past it.
        area = (target['w'] * target['h']) / (W * H)
        target_speed = p['speed'] * max(0.0, 1.0 - area / max(p['safety_area'], 1e-3))
        self._car_speed_cmd += p['speed_kp'] * (target_speed - self._car_speed_cmd)
        self._car_speed_cmd = max(0.0, min(1.0, self._car_speed_cmd))
        self._car_error = error
        self._last_target_stamp = time.monotonic()
        self._update_car_state(dets, target, error, area)

    def _update_car_state(self, dets, target, error, area):
        with _lock:
            _state.update(
                {
                    'detections': dets,
                    'target': target,
                    'car_error': None if error is None else round(error, 3),
                    'area': None if area is None else round(area, 4),
                    'car_steer': round(self._car_steer_cmd, 3),
                    'car_speed_cmd': round(self._car_speed_cmd, 3),
                    'res': list(self._res),
                }
            )

    # ---- arbiter: pick a controller and drive ----

    def _actuate(self):
        now = time.monotonic()
        with _lock:
            hold = float(_params['target_hold'])
            caps = {g: labkit.clamp_speed(_params[f'{g}_speed']) for g in BLOCKS}
        # A slider at 0 also drops its controller's held throttle, so a slider
        # raised again leaves the car still until a fresh target or scan.
        if caps['car'] <= 1e-3:
            self._car_speed_cmd = 0.0
        if caps['wall'] <= 1e-3:
            self._wall_speed_cmd = 0.0
        age = now - self._last_target_stamp
        car = age <= hold

        if car:
            speed, steer, error = self._car_speed_cmd, self._car_steer_cmd, self._car_error
        else:
            speed, steer, error = self._wall_speed_cmd, self._wall_steer_cmd, self._wall_error
        # The car follower's held command never exceeds its slider, as on the
        # pursuit dashboard. The wall follower's speed loop may run above its
        # slider by design, so the wall slider applies here only at 0.
        if car:
            speed = min(speed, caps['car'])
        # The slider that governs the published speed governs the steering
        # too: at 0 the steering is 0, so the servo holds still until the car
        # is asked to move. The page and the log below keep the controller's
        # own command, so a car on a stand shows its numbers.
        stopped = caps['car' if car else 'wall'] <= 1e-3
        if self.drive_gate.allow(speed != 0.0):
            self._pub.publish(labkit.drive_msg(speed, steer, stopped=stopped))

        t, flag = labkit.now(), 1 if car else 0
        LOG.rows.append(f'{t},{error:.4f},{steer:.4f},{speed:.3f},{self._enc:.3f},{flag}\n')
        LOG.hist.append([t, round(error, 4), flag])
        with _lock:
            _state.update(
                {
                    'state': 'car' if car else 'wall',
                    'since': round(age, 1) if age < 1e6 else None,
                    'error': round(error, 4),
                    'steer': round(steer, 3),
                    'speed_cmd': round(speed, 3),
                    # An even sample of the rows. A state flip shorter than
                    # the stride (under 0.3 s at 15 Hz) can be missed on the
                    # chart's band; target_hold holds a handover longer.
                    'hist': LOG.thin(),
                    'marks': list(_marks),
                    'enc_speed': round(self._enc, 3),
                }
            )


class Handler(webui.AppHandler):

    def do_GET(self):
        if self.serve_asset():
            return
        # The page also answers with a query string. theme.js reads ?theme=,
        # which a link from another port can carry: each port keeps its own storage.
        if self.path.split('?', 1)[0] == '/':
            self.page(BASE / 'smartfollow.html')
        elif self.path.startswith('/frame'):
            with _lock:
                data = _preview
            if data:
                self.send(200, data, 'image/jpeg', cache='no-store')
            else:
                self.send_error(503)
        elif self.path == '/state':
            with _lock:
                body = json.dumps({**_state, 'params': _params})
            self.send(200, body.encode(), 'application/json')
        elif not LOG.get(self):
            self.send_error(404)

    def do_POST(self):
        if self.refuse_cross_site():
            return
        if self.path == '/params':
            TUNING.update(self.read_json())
        elif LOG.post(self):
            return
        elif self.path == '/save':
            TUNING.save()
        elif self.path == '/load':
            TUNING.load()
        else:
            self.send_error(404)
            return
        self.send(200, b'ok', 'text/plain')


def main():
    TUNING.load()
    rclpy.init()
    node = SmartFollowNode()
    print(f'Smart follow dashboard on http://0.0.0.0:{PORT}')
    webui.serve(PORT, Handler, spin=webui.ros_spinner(node), cleanup=webui.ros_shutdown)


if __name__ == '__main__':
    main()
