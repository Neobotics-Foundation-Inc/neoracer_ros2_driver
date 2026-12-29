#!/usr/bin/env python3
"""
NeoRacer pure pursuit service: chase YOLO detections, tuning dashboard.

Same pattern as the wallfollow dashboard (stdlib HTTP + rclpy) on port 8083.
Subscribes to the driver inference node's detections
(vision_msgs/Detection2DArray on /edgetpu/inference): the highest-scoring
detections (up to max_detections) above score_threshold are candidates and
the largest box is the target. PD steering on the target's horizontal
offset; throttle runs at `speed` and brakes as the box area grows toward
`safety_area` (full stop at or beyond it, so it never rams the target).

If no object is found the car KEEPS DOING THE LAST ACTUATED COMMAND, speed
and angle both, republished continuously so the mux never zeroes it. The
handset's mode switch is the physical gate; the shipped yaml has speed 0.0.
Steering is negated on publish: wire positive turns this car left
(REP-103, physically verified).

The dashboard shows the model the inference node is serving (read from the
driver's inference.yaml with the car profile's override) and the camera's
live frame rate. Saved tuning goes to the car profile
(dashboards/pursuit.yaml) over the shipped pursuit.yaml.
"""

import json
from pathlib import Path
import sys
import threading
import time
from typing import Any

from ackermann_msgs.msg import AckermannDriveStamped
from neoracer_ros2_driver import apps, car_profile, imaging
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2DArray
import yaml

PORT = apps.port('pursuit')
BASE = Path(__file__).resolve().parent
# The shared styles, fonts and logos are served from scripts/web/ (webui.py).
sys.path.insert(0, str(BASE.parents[1]))
import labkit  # noqa: E402, I100
import webui  # noqa: E402

PUBLISH_RATE_HZ = 15.0  # keep-last republish rate toward the mux
PREVIEW_RATE_HZ = 15.0

_lock = threading.Lock()
_marks = labkit.Marks()
_state: dict = {
    'detections': [],
    'target': None,
    'error': None,
    'area': None,
    'steer': 0.0,
    'speed_cmd': 0.0,
    'res': [0, 0],
    'model': '?',
    'cam_fps': 0.0,
}
_preview = b''

TUNE_KEYS = (
    'speed',
    'speed_kp',
    'safety_area',
    'angle_kp',
    'angle_kd',
    'score_threshold',
    'max_detections',
)


def _clean(p: dict[str, Any]) -> None:
    """Clamp the speed; keep at least one detection. Caller holds _lock."""
    p['speed'] = labkit.clamp_speed(p['speed'])
    p['max_detections'] = max(1, int(p['max_detections']))


# Shipped defaults in pursuit.yaml; saved tuning in the car profile
# (dashboards/pursuit.yaml), loaded on top.
TUNING = labkit.Tuning(
    'pursuit',
    BASE / 'pursuit.yaml',
    TUNE_KEYS,
    _lock,
    _marks,
    clean=_clean,
    int_keys=('max_detections',),
)
_params = TUNING.params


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


class PursuitNode(Node):
    def __init__(self):
        super().__init__('pursuit')
        with _lock:
            cam_topic = _params['camera_topic']
            det_topic = _params['detections_topic']
        self._pub = self.create_publisher(AckermannDriveStamped, '/drive', 1)
        self.drive_gate = labkit.drive_gate('pursuit')
        self.create_subscription(Image, cam_topic, self._image_cb, qos_profile_sensor_data)
        self.create_subscription(Detection2DArray, det_topic, self._det_cb, 10)
        # Keep-last actuation: whatever was last commanded goes out at a
        # fixed rate whether or not detections are arriving.
        self.create_timer(1.0 / PUBLISH_RATE_HZ, self._actuate)
        self._last_preview = 0.0
        self._last_error = 0.0
        self._speed_cmd = 0.0
        self._steer_cmd = 0.0
        self._res = (640, 480)
        self._frame_stamps = []
        with _lock:
            _state['model'] = read_model_name()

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
        h, w = arr.shape[:2]
        self._res = (w, h)
        with _lock:
            p = dict(_params)
        pw = int(p['preview_width'])
        frame = imaging.jpeg(imaging.fit_width(arr, pw), p['preview_quality'])
        with _lock:
            _preview = frame

    # ---- detections -> control ----

    def _det_cb(self, msg):
        with _lock:
            p = dict(_params)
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
            # Keep doing the last command. Only the display updates.
            self._update_state(dets, None, None, None)
            return

        W, H = self._res
        error = (target['cx'] - W / 2) / (W / 2)  # -1 left .. +1 right
        cmd = p['angle_kp'] * error + p['angle_kd'] * (error - self._last_error)
        self._last_error = error
        self._steer_cmd = max(-1.0, min(1.0, cmd))

        # Brake as the box area approaches safety_area; stop at or past it.
        area = (target['w'] * target['h']) / (W * H)
        target_speed = p['speed'] * max(0.0, 1.0 - area / max(p['safety_area'], 1e-3))
        self._speed_cmd += p['speed_kp'] * (target_speed - self._speed_cmd)
        self._speed_cmd = max(0.0, min(1.0, self._speed_cmd))
        self._update_state(dets, target, error, area)

    def _actuate(self):
        with _lock:
            cap = labkit.clamp_speed(_params['speed'])
        stopped = cap <= 1e-3
        if stopped:
            # A slider at 0 also drops the held throttle, so a slider raised
            # again with no target in view leaves the car still until one is seen.
            self._speed_cmd = 0.0
        # A held command never outruns the slider, so a slider at 0 also stops
        # a car that has lost its target. At 0 the steering is 0 too, so the
        # servo holds still; the page keeps the controller's own command.
        if self.drive_gate.allow(self._speed_cmd != 0.0):
            self._pub.publish(
                labkit.drive_msg(min(self._speed_cmd, cap), self._steer_cmd, stopped=stopped)
            )

    def _update_state(self, dets, target, error, area):
        with _lock:
            _state.update(
                {
                    'detections': dets,
                    'target': target,
                    'error': None if error is None else round(error, 3),
                    'area': None if area is None else round(area, 4),
                    'steer': round(self._steer_cmd, 3),
                    'speed_cmd': round(self._speed_cmd, 3),
                    'res': list(self._res),
                }
            )


class Handler(webui.AppHandler):

    def do_GET(self):
        if self.serve_asset():
            return
        # The page also answers with a query string. theme.js reads ?theme=,
        # which a link from another port can carry: each port keeps its own storage.
        if self.path.split('?', 1)[0] == '/':
            self.page(BASE / 'pursuit.html')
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
        else:
            self.send_error(404)

    def do_POST(self):
        if self.refuse_cross_site():
            return
        if self.path == '/params':
            TUNING.update(self.read_json())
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
    node = PursuitNode()
    print(f'Pure pursuit dashboard on http://0.0.0.0:{PORT}')
    webui.serve(PORT, Handler, spin=webui.ros_spinner(node), cleanup=webui.ros_shutdown)


if __name__ == '__main__':
    main()
