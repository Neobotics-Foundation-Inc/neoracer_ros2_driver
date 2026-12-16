"""Tests for neoracer_ros2_driver/imaging.py: frame decode, scale, encode."""

from types import SimpleNamespace

import cv2
from neoracer_ros2_driver import imaging
import numpy as np
import pytest


def msg(encoding, rows, step=None, dtype=np.uint8):
    """Build an Image-like message; a `step` past the row width pads each row with zeros."""
    arr = np.asarray(rows, dtype=dtype)
    h, w = arr.shape[:2]
    row = arr.reshape(h, -1).view(np.uint8)
    step = step or row.shape[1]
    padded = np.zeros((h, step), np.uint8)
    padded[:, : row.shape[1]] = row
    return SimpleNamespace(height=h, width=w, step=step, encoding=encoding, data=padded.tobytes())


class TestDecode:
    def test_rgb_turns_bgr(self):
        img = imaging.bgr(msg('rgb8', [[[1, 2, 3], [4, 5, 6]]]))
        assert img.shape == (1, 2, 3) and img[0, 0].tolist() == [3, 2, 1]

    def test_image_array_swaps_rgb_to_bgr(self):
        # The 8080 page's own reader did this before imaging.py; the step is
        # the message's, as a camera driver sends it.
        frame = SimpleNamespace(
            height=1, width=2, step=6, encoding='rgb8', data=bytes([1, 2, 3, 4, 5, 6])
        )
        img = imaging.bgr(frame)
        assert img.shape == (1, 2, 3) and img[0, 0].tolist() == [3, 2, 1]

    def test_padded_rows_do_not_shear(self):
        # A step wider than the row: the padding must not leak into the next row.
        rows = [[[10, 10, 10], [20, 20, 20]], [[30, 30, 30], [40, 40, 40]]]
        img = imaging.bgr(msg('bgr8', rows, step=8))
        assert img[1, 0].tolist() == [30, 30, 30] and img[1, 1].tolist() == [40, 40, 40]

    def test_mono(self):
        img = imaging.bgr(msg('mono8', [[7, 8, 9]], step=4))
        assert img.tolist() == [[7, 8, 9]]

    def test_jpeg(self):
        data = cv2.imencode('.jpg', np.full((4, 6, 3), 128, np.uint8))[1].tobytes()
        img = imaging.bgr(SimpleNamespace(encoding='jpeg', data=data))
        assert img.shape == (4, 6, 3)

    def test_other_encodings(self):
        # A depth encoding is no color frame; the car has no depth camera
        # and the module has no depth reader.
        assert imaging.bgr(msg('16UC1', [[1]], dtype=np.uint16)) is None
        assert imaging.bgr(msg('32FC1', [[1.0]], dtype=np.float32)) is None
        assert not hasattr(imaging, 'depth_m')


class TestScale:
    @pytest.mark.parametrize('width, height', [(320, 240), (100, 75)])
    def test_keeps_the_aspect(self, width, height):
        out = imaging.fit_width(np.zeros((480, 640, 3), np.uint8), width)
        assert out.shape[:2] == (height, width)

    def test_nearest_scaling_invents_no_surface(self):
        # Area scaling would average 2 m with a hole into a 1 m surface.
        m = np.array([[2.0, 0.0] * 4] * 2, np.float32)
        small = imaging.fit_width(m, 4, nearest=True)
        assert set(np.unique(small).tolist()) <= {0.0, 2.0}

    def test_jpeg_round_trip(self):
        data = imaging.jpeg(np.full((8, 8, 3), 200, np.uint8), 90)
        assert cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR).shape == (8, 8, 3)
