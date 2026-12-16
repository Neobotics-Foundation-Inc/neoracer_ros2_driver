"""
Camera frames for the pages the car serves: decode, scale, encode.

Frames arrive as sensor_msgs/Image. Every reader honors the message's row
stride (`step`), so a padded row never shears the picture. The NeoRacer has
no depth camera, so upstream's depth readers and its depth coloring are not
here.
"""

from __future__ import annotations

from typing import Any

import cv2
import numpy as np


def _rows(msg: Any, dtype: Any, channels: int) -> np.ndarray:
    """Return the pixel rows, padding dropped; a step of 0 means unpadded rows."""
    item = np.dtype(dtype).itemsize
    step = msg.step or msg.width * channels * item
    buf = np.frombuffer(msg.data, dtype=dtype).reshape(msg.height, step // item)
    img = buf[:, : msg.width * channels]
    return img.reshape(msg.height, msg.width, channels) if channels > 1 else img


def bgr(msg: Any) -> np.ndarray | None:
    """Return a color or mono frame as a BGR (or gray) array, or None for other encodings."""
    if msg.encoding == 'jpeg':
        return cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
    if msg.encoding == 'rgb8':
        # cvtColor returns a contiguous copy; a reversed view would make the
        # resize copy the frame again.
        return cv2.cvtColor(_rows(msg, np.uint8, 3), cv2.COLOR_RGB2BGR)
    if msg.encoding == 'bgr8':
        return _rows(msg, np.uint8, 3)
    if msg.encoding == 'mono8':
        return _rows(msg, np.uint8, 1)
    return None


def fit_width(img: np.ndarray, width: int, nearest: bool = False) -> np.ndarray:
    """
    Scale `img` to `width`, keeping its aspect.

    `nearest` keeps every output pixel a real input pixel: averaging a valid
    reading against a hole would invent a value halfway between them. The
    pages scale camera frames and take the default.
    """
    h, w = img.shape[:2]
    size = (width, max(1, round(width * h / w)))
    return cv2.resize(img, size, interpolation=cv2.INTER_NEAREST if nearest else cv2.INTER_AREA)


def jpeg(img: np.ndarray, quality: int = 80) -> bytes:
    return cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, int(quality)])[1].tobytes()
