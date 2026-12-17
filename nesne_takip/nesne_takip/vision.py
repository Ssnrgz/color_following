"""Colour-blob target detection on BGR images, independent of ROS (unit-tested)."""

from dataclasses import dataclass
from typing import Optional, Tuple

import cv2
import numpy as np


@dataclass(frozen=True)
class ColorParams:
    """HSV range of the target colour and blob filtering (OpenCV hue is 0..179)."""

    h_min: int = 100
    s_min: int = 60
    v_min: int = 70
    h_max: int = 130
    s_max: int = 255
    v_max: int = 255
    scale: float = 0.3        # downscale before processing (speed)
    min_area: float = 200.0   # px^2, measured on the downscaled image


@dataclass(frozen=True)
class Target:
    """The largest blob of the target colour."""

    error_x: float                      # in [-1, 1]; positive when the target is right of centre
    area: float                         # px^2 on the downscaled image
    box: Tuple[int, int, int, int]      # (x, y, w, h) in full-image pixels


def validate(p: ColorParams) -> None:
    """Raise ValueError for an impossible configuration."""
    if not (0 <= p.h_min <= p.h_max <= 179):
        raise ValueError('need 0 <= h_min <= h_max <= 179')
    if not (0 <= p.s_min <= p.s_max <= 255 and 0 <= p.v_min <= p.v_max <= 255):
        raise ValueError('need 0 <= s_min <= s_max <= 255 and 0 <= v_min <= v_max <= 255')
    if not (0.0 < p.scale <= 1.0):
        raise ValueError('scale must be in (0, 1]')


def mask_of(bgr: np.ndarray, p: ColorParams) -> np.ndarray:
    """Return the cleaned binary mask of target-coloured pixels on the downscaled image."""
    small = cv2.resize(bgr, None, fx=p.scale, fy=p.scale, interpolation=cv2.INTER_AREA)
    hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (p.h_min, p.s_min, p.v_min), (p.h_max, p.s_max, p.v_max))
    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.erode(mask, kernel, iterations=1)
    return cv2.dilate(mask, kernel, iterations=2)


def find_target(bgr: np.ndarray, p: ColorParams = ColorParams()) -> Optional[Target]:
    """Return the largest blob of the configured colour, or None."""
    if bgr is None or bgr.ndim != 3 or bgr.size == 0:
        return None
    mask = mask_of(bgr, p)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    contour = max(contours, key=cv2.contourArea)
    area = cv2.contourArea(contour)
    if area < p.min_area:
        return None

    x, y, w, h = cv2.boundingRect(contour)
    width = mask.shape[1]
    error_x = ((x + w / 2.0) - width / 2.0) / (width / 2.0)
    s = 1.0 / p.scale
    return Target(
        error_x=float(np.clip(error_x, -1.0, 1.0)),
        area=float(area),
        box=(int(x * s), int(y * s), int(w * s), int(h * s)),
    )
