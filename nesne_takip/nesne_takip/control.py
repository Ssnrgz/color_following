"""
Colour-target approach controller and LiDAR front-distance, independent of ROS.

Safety rule: drive forward only with a fresh target AND a fresh, valid distance reading.
"""

from dataclasses import dataclass
import math
from typing import Optional, Sequence


@dataclass(frozen=True)
class ControllerParams:
    """Tuning for the approach controller."""

    kp: float = 1.0                     # angular gain
    linear_speed: float = 0.2           # m/s
    stop_distance: float = 0.75         # stop this close to the obstacle ahead (m)
    deadband: float = 0.05              # centring tolerance on the normalised error
    search_angular_speed: float = 0.15  # rotate in place while the target is not visible
    max_angular: float = 1.0            # rad/s
    confirm_frames: int = 3             # consecutive detections before acting on a target
    vision_timeout: float = 1.0         # s
    scan_timeout: float = 0.5           # s
    front_half_angle_deg: float = 10.0  # LiDAR sector considered "ahead"


@dataclass(frozen=True)
class Command:
    """Velocity command plus a short reason, for logging."""

    linear: float
    angular: float
    reason: str


def front_distance(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    half_angle: float,
) -> Optional[float]:
    """
    Return the closest return within +-half_angle (rad) of straight ahead.

    Follows REP 117: +inf means no return within range (free), -inf means an object too
    close to measure (distance 0), NaN and out-of-range values are ignored. Returns
    math.inf when the sector is free and None when the scan says nothing about it.
    """
    if angle_increment == 0.0 or not ranges:
        return None
    closest: Optional[float] = None
    for i, r in enumerate(ranges):
        angle = math.remainder(angle_min + i * angle_increment, 2.0 * math.pi)
        if abs(angle) > half_angle:
            continue
        if math.isnan(r):
            continue
        if r == -math.inf:
            value = 0.0
        elif r == math.inf:
            value = math.inf
        elif range_min <= r <= range_max:
            value = r
        else:
            continue
        closest = value if closest is None else min(closest, value)
    return closest


def compute_command(
    target_error: Optional[float],
    confirmed: bool,
    vision_age: Optional[float],
    distance: Optional[float],
    scan_age: Optional[float],
    p: ControllerParams = ControllerParams(),
) -> Command:
    """
    Map the latest target and distance (and their ages in seconds) to a velocity.

    An age of None means that input has never been received.
    """
    if vision_age is None or vision_age > p.vision_timeout:
        return Command(0.0, 0.0, 'no camera data')
    if not confirmed or target_error is None:
        return Command(0.0, p.search_angular_speed, 'searching')

    angular = 0.0
    if abs(target_error) > p.deadband:
        # Target right of centre (positive error) -> turn right (negative yaw rate).
        angular = max(-p.max_angular, min(p.max_angular, -p.kp * target_error))

    if scan_age is None or scan_age > p.scan_timeout or distance is None:
        return Command(0.0, angular, 'no distance data')
    if distance <= p.stop_distance:
        return Command(0.0, angular, 'arrived')
    return Command(p.linear_speed, angular, 'approaching')
