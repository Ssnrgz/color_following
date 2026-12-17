"""Controller and LiDAR sector tests: drive only with fresh target and distance."""

import math

from nesne_takip.control import compute_command, ControllerParams, front_distance
import pytest

P = ControllerParams()
DEG = math.pi / 180.0


def scan_360(front=5.0, elsewhere=1.0):
    """1-degree scan starting at 0 rad; +-10 degrees around 0 read `front`."""
    return [front if (i <= 10 or i >= 350) else elsewhere for i in range(360)]


def test_front_distance_uses_the_sector_around_zero_degrees():
    assert front_distance(scan_360(), 0.0, DEG, 0.1, 30.0, 10 * DEG) == 5.0


def test_front_distance_works_for_scans_starting_at_minus_pi():
    # Same geometry, different convention (angle_min = -pi): the old code read the
    # first/last 10 samples, i.e. the area BEHIND the robot for such a scan.
    ranges = [1.0] * 360
    for i in range(170, 191):
        ranges[i] = 5.0
    assert front_distance(ranges, -math.pi, DEG, 0.1, 30.0, 10 * DEG) == 5.0


def test_front_distance_follows_rep_117():
    assert front_distance(scan_360(math.inf), 0.0, DEG, 0.1, 30.0, 10 * DEG) == math.inf
    assert front_distance(scan_360(-math.inf), 0.0, DEG, 0.1, 30.0, 10 * DEG) == 0.0
    assert front_distance(scan_360(math.nan), 0.0, DEG, 0.1, 30.0, 10 * DEG) is None
    assert front_distance(scan_360(0.01), 0.0, DEG, 0.1, 30.0, 10 * DEG) is None  # < range_min
    assert front_distance([], 0.0, DEG, 0.1, 30.0, 10 * DEG) is None


def cmd(error=0.0, confirmed=True, vision_age=0.0, distance=3.0, scan_age=0.0):
    return compute_command(error, confirmed, vision_age, distance, scan_age, P)


def test_approach_a_centred_target():
    c = cmd()
    assert (c.linear, c.angular, c.reason) == (P.linear_speed, 0.0, 'approaching')


def test_turn_towards_the_target_with_saturation():
    assert cmd(0.3).angular == pytest.approx(-P.kp * 0.3)    # right of centre -> turn right
    assert cmd(-0.3).angular == pytest.approx(P.kp * 0.3)
    assert cmd(5.0).angular == -P.max_angular


def test_stop_at_stop_distance_but_keep_aiming():
    c = cmd(0.3, distance=P.stop_distance)
    assert c.linear == 0.0 and c.angular != 0.0 and c.reason == 'arrived'


def test_unconfirmed_target_searches_in_place():
    c = cmd(confirmed=False)
    assert (c.linear, c.angular) == (0.0, P.search_angular_speed)


@pytest.mark.parametrize('kwargs,reason', [
    ({'vision_age': None}, 'no camera data'),
    ({'vision_age': 2.0}, 'no camera data'),
    ({'scan_age': None}, 'no distance data'),
    ({'scan_age': 1.0}, 'no distance data'),
    ({'distance': None}, 'no distance data'),
])
def test_never_drive_forward_without_fresh_data(kwargs, reason):
    c = cmd(**kwargs)
    assert c.linear == 0.0 and c.reason == reason
