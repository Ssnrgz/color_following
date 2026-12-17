"""Colour-target detection tests on synthetic images (no ROS, no camera)."""

from nesne_takip.vision import ColorParams, find_target, validate
import numpy as np
import pytest

W, H = 640, 480
BLUE, GREEN = (200, 60, 30), (40, 200, 40)  # BGR


def scene(*boxes):
    """Return a grey image with filled (x, y, w, h, bgr) rectangles."""
    img = np.full((H, W, 3), 128, np.uint8)
    for x, y, w, h, color in boxes:
        img[y:y + h, x:x + w] = color
    return img


def test_centred_target_has_zero_error():
    t = find_target(scene((270, 190, 100, 100, BLUE)))
    assert t is not None
    assert t.error_x == pytest.approx(0.0, abs=0.03)


def test_target_on_the_right_is_positive_and_left_negative():
    assert find_target(scene((480, 190, 100, 100, BLUE))).error_x > 0.5
    assert find_target(scene((60, 190, 100, 100, BLUE))).error_x < -0.5


def test_other_colours_and_tiny_blobs_are_ignored():
    assert find_target(scene((270, 190, 100, 100, GREEN))) is None
    assert find_target(scene((300, 200, 8, 8, BLUE))) is None
    assert find_target(scene()) is None


def test_largest_blob_wins_and_box_is_in_full_image_pixels():
    t = find_target(scene((20, 20, 60, 60, BLUE), (400, 200, 160, 160, BLUE)))
    x, y, w, h = t.box
    assert x == pytest.approx(400, abs=10)
    assert w == pytest.approx(160, abs=20)


def test_hsv_range_is_configurable():
    green = ColorParams(h_min=40, h_max=80)
    assert find_target(scene((270, 190, 100, 100, GREEN)), green) is not None
    assert find_target(scene((270, 190, 100, 100, BLUE)), green) is None


@pytest.mark.parametrize('bad', [
    ColorParams(h_min=100, h_max=50),
    ColorParams(h_max=200),
    ColorParams(s_min=300),
    ColorParams(scale=0.0),
])
def test_invalid_ranges_are_rejected(bad):
    with pytest.raises(ValueError):
        validate(bad)
