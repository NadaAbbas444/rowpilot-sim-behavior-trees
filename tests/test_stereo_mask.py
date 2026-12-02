"""The stereo matcher's self mask (rowpilot.stereo_depth): the drone does not see itself as an obstacle."""

import numpy as np

from rowpilot.sensors import OV9281Stereo
from rowpilot.stereo_depth import StereoMatcher, num_disparities, self_mask

STEREO = OV9281Stereo(mount_x=0.07, mount_z=0.01, tilt_deg=35.0, baseline=0.05)


def bar(x: float, z: float, half_width: float = 0.2) -> np.ndarray:
    """A thin horizontal bar of the frame across the drone's front, ahead of the cameras: at the top of their view
    (they look 35 deg down)."""
    p = [(x, -half_width, z), (x, half_width, z), (x, half_width, z + 0.02), (x, -half_width, z + 0.02)]
    return np.array([[p[0], p[1], p[2]], [p[0], p[2], p[3]]])


def test_the_drone_in_front_of_its_cameras_is_masked_at_the_top():
    m = self_mask(bar(0.25, 0.02), STEREO)
    cam = STEREO.depth()
    assert m.shape == (cam.height, cam.width)
    rows = np.flatnonzero(m.any(axis=1))
    assert rows.size and rows.max() < cam.height * 0.3  # above the cameras' axis: the top of the image
    assert not m[cam.height // 2 :].any()


def test_the_mask_reaches_as_far_right_as_the_disparity_search():
    cam = STEREO.depth()
    nd = num_disparities(cam, STEREO.baseline)
    one = self_mask(bar(0.25, 0.02, 0.02), STEREO, margin_px=0)
    cols = np.flatnonzero(one.any(axis=0))
    assert cols.max() - cols.min() >= nd  # the right camera's view of the bar, shifted by every disparity


def test_nothing_ahead_of_the_drone_masks_nothing():
    assert not self_mask(bar(-0.3, 0.02), STEREO).any()  # behind the cameras


def test_the_matcher_drops_masked_pixels():
    cam = STEREO.depth()
    mask = np.zeros((cam.height, cam.width), bool)
    mask[:40] = True
    rng = np.random.default_rng(0)
    img = (rng.random((cam.height, cam.width)) * 255).astype(np.uint8)
    d = StereoMatcher(STEREO, mask=mask).depth(img, np.roll(img, -20, axis=1))
    assert np.isinf(d[:40]).all() and np.isfinite(d[40:]).any()
