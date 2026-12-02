"""The drones' localization hardware: the flight controller's IMU, the OV9281 pair, stereo depth, the boards."""

import math

import numpy as np
import pytest

from rowpilot.board import BOARDS, fastest_cpus
from rowpilot.fc_imu import ClockOffset, to_flu
from rowpilot.openvins_config import R_OPT_FLU, camera_imu_spec, fc_imu_spec, imu_yaml, imucam_yaml, t_cam_imu
from rowpilot.sensors import D435i, OV9281Stereo, SensorRig, rig_model_sdf


def test_flight_controller_imu_frd_to_flu():
    acc, gyro = to_flu((0.1, 0.2, -9.8), (0.01, 0.02, 0.03))  # level and still: FRD z down measures -g
    assert acc == pytest.approx([0.1, -0.2, 9.8]) and gyro == pytest.approx([0.01, -0.02, -0.03])


def test_clock_offset_is_the_smallest_difference_then_held():
    off = ClockOffset(settle=3)
    for sim, fc in ((12.004, 2.0), (12.0105, 2.01), (12.0207, 2.02)):  # 4, 0.5, 0.7 ms late
        off.update(sim, fc)
    assert off.ready and off(3.0) == pytest.approx(13.0005)
    off.update(100.0, 3.0)  # held once settled
    assert off(3.0) == pytest.approx(13.0005)


def test_t_cam_imu_maps_the_camera_centre_to_zero_and_the_view_axis_to_z():
    stereo = OV9281Stereo(mount_x=0.09, mount_z=0.02, tilt_deg=30.0, baseline=0.05)
    imu = fc_imu_spec("rp_lacewing", (0.0, 0.0, 0.04))
    left = stereo.ir("left")
    T = t_cam_imu(left, imu)
    centre_in_imu = np.array([0.09, 0.025, 0.02 - 0.04, 1.0])  # the left camera, in the (level) IMU frame
    assert T @ centre_in_imu == pytest.approx([0, 0, 0, 1], abs=1e-12)
    ahead = centre_in_imu[:3] + np.array([math.cos(stereo.tilt), 0.0, -math.sin(stereo.tilt)])  # 30 deg down
    assert T[:3, :3] @ ahead + T[:3, 3] == pytest.approx([0, 0, 1], abs=1e-12)  # optical z


def test_camera_imu_on_the_d435i_link_is_the_old_transform():
    d = D435i()
    T = t_cam_imu(d.ir("right"), camera_imu_spec("rp_agv", d))
    assert T[:3, :3] == pytest.approx(R_OPT_FLU)
    assert T[:3, 3] == pytest.approx(-R_OPT_FLU @ np.array([0.0, -d.baseline / 2, 0.0]))


def test_openvins_files_name_the_imu_and_cameras():
    stereo = OV9281Stereo()
    imu = fc_imu_spec("rp_lacewing", (0.0, 0.0, 0.0))
    assert "rostopic: /rp_lacewing/fc_imu" in imu_yaml(imu) and "update_rate: 200" in imu_yaml(imu)
    cams = imucam_yaml(stereo, imu, "rp_lacewing")
    assert "/rp_lacewing/left" in cams and "/rp_lacewing/right" in cams and "resolution: [1280, 800]" in cams


def test_ov9281_pair_from_its_spec_without_depth_or_imu():
    s = OV9281Stereo(baseline=0.05)
    left, right = s.ir("left"), s.ir("right")
    assert (left.width, left.height, left.hfov_deg) == (1280, 800, 110.0)
    assert left.pose[1] - right.pose[1] == pytest.approx(0.05)
    assert s.depth().kind == "stereo" and (s.depth().width, s.depth().height) == (640, 400)
    sdf = rig_model_sdf("m", "model://x", "base_link", SensorRig(stereo=s, picam=None, camera_imu=False))
    assert 'name="left"' in sdf and 'name="right"' in sdf
    assert "depth_camera" not in sdf and 'type="imu"' not in sdf  # nothing rendered that the cameras lack


def test_stereo_matching_recovers_depth():
    cv2 = pytest.importorskip("cv2")
    from rowpilot.stereo_depth import StereoMatcher

    s = OV9281Stereo(baseline=0.05)
    m = StereoMatcher(s, threads=1)
    cam = m.cam
    true_depth = 0.8
    disp = cam.fx * s.baseline / true_depth  # ~14 px at 640 wide
    rng = np.random.default_rng(0)
    tex = cv2.GaussianBlur((rng.random((cam.height, cam.width + 64)) * 255).astype(np.uint8), (3, 3), 0)
    left = tex[:, 32 : 32 + cam.width].copy()
    # the right camera sees everything shifted left by the disparity
    right = cv2.warpAffine(tex, np.float32([[1, 0, -disp], [0, 1, 0]]), (tex.shape[1], tex.shape[0]))
    right = right[:, 32 : 32 + cam.width].copy()
    d = m.depth(left, right)
    centre = d[100:300, 200:500]
    assert np.isfinite(centre).mean() > 0.9
    assert np.median(centre[np.isfinite(centre)]) == pytest.approx(true_depth, rel=0.03)
    assert np.isinf(d[:, : m.nd]).all()  # the left edge has no match
    full = m.depth(cv2.resize(left, (1280, 800)), cv2.resize(right, (1280, 800)))  # full-size images are halved
    assert full.shape == (400, 640)


def test_stereo_matching_drops_its_saturated_matches():
    """Where the matcher settles on the end of its search range it reports a false surface at its nearest
    depth (seen in Gazebo: a band at 0.25 m across the top of the image, which stopped the drone)."""
    pytest.importorskip("cv2")
    from rowpilot.stereo_depth import StereoMatcher

    m = StereoMatcher(OV9281Stereo(baseline=0.05), threads=1)
    w, h = m.cam.width, m.cam.height
    disp = np.full((h, w), 16.0 * (m.nd - 1), np.int16)  # fixed point: the largest disparity everywhere
    disp[:, w // 2 :] = 16 * 20  # a real surface on the right half
    band = int(16 * m.cam.fx * 0.05 / 0.27)  # the false band reaches out to ~0.27 m
    disp[:10, w // 2 :] = band
    m.sgbm = type("Fake", (), {"compute": lambda self, a, b: disp})()
    d = m.depth(np.zeros((h, w), np.uint8), np.zeros((h, w), np.uint8))
    assert np.isinf(d[:, m.nd : w // 2]).all() and np.isinf(d[:10, w // 2 :]).all()
    assert np.isfinite(d[10:, w // 2 :]).all()


def test_boards_are_slower_than_the_pc_and_cubie_slower_than_pi():
    pi, cubie = BOARDS["pi5"], BOARDS["cubie_a7z"]
    assert (pi.big_cores, cubie.big_cores) == (4, 2)
    assert 1.0 < pi.slowdown(2900) < cubie.slowdown(2900)
    assert cubie.slowdown(500) == 1.0  # never faster than the PC


def test_fastest_cpus_one_per_core_fastest_first(tmp_path):
    for cpu, core, khz in ((0, 0, 5600), (1, 0, 5600), (2, 1, 5800), (3, 1, 5800), (4, 2, 4100), (5, 3, 5600)):
        d = tmp_path / f"cpu{cpu}"
        (d / "topology").mkdir(parents=True)
        (d / "cpufreq").mkdir()
        (d / "topology/physical_package_id").write_text("0")
        (d / "topology/core_id").write_text(str(core))
        (d / "cpufreq/cpuinfo_max_freq").write_text(str(khz * 1000))
    assert fastest_cpus(2, tmp_path) == [2, 5]  # the 5.8 GHz core, then a 5.6 GHz one other than CPU 0
    assert fastest_cpus(4, tmp_path) == [0, 2, 4, 5]  # all cores, one thread each
