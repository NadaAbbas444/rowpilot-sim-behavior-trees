import math

import numpy as np
import pytest
import yaml

from rowpilot.openvins_config import fc_imu_spec, t_cam_imu, write_openvins_config
from rowpilot.record_asl import (
    AslRecorder,
    camera_sensor_yaml,
    dedupe_sorted,
    imu_ground_truth,
    imu_sensor_yaml,
    read_openvins_calibration,
    stamp_ns,
    write_calibration,
)
from rowpilot.sensors import D435i, _rot
from rowpilot.vio_link import make_T, quat_to_rot, rot_to_quat

D = D435i()
IMU = fc_imu_spec("rp_iris", (0.001, -0.0007, 0.0377))


@pytest.fixture
def ov_config(tmp_path):
    write_openvins_config(tmp_path / "ov", D, IMU, "rp_iris")
    return tmp_path / "ov" / "estimator_config.yaml"


def euroc_T_BS(text: str) -> np.ndarray:
    t = yaml.safe_load(text)["T_BS"]
    assert (t["rows"], t["cols"]) == (4, 4)
    return np.array(t["data"], float).reshape(4, 4)  # row-major, as EuRoC


def test_stamp_ns_is_exact():
    assert stamp_ns(1403636579, 763555584) == 1403636579763555584


def test_calibration_matches_the_generated_openvins_config(ov_config):
    cams, imu = read_openvins_calibration(ov_config)
    assert len(cams) == 2
    for side, cam in zip(("left", "right"), cams, strict=True):
        expected = np.linalg.inv(t_cam_imu(D.ir(side), IMU))  # camera -> IMU
        assert cam.T_imu_cam == pytest.approx(expected, abs=1e-6)
        assert cam.resolution == D.ir_size
    assert imu.rate_hz == 200.0
    assert imu.gyro_noise_density == pytest.approx(IMU.gyro_noise_density * 1.5, rel=1e-4)


def test_camera_sensor_yaml_is_euroc_and_sensor_to_body(ov_config):
    cams, _ = read_openvins_calibration(ov_config)
    text = camera_sensor_yaml("cam0", cams[0], 30.0)
    T_BS = euroc_T_BS(text)
    assert T_BS == pytest.approx(cams[0].T_imu_cam, abs=1e-9)
    R = T_BS[:3, :3]
    assert R.T @ R == pytest.approx(np.eye(3), abs=1e-6)
    y = yaml.safe_load(text)
    assert y["distortion_model"] == "radial-tangential"
    assert y["resolution"] == list(D.ir_size)
    # The optical axis (camera z) points forward and 15 deg down in the IMU (FLU) frame.
    z_in_imu = R @ np.array([0.0, 0.0, 1.0])
    assert z_in_imu[0] == pytest.approx(math.cos(D.tilt), abs=1e-5)
    assert z_in_imu[2] == pytest.approx(-math.sin(D.tilt), abs=1e-5)


def test_stereo_baseline_from_the_two_T_BS(ov_config):
    cams, _ = read_openvins_calibration(ov_config)
    T0, T1 = (euroc_T_BS(camera_sensor_yaml(f"cam{i}", c, 30.0)) for i, c in enumerate(cams))
    T_C0_C1 = np.linalg.inv(T0) @ T1
    # cam1 sits 50 mm to the right of cam0: +x in cam0's optical frame.
    assert T_C0_C1[:3, 3] == pytest.approx([D.baseline, 0.0, 0.0], abs=1e-6)


def test_imu_sensor_yaml(ov_config):
    _, imu = read_openvins_calibration(ov_config)
    y = yaml.safe_load(imu_sensor_yaml(imu, "/rp_iris/fc_imu"))
    assert np.array(y["T_BS"]["data"]).reshape(4, 4) == pytest.approx(np.eye(4))
    assert y["rate_hz"] == 200
    assert y["accelerometer_noise_density"] == pytest.approx(imu.accel_noise_density)


def test_ground_truth_is_the_imu_frame_with_its_velocity():
    # Body flying along x at 1 m/s and yawing at 0.5 rad/s; IMU 10 cm ahead and 5 cm up, pitched 0.2 rad.
    imu_pose = (0.10, 0.0, 0.05, 0.0, 0.2, 0.0)
    T_B_I = make_T(_rot(*imu_pose[3:]), imu_pose[:3])
    t = np.arange(0, 2.0, 0.001)
    t_ns = (1_000_000_000_000 + t * 1e9).astype(np.int64)
    yaw = 0.5 * t
    p_MB = np.column_stack([t, np.zeros_like(t), np.full_like(t, 1.5)])
    q_MB = np.array([rot_to_quat(_rot(0, 0, a)) for a in yaw])
    rows = imu_ground_truth(t_ns, p_MB, q_MB, T_B_I)

    assert rows.shape == (len(t), 17)
    assert rows[:, 0].astype(np.int64)[5] == t_ns[5]
    for i in (0, 700, 1500):
        T_M_I = make_T(_rot(0, 0, yaw[i]), p_MB[i]) @ T_B_I
        assert rows[i, 1:4] == pytest.approx(T_M_I[:3, 3], abs=1e-9)
        assert quat_to_rot(*rows[i, 4:8]) == pytest.approx(T_M_I[:3, :3], abs=1e-9)
        assert rows[i, 4] >= 0
    # v_I = v_B + w x (R r): forward 1 m/s plus the lever arm swinging round at 0.5 rad/s.
    i = 1000
    r = _rot(0, 0, yaw[i]) @ np.array(imu_pose[:3])
    v_expected = np.array([1.0, 0.0, 0.0]) + np.cross([0, 0, 0.5], r)
    assert rows[i, 8:11] == pytest.approx(v_expected, abs=1e-5)
    assert np.all(rows[:, 11:] == 0)


def test_dedupe_sorted_keeps_first_and_sorts():
    t, a = dedupe_sorted([30, 10, 20, 20], ["c", "a", "b1", "b2"])
    assert list(t) == [10, 20, 30]
    assert list(a) == ["a", "b1", "c"]


def test_recorder_writes_a_dataset_navstack_and_euroc_readers_accept(tmp_path, ov_config):
    out = tmp_path / "rec"
    write_calibration(out, ov_config, "/rp_iris/fc_imu", 30.0)
    rec = AslRecorder(out, ["infra1", "infra2"], make_T(np.eye(3), IMU.pose[:3]))
    img = np.full((480, 640), 128, np.uint8)
    t0 = 5_000_000_000
    for k in (2, 0, 1):  # images may arrive out of order
        for cam in (0, 1):
            rec.add_image(cam, t0 + k * 33_333_333, img)
    for k in range(10):
        rec.add_imu(t0 + k * 5_000_000, (0.0, 0.0, 0.01), (0.0, 0.0, 9.81))
    rec.add_imu(t0, (0, 0, 0), (0, 0, 0))  # out of order: dropped
    for k in range(5):
        rec.add_truth(t0 + k * 1_000_000, (0.0, 0.0, 0.2), (1.0, 0.0, 0.0, 0.0))
    rec.add_truth(t0, (9.0, 9.0, 9.0), (1.0, 0.0, 0.0, 0.0))  # duplicate stamp: the first is kept
    summary = rec.close()
    rec.add_imu(t0 + 10**9, (0, 0, 0), (0, 0, 0))  # after close: ignored, no error

    assert summary["images"] == {"cam0": 3, "cam1": 3}
    assert summary["image_drops"] == 0
    assert summary["imu_samples"] == 10 and summary["imu_out_of_order_dropped"] == 1
    assert summary["truth_samples"] == 5
    mav0 = out / "mav0"
    stamps = [int(row.split(",")[0]) for row in (mav0 / "cam0" / "data.csv").read_text().splitlines()[1:]]
    assert stamps == sorted(stamps) and len(stamps) == 3
    for s in stamps:
        assert (mav0 / "cam0" / "data" / f"{s}.png").exists()
    gt = np.loadtxt(mav0 / "state_groundtruth_estimate0" / "data.csv", delimiter=",", comments="#")
    assert gt.shape == (5, 17)
    assert gt[0, 1:4] == pytest.approx([IMU.pose[0], IMU.pose[1], 0.2 + IMU.pose[2]])
    for f in ("cam0/sensor.yaml", "cam1/sensor.yaml", "imu0/sensor.yaml"):
        assert (mav0 / f).exists()
    assert (out / "openvins" / "estimator_config.yaml").exists()


def test_imu_pose_comes_from_the_vehicle():
    from rowpilot.robots import profile

    ff = profile("iris")
    assert ff.imu_pose() == (*ff.vehicle().fc_imu_xyz, 0.0, 0.0, 0.0)


def test_lacewing_imu_pose_matches_its_openvins_config():
    """A vehicle hook places the IMU at the airframe's centre of mass: IMU_POSE must agree with the config."""
    from pathlib import Path

    from rowpilot.openvins_config import R_OPT_FLU
    from rowpilot.robots import profile

    p = profile("lacewing")
    cfg = Path("build/gz/openvins_lacewing/estimator_config.yaml")
    if p.unavailable() or not cfg.exists():
        pytest.skip("Lacewing files not on this machine")
    cams, _ = read_openvins_calibration(cfg)
    cam = p.vehicle().rig.stereo.ir("left")
    T_B_C = make_T(_rot(*cam.pose[3:]) @ R_OPT_FLU.T, cam.pose[:3])
    T_B_I = T_B_C @ np.linalg.inv(cams[0].T_imu_cam)
    assert T_B_I[:3, 3] == pytest.approx(p.imu_pose()[:3], abs=1e-5)
    assert T_B_I[:3, :3] == pytest.approx(np.eye(3), abs=1e-5)
