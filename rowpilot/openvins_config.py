"""OpenVINS configuration, generated from the same sensor description as the robot's model.

Writes the three files OpenVINS reads: estimator_config.yaml, kalibr_imu_chain.yaml and
kalibr_imucam_chain.yaml (Kalibr format). On the real robot, replace the camera intrinsics and
T_cam_imu with a Kalibr calibration of its cameras and IMU; the estimator settings stay.

The IMU is the flight controller's on the drones (ArduPilot's, at the airframe's centre of mass, level:
rowpilot.fc_imu relays it), the D435i's own on the AGV (camera_imu_spec). Frames: IMU = FLU at its
pose on the body. Camera optical frames: x right, y down, z forward. T_cam_imu maps IMU coordinates into
a camera's optical frame.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .sensors import Camera, D435i, Stereo, _rot

# optical (x right, y down, z forward) <- link FLU (x forward, y left, z up)
R_OPT_FLU = np.array([[0.0, -1.0, 0.0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]])


@dataclass(frozen=True)
class ImuSpec:
    """The IMU OpenVINS uses: where it is on the body (x y z roll pitch yaw, FLU), its gz topic, its rate and
    continuous-time noise (per sqrt(Hz)) and bias random walks."""

    pose: tuple[float, float, float, float, float, float]
    topic: str
    rate_hz: float = 200.0
    # A MEMS IMU on a multirotor's flight controller, with motor vibration: BMI055-class figures, which are
    # conservative for the ICM-4xxxx parts flight controllers carry.
    accel_noise_density: float = 2.0e-3
    accel_random_walk: float = 3.0e-3
    gyro_noise_density: float = 1.6e-4
    gyro_random_walk: float = 2.0e-5


def fc_imu_spec(model: str, xyz: tuple[float, float, float]) -> ImuSpec:
    """The flight controller's IMU (ArduPilot's), level at xyz on the body, relayed at 200 Hz."""
    return ImuSpec((*xyz, 0.0, 0.0, 0.0), f"/{model}/fc_imu")


def camera_imu_spec(model: str, d: D435i) -> ImuSpec:
    """The D435i's own IMU (the AGV), at the D435i link, with its accelerometer from rowpilot.imu_synth."""
    return ImuSpec(
        (d.mount_x, 0.0, d.mount_z, 0.0, d.tilt, 0.0),
        f"/{model}/d435i_imu_kin",
        d.imu_rate,
        d.accel_noise_density,
        d.accel_random_walk,
        d.gyro_noise_density,
        d.gyro_random_walk,
    )


def _T(pose) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = _rot(*pose[3:]), pose[:3]
    return T


def t_cam_imu(cam: Camera, imu: ImuSpec) -> np.ndarray:
    """4x4 transform IMU -> camera optical frame, both placed on the body."""
    T_B_C = _T(cam.pose)
    T_B_C[:3, :3] = T_B_C[:3, :3] @ R_OPT_FLU.T  # the optical frame in the body
    return np.linalg.inv(T_B_C) @ _T(imu.pose)


def _mat(rows: np.ndarray, indent: str = "    ") -> str:
    return "\n".join(f"{indent}- [{', '.join(f'{v:.6f}' for v in r)}]" for r in rows)


def imucam_yaml(d: Stereo, imu: ImuSpec, model: str = "rp_x500") -> str:
    out = ["%YAML:1.0", ""]
    for i, side in enumerate(("left", "right")):
        cam = d.ir(side)
        out += [
            f"cam{i}:",
            "  T_cam_imu:",
            _mat(t_cam_imu(cam, imu)),
            f"  cam_overlaps: [{1 - i}]",
            "  camera_model: pinhole",
            "  distortion_coeffs: [0.0, 0.0, 0.0, 0.0]",
            "  distortion_model: radtan",
            f"  intrinsics: [{cam.fx:.4f}, {cam.fx:.4f}, {cam.cx:.4f}, {cam.cy:.4f}]",
            f"  resolution: [{cam.width}, {cam.height}]",
            f"  rostopic: /{model}/{cam.name}",
            "  timeshift_cam_imu: 0.0",
            "",
        ]
    return "\n".join(out)


def imu_yaml(imu: ImuSpec) -> str:
    eye3 = _mat(np.eye(3))
    zero3 = _mat(np.zeros((3, 3)))
    return f"""%YAML:1.0

imu0:
  T_i_b:
{_mat(np.eye(4))}
  # inflated as recommended for real sensors (white noise x2, random walk x10 would be the usual
  # margin; here x1.5 / x2)
  accelerometer_noise_density: {imu.accel_noise_density * 1.5:.6f}
  accelerometer_random_walk: {imu.accel_random_walk * 2:.6f}
  gyroscope_noise_density: {imu.gyro_noise_density * 1.5:.7f}
  gyroscope_random_walk: {imu.gyro_random_walk * 2:.7f}
  rostopic: {imu.topic}
  time_offset: 0.0
  update_rate: {imu.rate_hz:.0f}
  model: "kalibr"
  Tw:
{eye3}
  R_IMUtoGYRO:
{eye3}
  Ta:
{eye3}
  R_IMUtoACC:
{eye3}
  Tg:
{zero3}
"""


ESTIMATOR = """%YAML:1.0

verbosity: "INFO"
use_fej: true
integration: "rk4"
use_stereo: true
max_cameras: 2
calib_cam_extrinsics: false
calib_cam_intrinsics: false
calib_cam_timeoffset: false
calib_imu_intrinsics: false
calib_imu_g_sensitivity: false
max_clones: 11
max_slam: 50
max_slam_in_update: 25
max_msckf_in_update: 40
dt_slam_delay: 1
gravity_mag: 9.80665
feat_rep_msckf: "GLOBAL_3D"
feat_rep_slam: "ANCHORED_MSCKF_INVERSE_DEPTH"
feat_rep_aruco: "ANCHORED_MSCKF_INVERSE_DEPTH"

# Zero-velocity updates: the drone sits still on the ground before take-off. This also lets
# OpenVINS initialise while standing still (PX4/ArduPilot need a position before arming).
# Only until it first moves: hovering or creeping along a lane, the image hardly changes, the
# disparity test passes and ZUPT would clamp the velocity of a drone that is not standing still.
try_zupt: true
zupt_chi2_multipler: 0
zupt_max_velocity: 0.1
zupt_noise_multiplier: 10
zupt_max_disparity: 0.5
zupt_only_at_beginning: true

init_window_time: 2.0
init_imu_thresh: 1.0
init_max_disparity: 2.0
init_max_features: 50
init_dyn_use: false
init_dyn_mle_opt_calib: false
init_dyn_mle_max_iter: 50
init_dyn_mle_max_time: 0.05
init_dyn_mle_max_threads: 2
init_dyn_num_pose: 6
init_dyn_min_deg: 10.0
init_dyn_inflation_ori: 10
init_dyn_inflation_vel: 100
init_dyn_inflation_bg: 10
init_dyn_inflation_ba: 100
init_dyn_min_rec_cond: 1e-12
init_dyn_bias_g: [0.0, 0.0, 0.0]
init_dyn_bias_a: [0.0, 0.0, 0.0]

record_timing_information: false
record_timing_filepath: "/tmp/ov_timing.txt"
save_total_state: false
filepath_est: "/tmp/ov_estimate.txt"
filepath_std: "/tmp/ov_estimate_std.txt"
filepath_gt: "/tmp/ov_groundtruth.txt"

use_klt: true
num_pts: 150
fast_threshold: 20
grid_x: 5
grid_y: 5
min_px_dist: 15
knn_ratio: 0.70
track_frequency: 31.0
downsample_cameras: false
num_opencv_threads: 2
histogram_method: "HISTOGRAM"

use_aruco: false
num_aruco: 1024
downsize_aruco: true

up_msckf_sigma_px: 1
up_msckf_chi2_multipler: 1
up_slam_sigma_px: 1
up_slam_chi2_multipler: 1
up_aruco_sigma_px: 1
up_aruco_chi2_multipler: 1

use_mask: false
relative_config_imu: "kalibr_imu_chain.yaml"
relative_config_imucam: "kalibr_imucam_chain.yaml"
"""


def write_openvins_config(
    out_dir: Path, d: Stereo, imu: ImuSpec, model: str = "rp_x500", downsample: bool = False
) -> Path:
    """downsample: OpenVINS tracks on the images halved (for large images on a small onboard computer)."""
    out_dir.mkdir(parents=True, exist_ok=True)
    est = ESTIMATOR.replace("downsample_cameras: false", f"downsample_cameras: {str(downsample).lower()}")
    (out_dir / "estimator_config.yaml").write_text(est)
    (out_dir / "kalibr_imu_chain.yaml").write_text(imu_yaml(imu))
    (out_dir / "kalibr_imucam_chain.yaml").write_text(imucam_yaml(d, imu, model))
    return out_dir / "estimator_config.yaml"
