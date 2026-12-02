"""The robots' real sensors, described once and used for both the Gazebo model and the processing.

Intel RealSense D435i (agv, and the Iris's stereo camera), front, tilted down:
  depth       424x240 @ 15 Hz, 87 x 58 deg, 0.3 - 10 m    (lane perception)
  infra1/2    640x480 @ 30 Hz, global shutter, 50 mm baseline (OpenVINS stereo)
  imu         200 Hz, BMI055                               (OpenVINS on the AGV only: the drones
                                                            use their flight controller's IMU)
Two Arducam OV9281 (Lacewing), front, tilted down: global-shutter mono, no depth output and no IMU
  left/right  1280x800, 110 deg horizontal (130 deg diagonal lens)   (OpenVINS stereo)
  depth       computed from the pair by stereo matching (rowpilot.stereo_depth), not rendered
Two ST VL53L8 multizone time-of-flight sensors (Lacewing), at the front corners, angled outward:
  8x8 zones, 45 x 45 deg, 0.02 - 4 m, 15 Hz       (lane centring with the stereo depth; near obstacles)
Raspberry Pi Camera Module 3, left side, level, looking at the rack (stock images).

Frames: body = FLU (x forward, y left, z up) at the drone's centre. Camera links are FLU too, with
the optical axis along +x, as Gazebo renders them.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np


@dataclass(frozen=True)
class Camera:
    name: str
    width: int
    height: int
    hfov_deg: float
    rate_hz: float
    pose: tuple[float, float, float, float, float, float]  # x y z roll pitch yaw in body FLU (pitch>0: down)
    kind: str = "camera"  # camera | depth_camera | stereo (depth computed from a camera pair, not rendered)
    pixel_format: str = "L8"
    near: float = 0.1
    far: float = 50.0
    noise_std: float = 0.0

    @property
    def fx(self) -> float:
        return (self.width / 2) / math.tan(math.radians(self.hfov_deg) / 2)

    @property
    def cx(self) -> float:
        return (self.width - 1) / 2

    @property
    def cy(self) -> float:
        return (self.height - 1) / 2


@dataclass(frozen=True)
class D435i:
    """The RealSense D435i; with other numbers, any stereo camera with depth and an IMU (the Lacewing's)."""

    mount_x: float = 0.20  # front edge of the x500 frame, clear of the body
    mount_z: float = 0.0
    tilt_deg: float = 15.0  # downwards; confirm on the real drone
    baseline: float = 0.050
    depth_size: tuple[int, int] = (424, 240)
    depth_rate: float = 15.0
    ir_size: tuple[int, int] = (640, 480)
    ir_rate: float = 30.0
    hfov_deg: float = 87.0  # infrared and depth
    imu_rate: float = 200.0
    # BMI055 continuous-time noise (per sqrt(Hz)) and bias random walks, as used in OpenVINS configs
    accel_noise_density: float = 2.0e-3
    accel_random_walk: float = 3.0e-3
    gyro_noise_density: float = 1.6e-4
    gyro_random_walk: float = 2.0e-5

    @property
    def tilt(self) -> float:
        return math.radians(self.tilt_deg)

    def ir(self, side: str) -> Camera:
        y = self.baseline / 2 if side == "left" else -self.baseline / 2  # infra1 = left imager
        return Camera(
            f"infra{1 if side == 'left' else 2}",
            *self.ir_size,
            self.hfov_deg,
            self.ir_rate,
            (self.mount_x, y, self.mount_z, 0.0, self.tilt, 0.0),
            near=0.1,
            far=50.0,
        )

    def depth(self) -> Camera:
        return Camera(
            "depth",
            *self.depth_size,
            self.hfov_deg,
            self.depth_rate,
            (self.mount_x, self.baseline / 2, self.mount_z, 0.0, self.tilt, 0.0),
            kind="depth_camera",
            pixel_format="R_FLOAT32",
            near=0.3,
            far=10.0,
            noise_std=0.01,
        )


@dataclass(frozen=True)
class OV9281Stereo:
    """Two Arducam OV9281 global-shutter mono cameras (B0224: 1/4" OV9281, 1280x800, M12 lens sold as 130 deg
    diagonal, 110 deg horizontal, 90 deg vertical; up to 60 fps at 1280x800) side by side as a stereo pair.
    No depth output and no IMU: depth comes from stereo matching (depth()), the IMU from the flight controller.

    Simulated as ideal pinhole cameras with the lens's horizontal field of view (a pinhole of 110 deg across
    1280x800 has 83 deg vertically: the real lens's barrel distortion gives it its 90; on the drone, calibrate
    it with an equidistant/fisheye model). 30 fps of the sensor's 60 at full resolution: what OpenVINS uses
    on a small board. Depth is matched on the pair halved (640x400), on the onboard computer."""

    mount_x: float = 0.0
    mount_z: float = 0.0
    tilt_deg: float = 30.0  # downwards
    baseline: float = 0.05
    ir_size: tuple[int, int] = (1280, 800)
    ir_rate: float = 30.0
    hfov_deg: float = 110.0
    depth_size: tuple[int, int] = (640, 400)  # stereo matching resolution
    depth_rate: float = 10.0  # at most; the onboard computer's speed decides
    left_name: str = "left"
    right_name: str = "right"

    @property
    def tilt(self) -> float:
        return math.radians(self.tilt_deg)

    def ir(self, side: str) -> Camera:
        y = self.baseline / 2 if side == "left" else -self.baseline / 2
        return Camera(
            self.left_name if side == "left" else self.right_name,
            *self.ir_size,
            self.hfov_deg,
            self.ir_rate,
            (self.mount_x, y, self.mount_z, 0.0, self.tilt, 0.0),
            near=0.1,  # clear of the body's own surfaces round the lens openings
            far=50.0,
        )

    def depth(self) -> Camera:
        """The depth image stereo matching gives: the left camera, at the matching resolution."""
        return Camera(
            "depth",
            *self.depth_size,
            self.hfov_deg,
            self.depth_rate,
            (self.mount_x, self.baseline / 2, self.mount_z, 0.0, self.tilt, 0.0),
            kind="stereo",
            pixel_format="R_FLOAT32",
            near=0.25,
            far=8.0,
        )


Stereo = D435i | OV9281Stereo


@dataclass(frozen=True)
class VL53L8:
    """ST VL53L8 (VL53L8CX) multizone time-of-flight sensor: 8x8 zones over 45 x 45 deg (65 deg diagonal),
    2 cm to 4 m (indoors; less in bright sunlight), 15 Hz at 8x8, 940 nm. Simulated as a lidar with one ray at
    each zone's centre (the real zone averages over its 5.6 deg), Gaussian noise of 1.5 cm. Pose in body FLU,
    its axis along +x of that pose."""

    name: str
    pose: tuple[float, float, float, float, float, float]
    zones: int = 8
    fov_deg: float = 45.0
    near: float = 0.02
    far: float = 4.0
    rate_hz: float = 15.0
    noise_std: float = 0.015

    def zone_angles(self) -> np.ndarray:
        """The zones' centre angles (rad), from one edge of the field of view to the other."""
        half = math.radians(self.fov_deg) / 2
        step = 2 * half / self.zones
        return np.linspace(-half + step / 2, half - step / 2, self.zones)


def tof_points(ranges: np.ndarray, tof: VL53L8) -> np.ndarray:
    """A VL53L8 frame (zones x zones, rows from the bottom up, columns from right to left, as Gazebo's lidar
    gives them: ranges[v * zones + h]) as (N, 3) points in body FLU. Zones without a return are dropped."""
    r = np.asarray(ranges, float).reshape(tof.zones, tof.zones)
    a = tof.zone_angles()
    v, h = np.meshgrid(a, a, indexing="ij")
    ok = np.isfinite(r) & (r > tof.near) & (r < tof.far)
    d = np.stack([np.cos(v) * np.cos(h), np.cos(v) * np.sin(h), np.sin(v)])[:, ok] * r[ok]
    x, y, z, roll, pitch, yaw = tof.pose
    return (_rot(roll, pitch, yaw) @ d + np.array([[x], [y], [z]])).T


@dataclass(frozen=True)
class PiCamera3:
    """Camera Module 3 (standard lens): 66 x 41 deg."""

    pose: tuple[float, float, float, float, float, float] = (
        0.0,
        0.16,
        0.0,
        0.0,
        0.0,
        math.pi / 2,
    )  # between the left arms

    def camera(self) -> Camera:
        return Camera("picam", 1280, 720, 66.0, 2.0, self.pose, pixel_format="R8G8B8")


@dataclass(frozen=True)
class SensorRig:
    stereo: Stereo = field(default_factory=D435i)  # the stereo camera OpenVINS uses, front, tilted down
    picam: PiCamera3 | None = field(default_factory=PiCamera3)  # None: no side camera (the Lacewing)
    tofs: tuple[VL53L8, ...] = ()  # multizone time-of-flight sensors (the Lacewing's two VL53L8s)
    # The camera's own IMU feeds OpenVINS (the AGV's D435i). False on the drones: they have no camera
    # IMU, OpenVINS uses the flight controller's (rowpilot.fc_imu).
    camera_imu: bool = True


def topic(model: str, cam: str) -> str:
    return f"/{model}/{cam}"


# ---- depth image -> lane scan ----------------------------------------------------------------


def _rot(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Rotation of a frame with FLU-style roll/pitch/yaw (pitch > 0 tilts +x down)."""
    cr, sr, cp, sp, cy, sy = (
        math.cos(roll),
        math.sin(roll),
        math.cos(pitch),
        math.sin(pitch),
        math.cos(yaw),
        math.sin(yaw),
    )
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def depth_to_lane_scan(
    depth: np.ndarray,
    cam: Camera,
    altitude: float,
    roll: float = 0.0,
    pitch: float = 0.0,
    band: tuple[float, float] = (0.6, 2.4),
    stride: int = 2,
    n_dirs: int = 96,
) -> np.ndarray:
    """Turn a depth image into the horizontal 'lane scan' the lane perception uses.

    Every pixel becomes a 3D point (camera -> body -> gravity-levelled with the drone's roll and pitch).
    Only points at rack height above the floor are kept (band, metres above ground): this drops the
    floor and what stands on it, which are not lane walls. Returns (N, 2) points, x forward, y left,
    in the levelled body frame. Gazebo depth is the distance along the optical axis (+x)."""
    half = math.radians(cam.hfov_deg) / 2 + 0.2
    return lane_scan(depth_points(depth, cam, stride), altitude, roll, pitch, band, n_dirs, half)


def depth_points(depth: np.ndarray, cam: Camera, stride: int = 2) -> np.ndarray:
    """A depth image (distance along the optical axis) as (N, 3) points in body FLU."""
    d = depth[::stride, ::stride].astype(float)
    v, u = np.mgrid[0 : depth.shape[0] : stride, 0 : depth.shape[1] : stride]
    ok = np.isfinite(d) & (d > cam.near) & (d < cam.far)
    d, u, v = d[ok], u[ok], v[ok]
    fy = cam.fx  # square pixels
    pc = np.stack([d, -(u - cam.cx) / cam.fx * d, -(v - cam.cy) / fy * d])  # camera FLU
    x, y, z, r, p, yw = cam.pose
    return (_rot(r, p, yw) @ pc + np.array([[x], [y], [z]])).T  # body FLU


def lane_scan(
    points: np.ndarray,
    altitude: float,
    roll: float = 0.0,
    pitch: float = 0.0,
    band: tuple[float, float] = (0.6, 2.4),
    n_dirs: int = 96,
    half_angle: float = math.pi / 2,
) -> np.ndarray:
    """Body-frame 3D points (from any depth sensors) -> the horizontal lane scan (see depth_to_lane_scan):
    levelled, cut to the rack band, the nearest point per direction within +-half_angle."""
    if not len(points):
        return np.empty((0, 2))
    pl = _rot(roll, pitch, 0.0) @ np.asarray(points, float).T  # levelled
    h = altitude + pl[2]
    keep = (h > band[0]) & (h < band[1])
    xy = pl[:2, keep].T
    if not len(xy):
        return xy
    # Collapse to a horizontal scan: per direction, the nearest point at any height in the band
    # (what sticks out furthest is what the drone must keep clear of). This is the same
    # kind of scan the Python simulator produces, in angle order.
    az = np.arctan2(xy[:, 1], xy[:, 0])
    rng = np.hypot(xy[:, 0], xy[:, 1])
    half = half_angle
    keep = np.abs(az) <= half
    xy, az, rng = xy[keep], az[keep], rng[keep]
    if not len(xy):
        return xy
    bins = np.clip(((az + half) / (2 * half) * n_dirs).astype(int), 0, n_dirs - 1)
    order = np.lexsort((rng, bins))
    first = np.r_[True, bins[order][1:] != bins[order][:-1]]
    return xy[order][first]


# ---- Gazebo model ----------------------------------------------------------------------------


def _in_frame(frame: tuple, pose: tuple) -> tuple[float, float, float, float, float, float]:
    """A body-frame pose (x, y, z, roll, pitch, yaw) expressed in another body-frame pose's frame."""
    Rf, Rp = _rot(*frame[3:]), _rot(*pose[3:])
    p = Rf.T @ (np.array(pose[:3]) - np.array(frame[:3]))
    R = Rf.T @ Rp
    pitch = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    roll, yaw = math.atan2(R[2, 1], R[2, 2]), math.atan2(R[1, 0], R[0, 0])
    return (*(float(v) for v in p), roll, pitch, yaw)


def _camera_sdf(cam: Camera, model: str, frame: tuple) -> str:
    pose = " ".join(f"{v:.4f}" for v in _in_frame(frame, cam.pose))
    noise = (
        f"<noise><type>gaussian</type><mean>0</mean><stddev>{cam.noise_std}</stddev></noise>" if cam.noise_std else ""
    )
    extra = (
        f"<depth_camera><clip><near>{cam.near}</near><far>{cam.far}</far></clip></depth_camera>"
        if cam.kind == "depth_camera"
        else ""
    )
    return (
        f'      <sensor name="{cam.name}" type="{cam.kind}">\n'
        f"        <pose>{pose}</pose><topic>{topic(model, cam.name)}</topic>\n"
        f"        <update_rate>{cam.rate_hz}</update_rate><always_on>1</always_on>\n"
        f"        <camera><horizontal_fov>{math.radians(cam.hfov_deg):.5f}</horizontal_fov>"
        f"<image><width>{cam.width}</width><height>{cam.height}</height><format>{cam.pixel_format}</format></image>"
        f"<clip><near>{cam.near}</near><far>{cam.far}</far></clip>{extra}{noise}</camera>\n"
        "      </sensor>\n"
    )


def _tof_sdf(tof: VL53L8, model: str, frame: tuple) -> str:
    pose = " ".join(f"{v:.4f}" for v in _in_frame(frame, tof.pose))
    a = tof.zone_angles()
    scan = (
        f"<samples>{tof.zones}</samples><resolution>1</resolution>"
        f"<min_angle>{a[0]:.5f}</min_angle><max_angle>{a[-1]:.5f}</max_angle>"
    )
    return (
        f'      <sensor name="{tof.name}" type="gpu_lidar">\n'
        f"        <pose>{pose}</pose><topic>{topic(model, tof.name)}</topic>\n"
        f"        <update_rate>{tof.rate_hz}</update_rate><always_on>1</always_on>\n"
        f"        <lidar><scan><horizontal>{scan}</horizontal><vertical>{scan}</vertical></scan>"
        f"<range><min>{tof.near}</min><max>{tof.far}</max><resolution>0.001</resolution></range>"
        f"<noise><type>gaussian</type><mean>0</mean><stddev>{tof.noise_std}</stddev></noise></lidar>\n"
        "      </sensor>\n"
    )


def _imu_sdf(d: D435i, model: str) -> str:
    def axis(sd: float, rw: float) -> str:
        return "".join(
            f'<{a}><noise type="gaussian"><mean>0</mean><stddev>{sd:.6f}</stddev>'
            f"<dynamic_bias_stddev>{rw:.6f}</dynamic_bias_stddev>"
            f"<dynamic_bias_correlation_time>400</dynamic_bias_correlation_time></noise></{a}>"
            for a in "xyz"
        )

    s = math.sqrt(d.imu_rate)  # continuous noise density -> per-sample standard deviation
    return (
        '      <sensor name="d435i_imu" type="imu">\n'
        f"        <pose>0 0 0 0 0 0</pose><topic>{topic(model, 'd435i_imu')}</topic>\n"
        f"        <update_rate>{d.imu_rate}</update_rate><always_on>1</always_on>\n"
        f"        <imu><angular_velocity>{axis(d.gyro_noise_density * s, d.gyro_random_walk)}</angular_velocity>"
        f"<linear_acceleration>{axis(d.accel_noise_density * s, d.accel_random_walk)}</linear_acceleration></imu>\n"
        "      </sensor>\n"
    )


def rig_model_sdf(
    model: str,
    base_uri: str,
    base_link: str,
    rig: SensorRig | None = None,
    note: str = "",
    sensor_mass: float = 0.1,
    sensor_visual: bool = True,
) -> str:
    """A robot model: an existing airframe model (merged in) plus the real robot's sensor rig,
    fixed to the airframe's body link. Sensor topics are /<model>/<sensor>. sensor_mass is added at
    the stereo camera (0.1 kg for an airframe that does not include the sensors' mass). sensor_visual: draw
    the D435i's box (False when the airframe's own mesh has the cameras, as the Lacewing's does)."""
    rig = rig or SensorRig()
    d = rig.stereo
    # The sensor link's origin is the stereo camera (and the D435i's IMU), tilted with it, with the mass there
    # too. Gazebo's IMU gives wrong linear accelerations while the robot rotates if the IMU sits away from
    # its link's origin (measured: ~0.3 m/s^2 sideways per rad/s of yaw), which made OpenVINS diverge
    # in every turn. Sensor poses below are relative to this link.
    frame = (d.mount_x, 0.0, d.mount_z, 0.0, d.tilt, 0.0)
    cams = [d.ir("left"), d.ir("right"), d.depth()] + ([rig.picam.camera()] if rig.picam else [])
    sensors = "".join(_camera_sdf(c, model, frame) for c in cams if c.kind != "stereo")  # stereo: computed
    sensors += "".join(_tof_sdf(t, model, frame) for t in rig.tofs)
    if rig.camera_imu:
        sensors += _imu_sdf(d, model)
    link_pose = " ".join(f"{v:.5f}" for v in frame)
    box = (
        '      <visual name="d435i">\n'
        "        <geometry><box><size>0.025 0.09 0.025</size></box></geometry>\n"
        "        <material><diffuse>0.15 0.15 0.15 1</diffuse></material></visual>\n"
        if sensor_visual
        else ""
    )
    i_s = f"{sensor_mass * 1e-3:g}"
    return f"""<?xml version="1.0" encoding="UTF-8"?>
<!-- Generated by rowpilot.sensors: edit sensors.py, not this file. {note} -->
<sdf version="1.9">
  <model name="{model}">
    <include merge="true">
      <uri>{base_uri}</uri>
    </include>
    <!-- {_rig_note(rig)} -->
    <link name="sensor_link">
      <pose relative_to="{base_link}">{link_pose}</pose>
      <inertial><mass>{sensor_mass:g}</mass>
        <inertia><ixx>{i_s}</ixx><iyy>{i_s}</iyy><izz>{i_s}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
{box}{sensors}    </link>
    <joint name="sensor_joint" type="fixed">
      <parent>{base_link}</parent>
      <child>sensor_link</child>
    </joint>
{_pose_publisher(rig)}  </model>
</sdf>
"""


def _rig_note(rig: SensorRig) -> str:
    d = rig.stereo
    cam = (
        f"Intel RealSense D435i (front, tilted {d.tilt_deg:g} deg down"
        + (", its IMU used)" if rig.camera_imu else ", no IMU used: the flight controller's)")
        if isinstance(d, D435i)
        else f"two Arducam OV9281 global-shutter mono cameras (front, tilted {d.tilt_deg:g} deg down; depth by "
        "stereo matching, IMU from the flight controller)"
    )
    tofs = f", {len(rig.tofs)} VL53L8 multizone time-of-flight sensors" if rig.tofs else ""
    return cam + tofs + (" and Raspberry Pi Camera Module 3 (left)." if rig.picam else ".")


def _pose_publisher(rig: SensorRig) -> str:
    if not rig.camera_imu:
        return ""
    return """    <!-- Exact sensor-link poses at 1 kHz: rowpilot.imu_synth computes the D435i accelerometer -->
    <plugin filename="gz-sim-pose-publisher-system" name="gz::sim::systems::PosePublisher">
      <publish_link_pose>true</publish_link_pose>
      <publish_model_pose>true</publish_model_pose>
      <publish_nested_model_pose>true</publish_nested_model_pose>
      <publish_visual_pose>false</publish_visual_pose>
      <publish_collision_pose>false</publish_collision_pose>
      <publish_sensor_pose>false</publish_sensor_pose>
      <use_pose_vector_msg>true</use_pose_vector_msg>
      <update_frequency>1000</update_frequency>
    </plugin>
"""


def rp_x500_sdf(rig: SensorRig | None = None, model: str = "rp_x500") -> str:
    """PX4: the x500 with the real drone's sensors (position from VIO, no Gazebo odometry, no GPS)."""
    return rig_model_sdf(model, "x500", "base_link", rig, "PX4 SITL.")
