"""Record a simulated flight as a EuRoC MAV dataset (ASL folder format), for offline VIO evaluation.

Subscribes to what the localization sees (the stereo pair and the IMU OpenVINS uses) and to Gazebo's
ground truth, and writes the layout of the EuRoC MAV datasets (Burri et al., IJRR 2016), so any tool that
reads EuRoC (OpenVINS's, ORB-SLAM3's, navstack's) replays the flight unchanged:

    <out>/mav0/cam0/data.csv, cam0/data/<t_ns>.png, cam0/sensor.yaml     left camera
    <out>/mav0/cam1/...                                                   right camera
    <out>/mav0/imu0/data.csv, imu0/sensor.yaml                            the IMU OpenVINS uses
    <out>/mav0/state_groundtruth_estimate0/data.csv                       true IMU pose and velocity
    <out>/openvins/                                                       the OpenVINS config of the run
    <out>/recording.json                                                  counts, drops, frames, times

Frames and time, as in EuRoC: the body frame is the IMU frame; each sensor.yaml's T_BS maps that sensor's
frame into the IMU frame; ground truth is the IMU's pose in the warehouse frame M (ENU, gravity-aligned,
z up). Timestamps are the simulation clock in integer nanoseconds, from each message's header. The
ground truth is Gazebo's pose of the model (the body frame B) composed with where the IMU is on the body
(imu_pose: x y z roll pitch yaw, FLU), velocity from its positions, biases written as zero (not
simulated as such).

    python -m rowpilot.record_asl --out runs/asl/one_lane --prefix /rp_iris --cams infra1 infra2 \
        --imu-topic /rp_iris/fc_imu --imu-pose 0 0 0 0 0 0 \
        --openvins-config build/gz/openvins_iris/estimator_config.yaml [--model rp_iris]

Stops on Ctrl+C or SIGTERM (the run scripts' stop) and then writes the ground truth and recording.json.
"""

from __future__ import annotations

import argparse
import json
import queue
import shutil
import signal
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import yaml

from .sensors import _rot
from .vio_link import make_T, quat_to_rot, rot_to_quat

# ---------------------------------------------------------------------------------------------
# Pure parts (no Gazebo): calibration files, ground truth, CSV layout. Tested in tests/test_record_asl.py.
# ---------------------------------------------------------------------------------------------


def stamp_ns(sec: int, nsec: int) -> int:
    return int(sec) * 1_000_000_000 + int(nsec)


def load_kalibr(path: Path) -> dict:
    """An OpenCV-style YAML file as Kalibr and OpenVINS write it (the '%YAML:1.0' line is not YAML 1.1)."""
    text = path.read_text()
    if text.startswith("%YAML:1.0"):
        text = text.split("\n", 1)[1]
    return yaml.safe_load(text)


@dataclass(frozen=True)
class CameraCalib:
    T_imu_cam: np.ndarray  # camera optical frame -> IMU frame
    intrinsics: tuple[float, float, float, float]  # fu fv cu cv
    resolution: tuple[int, int]
    distortion_model: str
    distortion: tuple[float, ...]


@dataclass(frozen=True)
class ImuCalib:
    rate_hz: float
    accel_noise_density: float
    accel_random_walk: float
    gyro_noise_density: float
    gyro_random_walk: float


def read_openvins_calibration(estimator_config: Path) -> tuple[list[CameraCalib], ImuCalib]:
    """The cameras and IMU from the Kalibr files next to an OpenVINS estimator_config.yaml."""
    est = load_kalibr(estimator_config)
    imucam = load_kalibr(estimator_config.parent / est["relative_config_imucam"])
    imu = load_kalibr(estimator_config.parent / est["relative_config_imu"])["imu0"]
    cams = []
    for k in sorted(c for c in imucam if c.startswith("cam")):
        c = imucam[k]
        if "T_imu_cam" in c:
            T = np.array(c["T_imu_cam"], float)
        else:  # Kalibr's own key (RowPilot writes this one): IMU -> camera
            T = np.linalg.inv(np.array(c["T_cam_imu"], float))
        cams.append(
            CameraCalib(
                T, tuple(c["intrinsics"]), tuple(c["resolution"]), c["distortion_model"], tuple(c["distortion_coeffs"])
            )
        )
    return cams, ImuCalib(
        float(imu["update_rate"]),
        float(imu["accelerometer_noise_density"]),
        float(imu["accelerometer_random_walk"]),
        float(imu["gyroscope_noise_density"]),
        float(imu["gyroscope_random_walk"]),
    )


def _T_BS_block(T: np.ndarray) -> str:
    rows = [", ".join(f"{v:.12g}" for v in T[r]) for r in range(4)]
    return "T_BS:\n  cols: 4\n  rows: 4\n  data: [" + ",\n         ".join(rows) + "]\n"


EUROC_DISTORTION = {"radtan": "radial-tangential", "equidistant": "equidistant"}


def camera_sensor_yaml(name: str, cam: CameraCalib, rate_hz: float) -> str:
    """EuRoC's cam*/sensor.yaml. T_BS is the camera in the body frame, and the body frame is the IMU's."""
    return (
        "# General sensor definitions.\n"
        "sensor_type: camera\n"
        f"comment: rowpilot simulated {name}\n\n"
        "# Sensor extrinsics wrt. the body-frame.\n" + _T_BS_block(cam.T_imu_cam) + "\n# Camera specific definitions.\n"
        f"rate_hz: {rate_hz:g}\n"
        f"resolution: [{cam.resolution[0]}, {cam.resolution[1]}]\n"
        "camera_model: pinhole\n"
        f"intrinsics: [{', '.join(f'{v:.6f}' for v in cam.intrinsics)}] #fu, fv, cu, cv\n"
        f"distortion_model: {EUROC_DISTORTION.get(cam.distortion_model, cam.distortion_model)}\n"
        f"distortion_coefficients: [{', '.join(f'{v:g}' for v in cam.distortion)}]\n"
    )


def imu_sensor_yaml(imu: ImuCalib, topic: str) -> str:
    """EuRoC's imu0/sensor.yaml: the body frame itself (identity), continuous-time noise densities.

    These are the values OpenVINS was configured with for the run (RowPilot inflates the simulated IMU's
    figures there as for a real sensor), so a replay sees the same noise model as the live filter."""
    return (
        "sensor_type: imu\n"
        f"comment: rowpilot simulated IMU ({topic})\n\n" + _T_BS_block(np.eye(4)) + f"rate_hz: {imu.rate_hz:g}\n\n"
        f"gyroscope_noise_density: {imu.gyro_noise_density:.6g}\n"
        f"gyroscope_random_walk: {imu.gyro_random_walk:.6g}\n"
        f"accelerometer_noise_density: {imu.accel_noise_density:.6g}\n"
        f"accelerometer_random_walk: {imu.accel_random_walk:.6g}\n"
    )


def imu_ground_truth(t_ns: np.ndarray, p_MB: np.ndarray, q_MB_wxyz: np.ndarray, T_B_I: np.ndarray) -> np.ndarray:
    """Body poses in the map -> EuRoC ground-truth rows for the IMU frame.

    Returns (N, 17): t_ns, p_RS_R (3), q_RS (w x y z), v_RS_R (3), b_w (3), b_a (3). The velocity is the
    time derivative of the IMU position (central differences); the biases are zero."""
    t_ns = np.asarray(t_ns, np.int64)
    n = len(t_ns)
    out = np.zeros((n, 17))
    out[:, 0] = t_ns
    p_MI = np.empty((n, 3))
    for i in range(n):
        T_M_I = make_T(quat_to_rot(*q_MB_wxyz[i]), p_MB[i]) @ T_B_I
        p_MI[i] = T_M_I[:3, 3]
        w, x, y, z = rot_to_quat(T_M_I[:3, :3])
        if w < 0:  # one hemisphere, so consecutive quaternions stay close
            w, x, y, z = -w, -x, -y, -z
        out[i, 4:8] = (w, x, y, z)
    out[:, 1:4] = p_MI
    if n >= 2:
        t = (t_ns - t_ns[0]).astype(float) * 1e-9
        out[:, 8:11] = np.gradient(p_MI, t, axis=0)
    return out


def write_groundtruth_csv(path: Path, rows: np.ndarray) -> None:
    header = (
        "#timestamp, p_RS_R_x [m], p_RS_R_y [m], p_RS_R_z [m], q_RS_w [], q_RS_x [], q_RS_y [], q_RS_z [], "
        "v_RS_R_x [m s^-1], v_RS_R_y [m s^-1], v_RS_R_z [m s^-1], b_w_RS_S_x [rad s^-1], b_w_RS_S_y [rad s^-1], "
        "b_w_RS_S_z [rad s^-1], b_a_RS_S_x [m s^-2], b_a_RS_S_y [m s^-2], b_a_RS_S_z [m s^-2]"
    )
    with open(path, "w") as f:
        f.write(header + "\n")
        for r in rows:
            f.write(f"{int(r[0])}," + ",".join(f"{v:.9f}" for v in r[1:]) + "\n")


def dedupe_sorted(t_ns: list[int], *cols: list) -> tuple:
    """Sort by time and keep the first sample of each timestamp (EuRoC readers want strictly increasing)."""
    order = np.argsort(np.asarray(t_ns, np.int64), kind="stable")
    t = np.asarray(t_ns, np.int64)[order]
    keep = np.concatenate([[True], np.diff(t) > 0]) if len(t) else np.zeros(0, bool)
    return (t[keep],) + tuple(np.asarray(c)[order][keep] for c in cols)


# ---------------------------------------------------------------------------------------------
# The recorder
# ---------------------------------------------------------------------------------------------


@dataclass
class Counters:
    images: dict = field(default_factory=dict)  # camera -> written
    image_drops: int = 0
    imu: int = 0
    imu_out_of_order: int = 0
    truth: int = 0


class AslRecorder:
    """Writes images on a worker thread (PNG encoding must not hold up the gz callbacks), the IMU as it
    comes, and keeps the ground truth in memory until close() (its velocity needs the whole trajectory)."""

    def __init__(
        self, out: Path, cams: list[str], T_B_I: np.ndarray, queue_size: int = 600, png_level: int = 1, workers: int = 3
    ):
        self.root = out / "mav0"
        self.cams = cams
        self.T_B_I = T_B_I
        self.png_level = png_level
        self.counts = Counters(images={f"cam{i}": 0 for i in range(len(cams))})
        self._q: queue.Queue = queue.Queue(maxsize=queue_size)
        self._csv = {}
        for i in range(len(cams)):
            d = self.root / f"cam{i}" / "data"
            d.mkdir(parents=True, exist_ok=True)
            self._csv[i] = open(self.root / f"cam{i}" / "data.csv", "w")
            self._csv[i].write("#timestamp [ns],filename\n")
        (self.root / "imu0").mkdir(parents=True, exist_ok=True)
        (self.root / "state_groundtruth_estimate0").mkdir(parents=True, exist_ok=True)
        self._imu = open(self.root / "imu0" / "data.csv", "w")
        self._imu.write(
            "#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],"
            "a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n"
        )
        self._last_imu_ns = -1
        self._truth_t: list[int] = []
        self._truth_p: list[tuple] = []
        self._truth_q: list[tuple] = []
        self._lock = threading.Lock()
        self.closed = False  # callbacks can still arrive while closing: they are ignored
        self.first_ns: int | None = None
        self.last_ns: int | None = None
        # Several encoders: a 1280x800 pair at 30 Hz is ~60 PNGs a second.
        self._workers = [threading.Thread(target=self._write_images, daemon=True) for _ in range(max(1, workers))]
        for w in self._workers:
            w.start()

    def _seen(self, t_ns: int) -> None:
        if self.first_ns is None or t_ns < self.first_ns:
            self.first_ns = t_ns
        if self.last_ns is None or t_ns > self.last_ns:
            self.last_ns = t_ns

    def add_image(self, cam_index: int, t_ns: int, img: np.ndarray) -> None:
        if self.closed:
            return
        try:
            self._q.put_nowait((cam_index, t_ns, img))
        except queue.Full:
            with self._lock:
                self.counts.image_drops += 1

    def _write_images(self) -> None:
        import cv2

        while True:
            item = self._q.get()
            if item is None:
                return
            i, t_ns, img = item
            name = f"{t_ns}.png"
            cv2.imwrite(str(self.root / f"cam{i}" / "data" / name), img, [cv2.IMWRITE_PNG_COMPRESSION, self.png_level])
            with self._lock:
                self._csv[i].write(f"{t_ns},{name}\n")
                self.counts.images[f"cam{i}"] += 1
                self._seen(t_ns)

    def add_imu(self, t_ns: int, gyro, acc) -> None:
        with self._lock:
            if self.closed:
                return
            if t_ns <= self._last_imu_ns:
                self.counts.imu_out_of_order += 1
                return
            self._last_imu_ns = t_ns
            self._imu.write(f"{t_ns}," + ",".join(f"{v:.9g}" for v in (*gyro, *acc)) + "\n")
            self.counts.imu += 1
            self._seen(t_ns)

    def add_truth(self, t_ns: int, p, q_wxyz) -> None:
        with self._lock:
            if self.closed:
                return
            self._truth_t.append(t_ns)
            self._truth_p.append(tuple(p))
            self._truth_q.append(tuple(q_wxyz))
            self.counts.truth += 1

    def close(self) -> dict:
        with self._lock:
            self.closed = True
        for _ in self._workers:
            self._q.put(None)
        for w in self._workers:
            w.join()
        for f in self._csv.values():
            f.close()
        self._imu.close()
        with self._lock:
            t, p, q = dedupe_sorted(self._truth_t, self._truth_p, self._truth_q)
        if len(t):
            rows = imu_ground_truth(t, np.asarray(p, float), np.asarray(q, float), self.T_B_I)
            write_groundtruth_csv(self.root / "state_groundtruth_estimate0" / "data.csv", rows)
        # Images were written in arrival order; EuRoC wants each data.csv sorted.
        for i in range(len(self.cams)):
            path = self.root / f"cam{i}" / "data.csv"
            lines = path.read_text().splitlines()
            path.write_text("\n".join([lines[0]] + sorted(lines[1:], key=lambda s: int(s.split(",")[0]))) + "\n")
        return {
            "images": self.counts.images,
            "image_drops": self.counts.image_drops,
            "imu_samples": self.counts.imu,
            "imu_out_of_order_dropped": self.counts.imu_out_of_order,
            "truth_samples": int(len(t)),
            "first_ns": self.first_ns,
            "last_ns": self.last_ns,
            "duration_s": (self.last_ns - self.first_ns) * 1e-9 if self.first_ns is not None else 0.0,
        }


def write_calibration(out: Path, estimator_config: Path, imu_topic: str, cam_rate_hz: float) -> None:
    root = out / "mav0"
    cams, imu = read_openvins_calibration(estimator_config)
    for i, cam in enumerate(cams):
        (root / f"cam{i}").mkdir(parents=True, exist_ok=True)
        (root / f"cam{i}" / "sensor.yaml").write_text(camera_sensor_yaml(f"cam{i}", cam, cam_rate_hz))
    (root / "imu0").mkdir(parents=True, exist_ok=True)
    (root / "imu0" / "sensor.yaml").write_text(imu_sensor_yaml(imu, imu_topic))
    shutil.copytree(estimator_config.parent, out / "openvins", dirs_exist_ok=True)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--prefix", required=True, help="the model's topic prefix, e.g. /rp_lacewing")
    ap.add_argument("--cams", nargs=2, default=["infra1", "infra2"], help="left and right camera names")
    ap.add_argument("--imu-topic", help="default: <prefix>/fc_imu")
    ap.add_argument(
        "--imu-pose",
        nargs=6,
        type=float,
        required=True,
        metavar=("X", "Y", "Z", "ROLL", "PITCH", "YAW"),
        help="the IMU on the body (FLU), as the profile places it",
    )
    ap.add_argument("--openvins-config", type=Path, required=True, help="the run's estimator_config.yaml")
    ap.add_argument("--model", default=None, help="Gazebo model for the ground truth (default: prefix without /)")
    ap.add_argument("--world", default="warehouse")
    ap.add_argument("--cam-rate", type=float, default=30.0)
    ap.add_argument(
        "--duration", type=float, default=0.0, help="stop after this much simulation time (0: until stopped)"
    )
    a = ap.parse_args(argv)

    from gz.msgs10.clock_pb2 import Clock
    from gz.msgs10.image_pb2 import Image
    from gz.msgs10.imu_pb2 import IMU
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node

    model = a.model or a.prefix.strip("/")
    a.imu_topic = a.imu_topic or f"{a.prefix.rstrip('/')}/fc_imu"
    if a.out.exists() and any(a.out.iterdir()):
        print(f"[record_asl] {a.out} is not empty; refusing to mix recordings", file=sys.stderr)
        return 1
    a.out.mkdir(parents=True, exist_ok=True)
    write_calibration(a.out, a.openvins_config, a.imu_topic, a.cam_rate)
    T_B_I = make_T(_rot(*a.imu_pose[3:]), a.imu_pose[:3])
    rec = AslRecorder(a.out, a.cams, T_B_I)
    sim = {"t": 0.0, "start": None}
    stop = threading.Event()

    def on_image(i: int, m) -> None:
        if m.width == 0 or len(m.data) < m.width * m.height:
            return
        img = np.frombuffer(m.data, np.uint8)
        step = m.step or m.width
        img = img[: step * m.height].reshape(m.height, step)[:, : m.width].copy()
        rec.add_image(i, stamp_ns(m.header.stamp.sec, m.header.stamp.nsec), img)

    def on_imu(m) -> None:
        g, acc = m.angular_velocity, m.linear_acceleration
        rec.add_imu(stamp_ns(m.header.stamp.sec, m.header.stamp.nsec), (g.x, g.y, g.z), (acc.x, acc.y, acc.z))

    def on_pose(m) -> None:
        t = stamp_ns(m.header.stamp.sec, m.header.stamp.nsec)
        if t == 0:
            t = int(round(sim["t"] * 1e9))
        for p in m.pose:
            if p.name == model:
                rec.add_truth(
                    t,
                    (p.position.x, p.position.y, p.position.z),
                    (p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z),
                )
                return

    def on_clock(m) -> None:
        sim["t"] = m.sim.sec + 1e-9 * m.sim.nsec
        if sim["start"] is None:
            sim["start"] = sim["t"]
        if a.duration > 0 and sim["t"] - sim["start"] >= a.duration:
            stop.set()

    node = Node()
    subs = [
        node.subscribe(Image, f"{a.prefix}/{a.cams[0]}", lambda m: on_image(0, m)),
        node.subscribe(Image, f"{a.prefix}/{a.cams[1]}", lambda m: on_image(1, m)),
        node.subscribe(IMU, a.imu_topic, on_imu),
        node.subscribe(Pose_V, f"/world/{a.world}/pose/info", on_pose),
        node.subscribe(Clock, f"/world/{a.world}/clock", on_clock),
    ]
    if not all(subs):
        print("[record_asl] could not subscribe to every topic", file=sys.stderr)
        return 1
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: stop.set())
    print(
        f"[record_asl] recording {a.prefix}/{{{','.join(a.cams)}}}, {a.imu_topic}, ground truth of {model} -> {a.out}",
        flush=True,
    )
    last = time.monotonic()
    while not stop.wait(1.0):
        if time.monotonic() - last > 10:
            last = time.monotonic()
            c = rec.counts
            print(
                f"[record_asl] sim t {sim['t']:.1f} s: images {c.images}, drops {c.image_drops}, imu {c.imu}, "
                f"truth {c.truth}",
                flush=True,
            )
    summary = rec.close()
    summary.update(
        prefix=a.prefix,
        cams=a.cams,
        imu_topic=a.imu_topic,
        model=model,
        world=a.world,
        imu_pose=list(a.imu_pose),
        openvins_config=str(a.openvins_config),
        frames="body = IMU frame; ground truth = IMU pose in the warehouse frame (ENU); T_BS = sensor -> IMU",
    )
    (a.out / "recording.json").write_text(json.dumps(summary, indent=2))
    print(f"[record_asl] done: {json.dumps(summary)}", flush=True)
    return 0 if summary["image_drops"] == 0 else 2


if __name__ == "__main__":
    raise SystemExit(main())
