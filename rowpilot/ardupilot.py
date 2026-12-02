"""Fly the behaviour tree with ArduPilot (ArduCopter), as on the real drone, in a GPS-denied warehouse.

ArduPilotVehicle implements the Vehicle interface over MAVLink (pymavlink):
  state()       EKF3's estimate, which fuses the OpenVINS odometry (ExternalNav), no GPS, no compass
  send()        GUIDED-mode body-frame velocity targets (SET_POSITION_TARGET_LOCAL_NED, BODY_NED)
  land()        LAND mode: ArduCopter descends, detects touchdown and disarms
  depth_scan()  the depth image (the D435i's, or the Lacewing's from stereo matching), with the points of its
                near-range sensors (the Lacewing's VL53L8s), turned into a lane scan
  obstacle_scan()  the same points at the drone's own height, for the mission's near-range obstacle check

It also forwards OpenVINS to ArduPilot as MAVLink ODOMETRY (frame LOCAL_FRD, child BODY_FRD, the
frames ArduPilot accepts for visual odometry) and sets the EKF origin, which ArduCopter needs for
GUIDED flight without GPS.

Frames: map M is ENU (x along the rows). ArduPilot's local frame is NED with the same origin:
north = map y, east = map x, down = -map z; yaw_NED = 90 deg - yaw_map.
"""

from __future__ import annotations

import json
import math
import threading
import time
from collections.abc import Callable
from pathlib import Path

import numpy as np
import py_trees
from py_trees.common import Status

from .control import Command
from .layout import WarehouseLayout
from .mission import MissionContext, MissionParams, SweepLane, build_tree
from .sensors import VL53L8, SensorRig, Stereo, _rot, depth_points, lane_scan, tof_points
from .vehicle import VehicleState
from .vio_link import BodyPose, VioAligner, rot_to_quat, subscribe_vio

GUIDED, LAND = 4, 9  # ArduCopter custom modes
VIO_STALE_S = 0.5
Say = Callable[..., None]  # say(source, message, t=sim time): what the flight stack reports, besides the tree


def print_say(source: str, msg: str, t: float | None = None) -> None:
    print(f"[{source}] {msg}", flush=True)


# Matrix taking ENU vectors to NED, and FLU body vectors to FRD.
ENU_TO_NED = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
FLU_TO_FRD = np.diag([1.0, -1.0, -1.0])
# Ignore position, acceleration and yaw; use velocity and yaw rate.
VEL_YAWRATE_MASK = 0b0000_0101_1100_0111


TOF_STALE_S = 0.3  # a time-of-flight frame older than this (simulation time) is not used


class GazeboSensors:
    """The depth image, the near-range time-of-flight frames, Gazebo ground truth (scoring only) and the
    simulation clock."""

    def __init__(self, world: str, model: str, prefix: str, tofs: tuple[VL53L8, ...] = ()):
        from gz.msgs10.clock_pb2 import Clock
        from gz.msgs10.image_pb2 import Image
        from gz.msgs10.laserscan_pb2 import LaserScan
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node

        self.model, self.depth, self.truth, self.sim_t = model, None, None, 0.0
        self.tofs = {t.name: t for t in tofs}
        self.tof_frames: dict[str, tuple[float, np.ndarray]] = {}  # name -> (sim time, ranges)
        self._lock = threading.Lock()
        self.node = Node()
        self.node.subscribe(Image, f"{prefix}/depth", self._on_depth)
        for name in self.tofs:
            self.node.subscribe(LaserScan, f"{prefix}/{name}", lambda m, n=name: self._on_tof(n, m))
        self.node.subscribe(Pose_V, f"/world/{world}/pose/info", self._on_pose)
        self.node.subscribe(Clock, f"/world/{world}/clock", self._on_clock)

    def _on_depth(self, m) -> None:
        d = np.frombuffer(m.data, np.float32).reshape(m.height, m.width)
        with self._lock:
            self.depth = d

    def _on_tof(self, name: str, m) -> None:
        r = np.asarray(m.ranges, float)
        with self._lock:
            self.tof_frames[name] = (self.sim_t, r)

    def tof_points(self) -> np.ndarray:
        """The near-range sensors' latest frames as (N, 3) body-frame points (stale frames left out)."""
        with self._lock:
            frames = dict(self.tof_frames)
        pts = [
            tof_points(r, self.tofs[n])
            for n, (t, r) in frames.items()
            if self.sim_t - t < TOF_STALE_S and len(r) == self.tofs[n].zones ** 2
        ]
        return np.vstack(pts) if pts else np.empty((0, 3))

    def _on_pose(self, m) -> None:
        for p in m.pose:
            if p.name == self.model:
                q = p.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                with self._lock:
                    self.truth = (p.position.x, p.position.y, p.position.z, yaw)
                return

    def _on_clock(self, m) -> None:
        self.sim_t = m.sim.sec + 1e-9 * m.sim.nsec

    def latest_depth(self) -> np.ndarray | None:
        with self._lock:
            return self.depth


DEPTH_SUPPORT = 150  # depth points (every second pixel) that must agree on a surface ahead: ~600 pixels
TOF_SUPPORT = 2  # time-of-flight zones


def supported(
    points: np.ndarray,
    roll: float,
    pitch: float,
    z: float,
    band: tuple[float, float],
    half_width: float,
    min_points: int,
    window: float = 0.1,
) -> np.ndarray:
    """Body-frame points without the ones in the corridor ahead (x > 0, |y| < half_width, heights in band)
    nearer than the nearest surface at least min_points of them agree on (within window along x)."""
    if not len(points):
        return points
    pl = (_rot(roll, pitch, 0.0) @ points.T).T
    h = z + pl[:, 2]
    corridor = (pl[:, 0] > 0) & (np.abs(pl[:, 1]) < half_width) & (h > band[0]) & (h < band[1])
    xs = np.sort(pl[corridor, 0])
    near = math.inf
    if len(xs) >= min_points:
        reach = np.searchsorted(xs, xs + window, side="right") - np.arange(len(xs))
        ok = np.nonzero(reach >= min_points)[0]
        if len(ok):
            near = float(xs[ok[0]])
    return points[~(corridor & (pl[:, 0] < near))]


def _ahead(scan: np.ndarray, half_width: float = 0.3) -> float | None:
    """The nearest point straight ahead within half_width (None: nothing), for the trace."""
    ahead = scan[(scan[:, 0] > 0) & (np.abs(scan[:, 1]) < half_width)] if len(scan) else scan
    return round(float(ahead[:, 0].min()), 3) if len(ahead) else None


class ArduPilotVehicle:
    def __init__(
        self,
        layout: WarehouseLayout,
        sensors: GazeboSensors,
        aligner: VioAligner,
        url: str = "tcp:127.0.0.1:5760",
        stereo: Stereo | None = None,
        say: Say = print_say,
    ):
        from pymavlink import mavutil

        self.say = say

        self.mavutil, self.layout, self.sensors, self.aligner = mavutil, layout, sensors, aligner
        self.cam = (stereo or SensorRig().stereo).depth()
        self.conn = mavutil.mavlink_connection(url, source_system=200, source_component=191)
        self.conn.wait_heartbeat(timeout=60)
        say("mavlink", f"connected to ArduCopter ({url})")
        self.msgs: dict[str, object] = {}
        self._took_off = self._landing = False
        self._takeoff_alt = 0.0
        self._climbing = False  # NAV_TAKEOFF in progress: velocity targets would cancel it, see send()
        self.last_cmd = Command()  # last velocity target sent, for the trace
        self.tof_points_n = self.tof_lane_points_n = 0  # near-range points in the last frames, and in the lane scan
        self.depth_clearance = self.tof_clearance = self.tof_min_range = None  # for the trace
        self.tof_origin = (0.0, 0.0, 0.0)
        self._origin_set = False
        self._z_offset = 0.0  # EKF3 local height is relative to where it started; see wait_ready()
        self._lock = threading.Lock()
        self._stop = False
        self._reader = threading.Thread(target=self._read, daemon=True)
        self._reader.start()
        for msg_id, hz in (
            ("LOCAL_POSITION_NED", 20),
            ("ATTITUDE", 20),
            ("SYS_STATUS", 2),
            ("EXTENDED_SYS_STATE", 5),
            ("EKF_STATUS_REPORT", 2),
            ("GPS_GLOBAL_ORIGIN", 1),
        ):
            self._command(
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                getattr(mavutil.mavlink, f"MAVLINK_MSG_ID_{msg_id}"),
                1e6 / hz,
            )

    # ---- MAVLink plumbing -------------------------------------------------------------------
    def _read(self) -> None:
        while not self._stop:
            m = self.conn.recv_match(blocking=True, timeout=0.5)
            if m is None:
                continue
            t = m.get_type()
            with self._lock:
                self.msgs[t] = m
                if t == "STATUSTEXT":
                    self.say("ardupilot", m.text)
                if t == "COMMAND_ACK":
                    self.msgs[f"ACK_{m.command}"] = m

    def _get(self, t: str):
        with self._lock:
            return self.msgs.get(t)

    def _command(self, cmd: int, *params: float, wait_ack: bool = False, timeout: float = 5.0) -> bool:
        p = list(params) + [0.0] * (7 - len(params))
        with self._lock:
            self.msgs.pop(f"ACK_{cmd}", None)
        self.conn.mav.command_long_send(self.conn.target_system, self.conn.target_component, cmd, 0, *p)
        if not wait_ack:
            return True
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            ack = self._get(f"ACK_{cmd}")
            if ack is not None:
                return ack.result == self.mavutil.mavlink.MAV_RESULT_ACCEPTED
            time.sleep(0.05)
        return False

    def set_mode(self, mode: int) -> bool:
        return self._command(
            self.mavutil.mavlink.MAV_CMD_DO_SET_MODE,
            self.mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            mode,
            wait_ack=True,
            timeout=30.0,
        )

    # ---- VIO -> ArduPilot ----------------------------------------------------------------------
    def send_vio(self, pose: BodyPose) -> None:
        """Forward one OpenVINS estimate as MAVLink ODOMETRY (LOCAL_FRD / BODY_FRD)."""
        p = ENU_TO_NED @ pose.p
        R_ned_frd = ENU_TO_NED @ pose.R @ FLU_TO_FRD
        q = rot_to_quat(R_ned_frd)
        v_body = R_ned_frd.T @ (ENU_TO_NED @ pose.v)  # ODOMETRY velocity is in the child (body) frame
        nan_cov = [float("nan")] + [0.0] * 20
        self.conn.mav.odometry_send(
            int(pose.t * 1e6),
            self.mavutil.mavlink.MAV_FRAME_LOCAL_FRD,
            self.mavutil.mavlink.MAV_FRAME_BODY_FRD,
            *p,
            list(q),
            *v_body,
            float("nan"),
            float("nan"),
            float("nan"),
            nan_cov,
            nan_cov,
            0,
            self.mavutil.mavlink.MAV_ESTIMATOR_TYPE_VIO,
            100,
        )
        if not self._origin_set:
            # GUIDED flight without GPS needs an EKF origin; any fixed point works indoors.
            self.conn.mav.set_gps_global_origin_send(
                self.conn.target_system, int(47.0 * 1e7), int(15.0 * 1e7), 350_000, int(time.time() * 1e6)
            )
            self._origin_set = self._get("GPS_GLOBAL_ORIGIN") is not None
            if self._origin_set:
                self.say("ekf", "EKF origin set (needed for GUIDED flight without GPS)")

    # ---- Vehicle interface ---------------------------------------------------------------------
    def state(self) -> VehicleState:
        lp, att = self._get("LOCAL_POSITION_NED"), self._get("ATTITUDE")
        sys_s, ext, hb = self._get("SYS_STATUS"), self._get("EXTENDED_SYS_STATE"), self._get("HEARTBEAT")
        vio = self.aligner.get()
        vio_fresh = vio is not None and time.monotonic() - vio.wall < VIO_STALE_S
        if lp is not None:
            x, y, z = lp.y, lp.x, -lp.z - self._z_offset
        elif vio is not None:
            x, y, z = vio.p
        else:
            x = y = z = float("nan")
        yaw = math.pi / 2 - att.yaw if att is not None else float("nan")
        armed = bool(hb and hb.base_mode & self.mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        landed = ext is None or ext.landed_state in (0, 1)  # undefined or on ground
        return VehicleState(
            t=self.sensors.sim_t,
            x=x,
            y=y,
            z=max(0.0, z) if landed else z,
            yaw=(yaw + math.pi) % (2 * math.pi) - math.pi,
            vo_healthy=vio_fresh and lp is not None,
            battery_pct=float(sys_s.battery_remaining) if sys_s is not None and sys_s.battery_remaining >= 0 else 100.0,
            armed=armed,
            landed=landed,
        )

    def roll_pitch(self) -> tuple[float, float]:
        att = self._get("ATTITUDE")
        return (att.roll, -att.pitch) if att is not None else (0.0, 0.0)  # FLU pitch > 0 is nose down

    def wait_ready(self, timeout_s: float = 300.0) -> None:
        """Until EKF3 has a horizontal position from the VIO (needs the EKF origin too)."""
        end = time.monotonic() + timeout_s
        self.say("ekf", "waiting for EKF3 to use the visual odometry ...")
        seen_vio = False
        while time.monotonic() < end:
            ekf = self._get("EKF_STATUS_REPORT")
            lp, vio = self._get("LOCAL_POSITION_NED"), self.aligner.get()
            if vio is not None and not seen_vio:
                seen_vio = True
                x, y, z = vio.p
                self.say(
                    "vio", f"first OpenVINS pose: ({x:.2f}, {y:.2f}, {z:.2f}) m in the warehouse, sent to ArduPilot"
                )
            pos_ok = ekf is not None and ekf.flags & self.mavutil.mavlink.EKF_POS_HORIZ_ABS
            if pos_ok and self._origin_set and lp is not None and vio is not None:
                # Standing on the ground: VIO knows the true height of the body above the floor,
                # EKF3 reports height relative to its start. Remember the difference once.
                self._z_offset = -lp.z - vio.p[2]
                self.say("ekf", f"EKF3 has a position from the visual odometry: ({lp.y:.2f}, {lp.x:.2f}) m")
                return
            time.sleep(0.5)
        raise TimeoutError("ArduPilot EKF3 has no position from the visual odometry")

    def arm(self, timeout_s: float = 60.0, takeoff_alt: float = 1.0) -> bool:
        """See _arm. timeout_s is simulation time: pre-arm checks (e.g. IMU consistency right after
        boot) can take a while to pass, and the simulator may run slower than real time."""
        return self._arm(timeout_s, takeoff_alt)

    def _arm(self, timeout_s: float, takeoff_alt: float) -> bool:
        """GUIDED, arm, and take off at once: ArduCopter flies GUIDED velocity targets only when
        airborne, and disarms by itself if it sits armed on the ground. The mission's Takeoff node
        then climbs to the mission altitude with velocity targets."""
        end = self.sensors.sim_t + timeout_s
        mav = self.mavutil.mavlink
        tries = 0
        while self.sensors.sim_t < end:
            if not self.set_mode(GUIDED):
                self.say("mavlink", "GUIDED mode refused, trying again")
            elif self._command(mav.MAV_CMD_COMPONENT_ARM_DISARM, 1, wait_ack=True, timeout=30.0):
                self.say("mavlink", "GUIDED mode, motors armed")
                self._took_off = self._command(
                    mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, takeoff_alt, wait_ack=True, timeout=30.0
                )
                self._takeoff_alt, self._climbing = takeoff_alt, self._took_off
                self.say(
                    "mavlink",
                    f"take-off to {takeoff_alt:.1f} m accepted" if self._took_off else "take-off refused",
                )
                return self._took_off
            else:
                tries += 1
                if tries == 1:
                    self.say("mavlink", "arming refused by the pre-arm checks, retrying (see ArduPilot's messages)")
            time.sleep(1.0)
        self.say("mavlink", "arming refused")
        return False

    def disarm(self) -> None:
        if self.state().armed:
            self._command(self.mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0)

    @property
    def landing_requested(self) -> bool:
        return self._landing

    def land(self) -> None:
        if not self._landing:
            self._landing = self.set_mode(LAND)
            if self._landing:
                self.say("mavlink", "LAND mode: ArduCopter descends and disarms on touchdown")

    def send(self, cmd: Command) -> None:
        if self._landing:
            return  # LAND mode is in charge
        if self._climbing:
            # A GUIDED velocity target replaces the NAV_TAKEOFF climb, and on the ground ArduCopter does
            # not climb on velocity targets: it sits there and disarms. Let the take-off get airborne.
            s = self.state()
            if s.landed or s.z < self._takeoff_alt - 0.2:
                return
            self._climbing = False
        self.last_cmd = cmd
        self.conn.mav.set_position_target_local_ned_send(
            0,
            self.conn.target_system,
            self.conn.target_component,
            self.mavutil.mavlink.MAV_FRAME_BODY_NED,
            VEL_YAWRATE_MASK,
            0,
            0,
            0,
            cmd.vx,
            -cmd.vy,
            -cmd.vz,
            0,
            0,
            0,
            0,
            -cmd.yaw_rate,
        )

    def _points(self) -> np.ndarray:
        """Every depth sensor's points, (N, 3) in the body frame: the stereo depth and the near-range sensors,
        which still see where the stereo depth has nothing (under ~25 cm, or images with little texture)."""
        d = self.sensors.latest_depth()
        pts = [depth_points(d, self.cam)] if d is not None else []
        pts.append(self.sensors.tof_points())
        return np.vstack(pts)

    def depth_scan(self) -> np.ndarray:
        roll, pitch = self.roll_pitch()
        half = math.radians(self.cam.hfov_deg) / 2 + 0.2
        z = max(self.state().z, 0.0)
        if self.sensors.tofs:  # for the trace: what the near-range sensors add to the lane scan
            tof = self.sensors.tof_points()
            self.tof_points_n = len(tof)
            self.tof_lane_points_n = len(lane_scan(tof, z, roll, pitch, half_angle=half))
        return lane_scan(self._points(), z, roll, pitch, half_angle=half)

    def obstacle_scan(self, height: float = 0.3, half_width: float = 0.3) -> np.ndarray:
        """What is at about the drone's own height (within height above and below), all around, for the
        mission's near-range check (it looks at what is straight ahead, within half_width). In the corridor
        ahead, only surfaces enough points agree on count (supported): stereo matching makes small patches of
        false near matches where the images have little texture; a real obstacle covers far more."""
        roll, pitch = self.roll_pitch()
        z = max(self.state().z, 0.0)
        band = (max(z - height, 0.15), z + height)
        d = self.sensors.latest_depth()
        dp = depth_points(d, self.cam) if d is not None else np.empty((0, 3))
        tp = self.sensors.tof_points()
        dp = supported(dp, roll, pitch, z, band, half_width, DEPTH_SUPPORT)
        tp = supported(tp, roll, pitch, z, band, half_width, TOF_SUPPORT)
        if self.sensors.tofs:  # for the trace: which sensor sees what is ahead
            self.depth_clearance = _ahead(lane_scan(dp, z, roll, pitch, band=band, n_dirs=180), half_width)
            self.tof_clearance = _ahead(lane_scan(tp, z, roll, pitch, band=band, n_dirs=180), half_width)
            self.tof_min_range = (
                float(np.linalg.norm(tp - np.array(self.tof_origin), axis=1).min()) if len(tp) else None
            )
        return lane_scan(np.vstack([dp, tp]), z, roll, pitch, band=band, n_dirs=180)

    def close(self) -> None:
        self._stop = True


def run_ardupilot(
    layout: WarehouseLayout,
    params: MissionParams,
    url: str = "tcp:127.0.0.1:5760",
    world: str = "warehouse",
    model: str = "rp_iris",
    prefix: str | None = None,
    max_sim_time_s: float = 900.0,
    out: Path | None = None,
    tick_s: float = 0.1,
    home_z: float = 0.0,
    rig: SensorRig | None = None,
    imu_xyz: tuple[float, float, float] = (0.0, 0.0, 0.0),
    *,
    home: tuple[float, float] | None = None,
    lanes: list[int] | None = None,
    odometry_topic: str = "/rowpilot/vio/odometry",
    radio=None,
    name: str = "",
    tree_factory: Callable[[MissionContext], py_trees.behaviour.Behaviour] = build_tree,
    on_event: Callable[[dict], None] | None = None,
    on_tick: Callable[[dict], bool | None] | None = None,
    say: Say = print_say,
) -> dict:
    """Run the mission tree against ArduPilot SITL. Ticks every tick_s of simulation time.
    rig: the drone's sensor placement (see airframe.VEHICLES); imu_xyz: where the flight controller's IMU,
    which OpenVINS uses, is on the body; prefix defaults to /<model>.
    tree_factory builds another tree (e.g. one drawn in the editor). on_event gets the tree's events
    (as runner.run_mission), on_tick every tick's state (return False to land and stop), say what the
    flight stack reports (ArduPilot's messages, arming, EKF3, VIO). radio: a fleet's (rowpilot.fleet_radio):
    this drone says where it is on it, and hears the others (MissionContext.peers)."""
    rig = rig or SensorRig()
    sensors = GazeboSensors(world, model, prefix or f"/{model}", rig.tofs)
    # home, lanes, odometry_topic: one member's in a fleet (rowpilot.fleet)
    aligner = VioAligner(home or layout.home, home_yaw=0.0, home_z=home_z, imu_pose=(*imu_xyz, 0.0, 0.0, 0.0))
    veh_box: list[ArduPilotVehicle] = []
    vio_node = subscribe_vio(aligner, odometry_topic, on_pose=lambda p: veh_box and veh_box[0].send_vio(p))  # noqa: F841
    user_say = say

    def say(source: str, msg: str) -> None:  # noqa: F811 - stamp the flight stack's messages with sim time
        user_say(source, msg, t=round(sensors.sim_t, 2))

    veh = ArduPilotVehicle(layout, sensors, aligner, url, stereo=rig.stereo, say=say)
    if rig.tofs:
        veh.tof_origin = tuple(rig.tofs[0].pose[:3])
    veh_box.append(veh)
    veh.wait_ready()
    events, trace = [], []
    ids: dict[str, str] = {}

    def emit(ev: dict) -> None:
        if ev["node"] in ids:
            ev["id"] = ids[ev["node"]]
        events.append(ev)
        if on_event:
            on_event(ev)
        elif ev["type"] in ("log", "end"):
            print(f"{ev['t']:7.1f}s  {ev['node']:<24} {ev['msg']}", flush=True)

    ctx = MissionContext(veh, layout, params, dt=tick_s, home=home, lanes=lanes)
    if radio is not None:
        ctx.peers, ctx.name = radio.peers, name
    ctx.log_fn = lambda node, msg: emit({"t": round(ctx.s.t, 2), "type": "log", "node": node, "msg": msg})
    root = tree_factory(ctx)
    ids.update({n.name: n.graph_id for n in root.iterate() if getattr(n, "graph_id", None) is not None})
    vio_was_ok = True
    last: dict[str, Status] = {}
    lane_sq: dict[int, list[float]] = {}
    outcome, hit_rack, was_armed = "timeout", False, False
    t0 = sensors.sim_t
    next_tick = t0
    try:
        while True:
            while sensors.sim_t < next_tick:  # tick on simulation time, whatever the real-time factor
                time.sleep(0.002)
            next_tick += tick_s
            ctx.pre_tick()
            if radio is not None:
                radio.say(ctx.s, waiting=ctx.waiting)
            root.tick_once()
            for node in root.iterate():
                if last.get(node.name) != node.status:
                    last[node.name] = node.status
                    emit({"t": round(ctx.s.t, 2), "type": "status", "node": node.name, "status": node.status.value})
            tip, s, tr = root.tip(), ctx.s, sensors.truth
            row = {
                "t": round(s.t, 2),
                "est_x": s.x,
                "est_y": s.y,
                "z": s.z,
                "battery": s.battery_pct,
                "node": tip.name if tip else "",
                "lane_ok": ctx.lane.valid,
                "lane_off": ctx.lane.lateral_offset if ctx.lane.valid else None,
                "lane_hdg": ctx.lane.heading_error if ctx.lane.valid else None,
                "cmd_vx": veh.last_cmd.vx,
                "cmd_vy": veh.last_cmd.vy,
                "cmd_yaw_rate": veh.last_cmd.yaw_rate,
                "clearance": ctx.front_clearance if math.isfinite(ctx.front_clearance) else None,
            }
            if rig.tofs:
                row.update(
                    tof_points=veh.tof_points_n,
                    tof_lane_points=veh.tof_lane_points_n,
                    depth_clearance=veh.depth_clearance,
                    tof_clearance=veh.tof_clearance,
                    tof_min_range=veh.tof_min_range,
                )
            if tr:
                row.update(x=tr[0], y=tr[1], yaw=tr[3])
                hit_rack |= s.z > 0.3 and layout.in_rack(tr[0], tr[1], margin=0.25)
                if (
                    isinstance(tip, SweepLane)
                    and 0 < layout.progress_along_lane(tip.lane_idx, tr[0]) < layout.row_length
                ):
                    lane_sq.setdefault(tip.lane_idx, []).append((tr[1] - layout.lane_center_y(tip.lane_idx)) ** 2)
            trace.append(row)
            if s.vo_healthy != vio_was_ok:
                vio_was_ok = s.vo_healthy
                say("vio", "OpenVINS tracking again" if s.vo_healthy else "OpenVINS estimate stale or lost")
            if on_tick:
                tick = {
                    "t": row["t"],
                    "x": row.get("x", s.x),
                    "y": row.get("y", s.y),
                    "z": s.z,
                    "yaw": row.get("yaw", s.yaw),
                    "est_x": s.x,
                    "est_y": s.y,
                    "battery": s.battery_pct,
                    "vo_ok": s.vo_healthy,
                    "armed": s.armed,
                    "node": row["node"],
                }
                if on_tick(tick) is False:
                    raise KeyboardInterrupt
            was_armed |= s.armed
            if was_armed and not s.armed and not veh.landing_requested:
                outcome = "crashed: ArduPilot disarmed in flight"  # e.g. its crash check (attitude error)
                break
            if root.status != Status.RUNNING and s.landed:
                outcome = "completed" if root.status == Status.SUCCESS else f"aborted: {ctx.abort_reason}"
                break
            if s.t - t0 > max_sim_time_s:
                break
    except KeyboardInterrupt:
        veh.land()
        outcome = "stopped by user (ArduPilot landing in place)"
    if hit_rack and outcome == "completed":
        outcome = "completed (touched a rack)"
    summary = {
        "outcome": outcome,
        "sim_duration_s": round(ctx.s.t - t0, 1),
        "battery_end_pct": round(ctx.s.battery_pct, 1),
        "lanes_completed": ctx.lanes_completed,
        "lane_rms_error_m": {k: round(math.sqrt(sum(v) / len(v)), 3) for k, v in sorted(lane_sq.items())},
        "max_lane_error_m": round(max((math.sqrt(max(v)) for v in lane_sq.values()), default=0.0), 3),
        "obstacle_stops": ctx.obstacle_stops,
    }
    near = [r["clearance"] for r in trace if r["clearance"] is not None and r["z"] > 0.3]
    summary["min_clearance_m"] = round(min(near), 3) if near else None
    if rig.tofs:  # what the near-range sensors saw: share of ticks with points, and with points in the lane scan
        n = max(1, len(trace))
        summary["tof_frames_with_points"] = round(sum(r["tof_points"] > 0 for r in trace) / n, 3)
        summary["tof_frames_in_lane_scan"] = round(sum(r["tof_lane_points"] > 0 for r in trace) / n, 3)
    emit({"t": round(ctx.s.t, 2), "type": "end", "node": root.name, "msg": outcome})
    veh.close()
    if out:
        out.mkdir(parents=True, exist_ok=True)
        (out / "summary.json").write_text(json.dumps(summary, indent=1))
        (out / "events.jsonl").write_text("".join(json.dumps(e) + "\n" for e in events))
        (out / "trace.json").write_text(json.dumps(trace))
        try:
            from types import SimpleNamespace

            from .plot import plot_run

            scored = [r for r in trace if "x" in r]
            plot_run(
                SimpleNamespace(
                    trace=scored,
                    duration_s=summary["sim_duration_s"],
                    **{k: summary[k] for k in ("outcome", "battery_end_pct", "lanes_completed", "max_lane_error_m")},
                ),
                layout,
                str(out / "path.png"),
            )
        except ImportError:
            pass
    return summary
