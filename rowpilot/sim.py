"""A lightweight warehouse simulator implementing the Vehicle interface.

It is not a physics engine. It models what the mission logic has to cope with:
- velocity setpoints answered with a lag (like a tuned PX4 in offboard mode),
- gusts pushing the drone sideways,
- visual odometry that drifts and can drop out,
- a battery that drains faster when moving,
- a forward depth scan (RealSense-like fan of rays) that hits the rack faces, blind under depth_min_range,
- near-range sensors looking ahead (multizone time-of-flight-like: a narrow fan that sees from 2 cm),
- things in the way (obstacles: a worker, an AGV left in a lane).
The true state is kept separately so tests can judge the mission against ground truth.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field

import numpy as np

from .control import Command
from .layout import WarehouseLayout
from .overhang import overhangs
from .vehicle import VehicleState


@dataclass
class SimConfig:
    seed: int = 0
    start_battery_pct: float = 100.0
    hover_drain_pct_s: float = 0.12  # about 14 minutes of hover on a full pack
    move_drain_pct_per_m: float = 0.05
    # The flight controller's response to velocity targets, measured on ArduCopter SITL (GUIDED, default
    # jerk/acceleration limits): 0.5 s dead time, then a first-order lag of 0.3 s.
    command_delay_s: float = 0.5
    velocity_lag_s: float = 0.3
    wind_sigma: float = 0.3  # m/s, gust strength (warehouse fans, open vents)
    wind_tau_s: float = 1.5
    vo_drift_per_sqrt_m: float = 0.01  # random-walk drift of the VO position estimate
    vo_yaw_drift_per_sqrt_m: float = 0.002
    vo_dropouts: list[tuple[float, float]] = field(default_factory=list)  # (start time s, duration s)
    depth_fov_deg: float = 87.0  # RealSense D435/D455 horizontal field of view
    depth_rays: int = 64
    depth_max_range: float = 6.0
    depth_noise_m: float = 0.01
    depth_dropout: float = 0.05  # share of pixels with no depth (dark stock, edges)
    depth_min_range: float = 0.3  # nothing nearer: a stereo camera cannot match that close (D435i: 0.3 m)
    near_range_fov_deg: float = 45.0  # near-range sensors looking ahead (VL53L8-like); 0: none
    near_range_rays: int = 8
    near_range_min: float = 0.02
    near_range_max: float = 4.0
    near_range_noise_m: float = 0.015
    # Things in the way, (x, y, radius, from s, until s): a worker, a pallet truck left in an aisle.
    obstacles: list[tuple[float, float, float, float, float]] = field(default_factory=list)
    face_roughness_m: float = 0.14  # how far stock sticks out of the rack face into the lane
    drone_radius: float = 0.25


BODY_RADIUS = 0.22  # m: a drone's frame, as another drone's sensors see it (both drones: ~0.44 m across)


class SimVehicle:
    def __init__(self, layout: WarehouseLayout, cfg: SimConfig | None = None, home: tuple[float, float] | None = None):
        self.layout, self.cfg = layout, cfg or SimConfig()
        self.rng = np.random.default_rng(self.cfg.seed)
        self.t = 0.0
        self.x, self.y = home or layout.home
        self.others: list[SimVehicle] = []  # the rest of the fleet: seen and hit like obstacles (rowpilot.fleet)
        self.z, self.yaw = 0.0, 0.0
        self.vx = self.vy = self.vz = 0.0  # world frame
        self.wind = np.zeros(2)
        self.cmd = Command()
        self._cmd_q: deque[tuple[float, Command]] = deque()
        self.armed = False
        self.battery = self.cfg.start_battery_pct
        self.crashed = False
        self.crash_reason: str | None = None
        self.drift = np.zeros(3)  # VO error: dx, dy, dyaw
        self._frozen_estimate: tuple[float, float, float] | None = None
        self._faces = np.array(layout.rack_face_ys())
        self._centers = np.array(layout.rack_centers_y())
        self._ends_x = np.array([0.0, layout.row_length])
        frng = np.random.default_rng(1000 + self.cfg.seed)
        self._fol_k = frng.uniform(2.0, 9.0, (len(self._faces), 4))  # box-scale waves, per face
        self._fol_ph = frng.uniform(0, 2 * np.pi, (len(self._faces), 4))
        # Things sticking out over the lanes (warehouse overhang): each a thin sheet across the lane at its x,
        # from the rack face to its tip, seen by rays at drone height between its lowest tip and the top.
        w = layout.rack_depth / 2
        rows = [(o, self._centers[o.row] + o.side * w) for o in overhangs(layout)]
        self._ov = np.array([(o.x, face, face + o.side * o.reach, o.z_low, o.z_top) for o, face in rows]).reshape(-1, 5)

    # ---- Vehicle interface -------------------------------------------------------------
    def vo_healthy(self) -> bool:
        return not any(t0 <= self.t < t0 + d for t0, d in self.cfg.vo_dropouts)

    def state(self) -> VehicleState:
        if self.vo_healthy():
            ex, ey, eyaw = self.x + self.drift[0], self.y + self.drift[1], self.yaw + self.drift[2]
            self._frozen_estimate = (ex, ey, eyaw)
        else:  # lost tracking: the estimate stops updating
            ex, ey, eyaw = self._frozen_estimate or (self.x, self.y, self.yaw)
        return VehicleState(self.t, ex, ey, self.z, eyaw, self.vo_healthy(), self.battery, self.armed, self.landed)

    @property
    def landed(self) -> bool:
        return self.z <= 0.02

    @property
    def at_rest(self) -> bool:
        """The run can end here: on the ground."""
        return self.landed

    def arm(self) -> bool:
        if self.battery > 5:
            self.armed = True
        return self.armed

    def disarm(self) -> None:
        if self.landed:
            self.armed = False
            self.cmd = Command()

    def send(self, cmd: Command) -> None:
        self.cmd = cmd

    def land(self) -> None:
        """Like a flight controller's land mode: hold position, descend, slow near the ground."""
        self.cmd = Command(vz=-0.5 if self.z > 0.4 else -0.25)

    def depth_scan(self, above: float = 0.1) -> np.ndarray:
        """Cast a horizontal fan of rays and return the nearest rack-face hit of each (body frame). Things
        hanging over the lane count when their lowest tip is less than `above` over the drone."""
        if self._scan_blocked():
            return np.empty((0, 2))
        c = self.cfg
        a = np.radians(np.linspace(-c.depth_fov_deg / 2, c.depth_fov_deg / 2, c.depth_rays))
        return self._cast(a, c.depth_min_range, c.depth_max_range, c.depth_noise_m, c.depth_dropout, above)

    def obstacle_scan(self, height: float = 0.3, half_width: float = 0.3) -> np.ndarray:
        """What the drone sees at its own height, near-range sensors included: the depth scan and the
        near-range fan (the world is the same at every height here, but for things sticking out over the lane:
        those count when their lowest tip is within `height` above the drone, as the mission's check has it)."""
        if self._scan_blocked():
            return np.empty((0, 2))
        c = self.cfg
        if c.near_range_fov_deg <= 0:
            return self.depth_scan(height)
        a = np.radians(np.linspace(-c.near_range_fov_deg / 2, c.near_range_fov_deg / 2, c.near_range_rays))
        near = self._cast(a, c.near_range_min, c.near_range_max, c.near_range_noise_m, 0.0, height)
        return np.vstack([self.depth_scan(height), near])

    def _cast(
        self, a: np.ndarray, min_r: float, max_r: float, noise: float, dropout: float, above: float = 0.1
    ) -> np.ndarray:
        """Rays at body angles a: the nearest hit of each (rack faces, rack ends, the end wall, obstacles),
        those seen, as (N, 2) body-frame points."""
        c = self.cfg
        x0, y0 = self._camera_xy()
        th = self.yaw + a
        s, co = np.sin(th), np.cos(th)
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (self._faces[None, :] - y0) / s[:, None]  # distance along each ray to each face line
            xh = x0 + t * co[:, None]
        ok = (t > 0) & (xh >= 0) & (xh <= self.layout.row_length)
        tf = np.where(ok, t, np.inf)
        face = tf.argmin(axis=1)
        t = tf[np.arange(len(face)), face]
        # Rough faces: stock sticks out of the rack face by up to face_roughness_m, varying along the row
        # (the same stock every time the drone passes), so the face the camera sees is ragged.
        hit_x = xh[np.arange(len(face)), face]
        p = c.face_roughness_m * self._face_roughness(face, hit_x)
        with np.errstate(divide="ignore", invalid="ignore"):
            t = np.where(np.isfinite(t), np.maximum(0.05, t - p / np.abs(s)), t)
        # Short end faces of each rack, at x = 0 and x = row_length.
        with np.errstate(divide="ignore", invalid="ignore"):
            te = (self._ends_x[None, :] - x0) / co[:, None]
            yh = y0 + te * s[:, None]
        half = self.layout.rack_depth / 2
        on_end = (np.abs(yh[:, :, None] - self._centers[None, None, :]) <= half).any(axis=2)
        t = np.minimum(t, np.where((te > 0) & on_end, te, np.inf).min(axis=1))
        if self.layout.closed_end:  # the end wall closing every lane
            with np.errstate(divide="ignore", invalid="ignore"):
                tw = (self.layout.row_length - x0) / co
            t = np.minimum(t, np.where(tw > 0, tw, np.inf))
        t = np.minimum(t, self._extra_hits(x0, y0, th, above))
        hit = (t <= max_r) & (t >= min_r) & (self.rng.random(len(t)) >= dropout)
        r = t[hit] + self.rng.normal(0, noise, hit.sum()) * (1 + t[hit] ** 2 / 4)
        return np.column_stack([r * np.cos(a[hit]), r * np.sin(a[hit])])

    def _scan_blocked(self) -> bool:
        """No depth: on the ground (the camera sees the floor) or above the racks."""
        return self.landed or self.z > self.layout.rack_height

    def _camera_xy(self) -> tuple[float, float]:
        """Where the depth camera is, in the map frame (the drone's centre: close enough)."""
        return self.x, self.y

    def _active_obstacles(self) -> list[tuple[float, float, float]]:
        obs = [(x, y, r) for x, y, r, t0, t1 in self.cfg.obstacles if t0 <= self.t < t1]
        # the other drones in the air, as a body of BODY_RADIUS (the crash check adds drone_radius to it)
        return obs + [(o.x, o.y, BODY_RADIUS) for o in self.others if o.z > 0.05 and not o.crashed]

    def _extra_hits(self, x0: float, y0: float, th: np.ndarray, above: float = 0.1) -> np.ndarray:
        """Ray distances to anything else in the warehouse: the obstacles, as upright cylinders (inf: nothing)."""
        t = np.full(len(th), np.inf)
        d = np.stack([np.cos(th), np.sin(th)], 1)
        for ox, oy, r in self._active_obstacles():
            o = np.array([ox - x0, oy - y0])
            along = d @ o
            miss2 = o @ o - along**2
            hit = (along > 0) & (miss2 <= r * r)
            t = np.where(hit, np.minimum(t, along - np.sqrt(np.maximum(r * r - miss2, 0))), t)
        return np.minimum(t, self._overhang_hits(x0, y0, th, above))

    def _overhang_hits(self, x0: float, y0: float, th: np.ndarray, above: float = 0.1) -> np.ndarray:
        """Ray distances to the things sticking out into the lane whose lowest point is less than `above` over the
        drone (inf: none)."""
        ov = self._ov[(self._ov[:, 3] <= self.z + above) & (self.z <= self._ov[:, 4])]
        if not len(ov):
            return np.full(len(th), np.inf)
        co, s = np.cos(th)[:, None], np.sin(th)[:, None]
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (ov[None, :, 0] - x0) / co
            y = y0 + t * s
        lo, hi = np.minimum(ov[:, 1], ov[:, 2]), np.maximum(ov[:, 1], ov[:, 2])
        t = np.where((t > 0) & (y >= lo[None]) & (y <= hi[None]), t, np.inf)
        return t.min(axis=1)

    def _face_roughness(self, face: np.ndarray, x: np.ndarray) -> np.ndarray:
        """How far (0..1 of face_roughness_m) stock sticks out at position x along a rack face."""
        with np.errstate(invalid="ignore"):
            w = np.sin(self._fol_k[face] * x[:, None] + self._fol_ph[face]).mean(axis=1)
        return np.nan_to_num(np.clip(0.5 + w, 0.0, 1.0))

    # ---- simulation ---------------------------------------------------------------------
    def step(self, dt: float) -> None:
        c = self.cfg
        self.t += dt
        if not self.armed or self.crashed:
            self.vx = self.vy = self.vz = 0.0
            return
        # The command the flight controller acts on now is the one sent command_delay_s ago.
        self._cmd_q.append((self.t, self.cmd))
        while len(self._cmd_q) > 1 and self._cmd_q[1][0] <= self.t - c.command_delay_s:
            self._cmd_q.popleft()
        cmd = self._cmd_q[0][1]
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        tvx = cy * cmd.vx - sy * cmd.vy
        tvy = sy * cmd.vx + cy * cmd.vy
        airborne = self.z > 0.05
        if airborne:  # Ornstein-Uhlenbeck gusts
            self.wind += -self.wind * dt / c.wind_tau_s + c.wind_sigma * math.sqrt(2 * dt / c.wind_tau_s) * (
                self.rng.normal(size=2)
            )
        else:
            self.wind[:] = 0.0
        # The flight controller's velocity loop sees the real ground velocity (own effort + gust) and
        # closes on it, so steady wind is rejected and only fast changes in the gust leak through.
        k = min(1.0, dt / c.velocity_lag_s)
        self.vx += (tvx - (self.vx + self.wind[0])) * k
        self.vy += (tvy - (self.vy + self.wind[1])) * k
        self.vz += (cmd.vz - self.vz) * k
        if not airborne:
            self.vx = self.vy = 0.0  # no sliding along the floor
        dx, dy = (self.vx + self.wind[0]) * dt, (self.vy + self.wind[1]) * dt
        self.x += dx
        self.y += dy
        self.z = max(0.0, self.z + self.vz * dt)
        if airborne:
            self.yaw = (self.yaw + max(-1.0, min(1.0, cmd.yaw_rate)) * dt + math.pi) % (2 * math.pi) - math.pi

        dist = math.hypot(dx, dy)
        if dist > 0:
            self.drift[:2] += self.rng.normal(0, c.vo_drift_per_sqrt_m * math.sqrt(dist), 2)
            self.drift[2] += self.rng.normal(0, c.vo_yaw_drift_per_sqrt_m * math.sqrt(dist))
        self.battery = max(
            0.0, self.battery - (c.hover_drain_pct_s * dt if airborne else 0.01 * dt) - c.move_drain_pct_per_m * dist
        )
        why = None
        if airborne and self.layout.in_rack(self.x, self.y, margin=c.drone_radius):
            why = "flew into a rack"
        elif airborne and self.layout.closed_end and self.x > self.layout.row_length - c.drone_radius:
            why = "flew into the end wall"
        elif self.battery <= 0 and airborne:
            why = "battery empty in the air"
        elif airborne and any(
            math.hypot(self.x - ox, self.y - oy) < r + c.drone_radius for ox, oy, r in self._active_obstacles()
        ):
            why = "flew into something"
        if why and not self.crashed:
            self.crashed, self.crash_reason = True, why
