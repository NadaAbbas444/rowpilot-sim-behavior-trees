"""A warehouse AGV: the warehouse's ground robot, simulated, and its mission as a behaviour tree.

The AGV (automated guided vehicle) is a long, low chassis that drives the aisles on a guide line: a line
painted down the middle of each aisle, which a sensor under its front follows. Here it carries a RealSense
D435i at the front and is driven by plain motor control: the tree sends a forward speed and a turn rate
(differential drive); there is no flight controller.

How it moves (AgvSim):
  - off a line, in the cross-aisle: drives and turns on the spot, a first-order motor lag;
  - picking up a line: when its front reaches the line start (x = 0) lined up with an aisle's line (within
    line_tol_m across and line_tol_deg in heading), the line sensor has it; arriving badly lined up, the
    line sensor misses it and the AGV makes a safety stop (an AGV never drives into an aisle unguided);
  - on a line: forward and back only, the line follower holding it on the line; past the end of the line it
    makes a safety stop; reversing until its front is off the line start puts it back in the cross-aisle.
How it knows where it is: on a line, the line fixes its position across the aisle and its heading, and the
wheels measure how far along it is; off a line, its wheel odometry, from where it left the line (or the dock):
a short trip (WheelOdometry). Visual odometry (OpenVINS) runs too, as an independent check: lost for long off
a line, the AGV stops (it cannot tell whether its wheels slip). In Gazebo, OpenVINS on the AGV was 10-20 cm
off after every start and stop, which is why the wheels lead.

The mission (build_agv_tree), per lane: GoToLineStart -> PickUpLine -> DriveAlongLine (to the line
end, stopping for anything in the way) -> ReverseOut (back off the guide line; the lane is done), then home to
the dock. The safety guard is the drone's, with stopping and docking in place of hovering and landing:

Root (Sequence, re-evaluated every tick)
├── SafetyGuard (Selector)
│   ├── AllHealthy: NotAborted, BatteryAboveReserve, LocalizationOK (visual odometry, or on the guide line)
│   └── Failsafe
│       ├── PoseGlitch: VOLostBriefly -> Stop             pause off a line, then resume
│       ├── EmergencyStop: MustStopNow -> StopHere       battery critical / lost off a line
│       └── ReturnAndDock: MotorsOn -> ReverseOut -> ReturnToDock -> Dock   low battery / a failed step
└── Mission: Preflight, Lane 1 .. Lane n, ReturnToDock, Dock
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass, field

import numpy as np
import py_trees
from py_trees.common import Status

from .control import Command, clamp
from .layout import WarehouseLayout
from .mission import (
    BatteryAboveReserve,
    Condition,
    MissionContext,
    Node,
    NotAborted,
    Once,
    Preflight,
    VOLostBriefly,
    peer_guard,
)
from .sim import BODY_RADIUS, SimConfig, SimVehicle
from .vehicle import VehicleState


@dataclass
class AgvConfig:
    length: float = 1.5  # m, chassis
    width: float = 0.6  # m
    camera_height: float = 0.8  # m, the D435i on the front of the chassis
    max_speed: float = 1.0  # m/s
    max_turn_rate: float = 0.8  # rad/s, turning on the spot off a line
    motor_lag_s: float = 0.25
    line_tol_m: float = 0.06  # lined up this well with the guide line to mount (the line starts' lead-in guides it)
    line_tol_deg: float = 4.0
    odometry_noise_per_sqrt_m: float = 0.002  # wheel odometry along a line
    # wheel odometry off a line: a scale error per run (tyres), noise per metre and per radian turned
    wheel_scale_err: float = 0.005
    wheel_turn_err: float = 0.01
    wheel_noise_per_sqrt_m: float = 0.003
    wheel_turn_noise_per_sqrt_rad: float = 0.005
    idle_drain_pct_s: float = 0.01  # electronics and sensors
    move_drain_pct_per_m: float = 0.04
    # Things in the way, (x, y, radius, from s, until s): a worker, a pallet truck in a lane.
    obstacles: list[tuple[float, float, float, float, float]] = field(default_factory=list)


def cross_aisle_x(layout: WarehouseLayout, cfg: AgvConfig) -> float:
    """The line in the cross-aisle the AGV drives along between lanes: its front 1.5 m short of the
    line starts, a straight run to line up on, and it turns on the spot clear of the racks and of
    the facade behind."""
    return -cfg.length / 2 - 1.5


def line_start_approach(layout: WarehouseLayout, cfg: AgvConfig, lane: int) -> tuple[float, float]:
    """Where the AGV lines up for an aisle's guide line (its centre), facing along the racks."""
    return (cross_aisle_x(layout, cfg), layout.lane_center_y(lane))


def line_end_stop(layout: WarehouseLayout, cfg: AgvConfig, clearance: float = 0.5) -> float:
    """The AGV's centre x where it stops at the far end of the guide line, its front clearance short."""
    return layout.row_length - clearance - cfg.length / 2


AGV_BODY_RADIUS = 0.35  # m: another agv, as this one's footprint check sees it (rowpilot.fleet)


def dock_yaw(layout: WarehouseLayout, home: tuple[float, float] | None) -> float:
    """Which way an AGV stands at its dock: along the rows, facing them."""
    return 0.0


def dock_xy(layout: WarehouseLayout) -> tuple[float, float]:
    return layout.home


def planned_route(layout: WarehouseLayout, cfg: AgvConfig | None = None) -> list[tuple[float, float]]:
    """The AGV's intended path (its centre): along the cross-aisle line, up each aisle's guide line to the stop
    short of the line end and back out, then home to the dock."""
    cfg = cfg or AgvConfig()
    hx = cross_aisle_x(layout, cfg)
    route = [dock_xy(layout)]
    for i in range(layout.n_lanes):
        y = layout.lane_center_y(i)
        route += [(hx, y), (line_end_stop(layout, cfg), y), (hx, y)]
    return route + [dock_xy(layout)]


# ---- the guide lines' rules: shared by the Python simulator (AgvSim) and Gazebo (agv_gazebo.py) ----------


def footprint(x: float, y: float, yaw: float, cfg: AgvConfig) -> np.ndarray:
    """Corners and edge midpoints of the chassis, map frame."""
    h, w = cfg.length / 2, cfg.width / 2
    pts = np.array([[a * h, b * w] for a in (-1, 0, 1) for b in (-1, 0, 1) if (a, b) != (0, 0)])
    c, s = math.cos(yaw), math.sin(yaw)
    return pts @ np.array([[c, s], [-s, c]]) + [x, y]


def front(x: float, y: float, yaw: float, cfg: AgvConfig) -> tuple[float, float]:
    h = cfg.length / 2
    return x + h * math.cos(yaw), y + h * math.sin(yaw)


def near_wall_x(layout: WarehouseLayout) -> float:
    """The near facade (gazebo_world.infrastructure)."""
    return layout.home[0] - 2.0


def mount(layout: WarehouseLayout, cfg: AgvConfig, x: float, y: float, yaw: float) -> tuple[int | None, str]:
    """The chassis has just reached the line start (x = 0) driving forwards: (the lane whose line it is
    now on, "") if lined up with them; (None, crash reason) if it missed its guide line at the aisle entry: safety stop;
    (None, "") if it is not at a lane (the floor collision check then decides)."""
    fy = front(x, y, yaw, cfg)[1]
    lane = layout.nearest_lane(fy)
    if abs(fy - layout.lane_center_y(lane)) > layout.path_width / 2:
        return None, ""
    lined_up = abs(y - layout.lane_center_y(lane)) <= cfg.line_tol_m and abs(yaw) <= math.radians(cfg.line_tol_deg)
    return (lane, "") if lined_up else (None, "missed its guide line at the aisle entry: safety stop")


def floor_collision(layout: WarehouseLayout, cfg: AgvConfig, x: float, y: float, yaw: float) -> str:
    """Why the chassis, off a line, is touching something or stopped ("" if it is not)."""
    y0, y1 = -layout.pitch - 1.0, layout.n_lanes * layout.pitch + 1.0
    for px, py in footprint(x, y, yaw, cfg):
        if layout.in_rack(px, py):
            return "drove into a rack"
        if px < near_wall_x(layout) or not (y0 < py < y1):
            return "drove into the warehouse wall"
        if px > 0.0:  # only on the guide line past the line start
            return "drove into an aisle off its guide line: safety stop"
    return ""


def past_line_end(layout: WarehouseLayout, cfg: AgvConfig, x: float) -> bool:
    """On the guide line (heading along +x), past the end of them."""
    return x + cfg.length / 2 > layout.row_length - 0.05


def off_line_start(cfg: AgvConfig, x: float) -> bool:
    """On the guide line, reversed until the front is off the line start: back in the cross-aisle."""
    return x + cfg.length / 2 < 0.0


class WheelOdometry:
    """Dead reckoning from the wheel encoders off a line, from the last known pose (the dock, or where
    the AGV left the guide line). Errors: a scale error per run on distance and on turning (tyre wear and
    pressure, turning on the spot), and noise per metre and per radian (slip)."""

    def __init__(self, cfg: AgvConfig, rng: np.random.Generator, x: float, y: float, yaw: float):
        self.cfg, self.rng = cfg, rng
        self.scale = 1.0 + rng.normal(0, cfg.wheel_scale_err)
        self.turn_scale = 1.0 + rng.normal(0, cfg.wheel_turn_err)
        self.reset(x, y, yaw)

    def reset(self, x: float, y: float, yaw: float) -> None:
        self.x, self.y, self.yaw = x, y, yaw

    def update(self, v: float, w: float, dt: float) -> None:
        c = self.cfg
        ds, dyaw = v * dt * self.scale, w * dt * self.turn_scale
        if ds:
            ds += self.rng.normal(0, c.wheel_noise_per_sqrt_m * math.sqrt(abs(v) * dt))
        if dyaw:
            dyaw += self.rng.normal(0, c.wheel_turn_noise_per_sqrt_rad * math.sqrt(abs(w) * dt))
        mid = self.yaw + dyaw / 2
        self.x += ds * math.cos(mid)
        self.y += ds * math.sin(mid)
        self.yaw = (self.yaw + dyaw + math.pi) % (2 * math.pi) - math.pi


class AgvSim(SimVehicle):
    """The warehouse AGV in the warehouse; the Vehicle interface, as SimVehicle for the drone."""

    robot = "agv"

    def __init__(
        self,
        layout: WarehouseLayout,
        cfg: SimConfig | None = None,
        agv: AgvConfig | None = None,
        home: tuple[float, float] | None = None,
    ):
        super().__init__(layout, cfg, home)
        self.tc = agv or AgvConfig()
        self.x, self.y = home or dock_xy(layout)  # its dock: its spot in a fleet (rowpilot.fleet)
        self.yaw = dock_yaw(layout, home)
        self.z = 0.0
        self.v = self.w = 0.0  # forward speed, turn rate
        self.line: int | None = None
        self.crash_reason: str | None = None
        self.odo_err = 0.0
        self.wheels = WheelOdometry(self.tc, np.random.default_rng(7000 + self.cfg.seed), self.x, self.y, self.yaw)

    # ---- geometry --------------------------------------------------------------------------
    def _front(self) -> tuple[float, float]:
        return front(self.x, self.y, self.yaw, self.tc)

    def _footprint(self) -> np.ndarray:
        return footprint(self.x, self.y, self.yaw, self.tc)

    def _camera_xy(self) -> tuple[float, float]:
        return self._front()

    def _scan_blocked(self) -> bool:
        return False  # the camera is always below the top of the racks

    def _active_obstacles(self) -> list[tuple[float, float, float]]:
        obs = [(x, y, r) for x, y, r, t0, t1 in self.tc.obstacles if t0 <= self.t < t1]
        # a fleet: what of the others is down here (other AGVs; drones on the floor, not those flying over)
        for o in self.others:
            if isinstance(o, AgvSim):
                obs.append((o.x, o.y, AGV_BODY_RADIUS))
            elif o.z < 0.3:
                obs.append((o.x, o.y, BODY_RADIUS))
        return obs

    # ---- Vehicle interface -------------------------------------------------------------------
    @property
    def landed(self) -> bool:
        """Standing still."""
        return abs(self.v) < 0.01 and abs(self.w) < 0.01

    @property
    def at_rest(self) -> bool:
        """Finished: motors off. (Standing still is not enough: it stands still waiting for a worker.)"""
        return not self.armed and self.landed

    def state(self) -> VehicleState:
        if self.line is not None:  # a guide line: across-lane position and heading fixed, distance from the wheels
            ex, ey, eyaw = self.x + self.odo_err, self.y, 0.0
        else:  # off a line: wheel odometry since the line or the dock
            ex, ey, eyaw = self.wheels.x, self.wheels.y, self.wheels.yaw
        return VehicleState(
            self.t, ex, ey, 0.0, eyaw, self.vo_healthy(), self.battery, self.armed, self.landed, self.line
        )

    def disarm(self) -> None:
        if self.landed:
            self.armed = False
            self.cmd = Command()

    def land(self) -> None:
        """Stop where it is."""
        self.cmd = Command()

    # ---- simulation ------------------------------------------------------------------------
    def _crash(self, reason: str) -> None:
        self.crashed, self.crash_reason = True, reason
        self.v = self.w = 0.0

    def step(self, dt: float) -> None:
        tc = self.tc
        self.t += dt
        self.battery = max(0.0, self.battery - tc.idle_drain_pct_s * dt)
        if not self.armed or self.crashed or self.battery <= 0:
            self.v = self.w = 0.0
            return
        k = min(1.0, dt / tc.motor_lag_s)
        self.v += (clamp(self.cmd.vx, -tc.max_speed, tc.max_speed) - self.v) * k
        w_target = 0.0 if self.line is not None else clamp(self.cmd.yaw_rate, -tc.max_turn_rate, tc.max_turn_rate)
        self.w += (w_target - self.w) * k
        dist = abs(self.v) * dt
        lead_before = self._footprint()[:, 0].max()
        if self.line is not None:
            self.x += self.v * dt
            self.odo_err += self.rng.normal(0, tc.odometry_noise_per_sqrt_m * math.sqrt(dist)) if dist else 0.0
            if past_line_end(self.layout, tc, self.x):
                self._crash("ran past the end of its guide line: safety stop")
            elif off_line_start(tc, self.x):  # leaves the guide line knowing where it is: the wheels take over
                self.wheels.reset(self.x + self.odo_err, self.layout.lane_center_y(self.line), 0.0)
                self.line = None
        else:
            self.yaw = (self.yaw + self.w * dt + math.pi) % (2 * math.pi) - math.pi
            self.x += self.v * math.cos(self.yaw) * dt
            self.y += self.v * math.sin(self.yaw) * dt
            self.wheels.update(self.v, self.w, dt)
            if lead_before < 0.0 <= self._footprint()[:, 0].max() and self.v > 0:  # reaches the line start
                lane, why = mount(self.layout, tc, self.x, self.y, self.yaw)
                if why:
                    self._crash(why)
                elif lane is not None:
                    self.line = lane
                    self.y, self.yaw, self.w = self.layout.lane_center_y(lane), 0.0, 0.0
                    self.odo_err = 0.0
            if not self.crashed and self.line is None:
                why = floor_collision(self.layout, tc, self.x, self.y, self.yaw)
                if why:
                    self._crash(why)
        if not self.crashed:
            for ox, oy, r in self._active_obstacles():
                if np.min(np.hypot(*(self._footprint() - [ox, oy]).T)) < r:
                    self._crash("ran into an obstacle")
        self.battery = max(0.0, self.battery - tc.move_drain_pct_per_m * dist)


# ---- motor control ----------------------------------------------------------------------------


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def drive_to(
    x: float, y: float, yaw: float, tx: float, ty: float, final_yaw: float | None, v_max: float = 0.6, tol: float = 0.04
) -> tuple[Command, bool]:
    """Differential drive to a point: turn on the spot towards it, drive with heading correction, then
    turn on the spot to the final heading. Returns (command, arrived)."""
    dx, dy = tx - x, ty - y
    d = math.hypot(dx, dy)
    if d > tol:
        along = dx * math.cos(yaw) + dy * math.sin(yaw)
        if d < 0.7 and abs(along) > 0.85 * d:  # close and (nearly) in line: straight there, forwards or back
            return Command(vx=clamp(1.0 * along, -0.3, 0.3), yaw_rate=0.0), False
        e = wrap(math.atan2(dy, dx) - yaw)
        if abs(e) > math.radians(20):  # turn on the spot first
            return Command(yaw_rate=clamp(1.5 * e, -0.8, 0.8)), False
        return Command(vx=min(v_max, 0.8 * d + 0.08), yaw_rate=clamp(2.0 * e, -0.8, 0.8)), False
    if final_yaw is not None:
        e = wrap(final_yaw - yaw)
        if abs(e) > math.radians(1.0):
            return Command(yaw_rate=math.copysign(max(0.05, min(0.6, 1.5 * abs(e))), e)), False
    return Command(), True


def follow_line(y: float, yaw: float, line_y: float, speed: float) -> Command:
    """Drive along +x keeping on y = line_y: heading and offset feedback (a Stanley-like law)."""
    return Command(vx=speed, yaw_rate=clamp(-1.6 * wrap(yaw) - 2.2 * (y - line_y), -0.5, 0.5))


# ---- conditions -------------------------------------------------------------------------------


class LocalizationOK(Condition):
    """Visual odometry is tracking, or the AGV is on the guide line (where it does not need it)."""

    def check(self) -> bool:
        return self.ctx.s.vo_healthy or self.ctx.s.on_line is not None


class OnLine(Condition):
    def check(self) -> bool:
        return self.ctx.s.on_line is not None


class MotorsOn(Condition):
    def check(self) -> bool:
        return self.ctx.s.armed


class MustStopNow(Condition):
    """Battery critical, or visual odometry lost too long off a line: stop where it is."""

    def check(self) -> bool:
        c, p = self.ctx, self.ctx.params
        if c.s.battery_pct <= p.critical_battery_pct:
            c.abort("battery critical")
        elif not c.s.vo_healthy and c.s.on_line is None and c.vo_lost_for() >= p.vo_glitch_timeout_s:
            c.abort("visual odometry lost")
        return c.abort_reason in ("battery critical", "visual odometry lost")


# ---- actions ----------------------------------------------------------------------------------


def agv_config(ctx: MissionContext) -> AgvConfig:
    return getattr(ctx.vehicle, "tc", None) or AgvConfig()


class Stop(Node):
    """Stand still (always RUNNING): wait out a short loss of visual odometry."""

    def initialise(self) -> None:
        self.log("stopped, waiting")

    def update(self) -> Status:
        self.ctx.vehicle.send(Command())
        return Status.RUNNING


class StopHere(Node):
    """Stop where it is and switch the motors off."""

    def initialise(self) -> None:
        self.log("stopping")

    def update(self) -> Status:
        self.ctx.vehicle.send(Command())
        if self.ctx.s.landed:
            self.ctx.vehicle.disarm()
            self.log("stopped, motors off")
            return Status.SUCCESS
        return Status.RUNNING


TURN_CLEAR_M = 2.5  # turning on the spot: no other robot moving on the floor this close (a turn takes ~4 s)
LEAVE_CLEAR_M = 3.0  # leaving its dock: no robot with a lower name on the floor this close


def fleet_rules(ctx: MissionContext, cmd: Command) -> Command:
    """In a fleet: stop short of the other robots, and wait in a lane while its mouth is busy (peer_guard);
    turn on the spot only with no other robot moving on the floor near (its ends swing out 0.8 m, onto the
    cross-aisle's driving line from a dock); leave its dock only with no robot of a lower name on the floor
    near (one of two side by side goes first; the other waits off the driving line)."""
    tc = agv_config(ctx)
    s, hx = ctx.s, cross_aisle_x(ctx.layout, tc)
    peers = ctx.peer_list
    if s.x > hx - 0.6:  # out on the driving line: what stands still on the dock line is off its way
        dock_x = ctx.home[0]
        ctx.peer_list = [p for p in peers if p.moving or abs(p.x - dock_x) > 0.4]
    try:
        cmd = peer_guard(ctx, cmd, tc.width / 2, tc.length / 2, hx)
    finally:
        ctx.peer_list = peers
    me = fleet_name(ctx)
    on_floor = [p for p in ctx.peer_list if not p.parked and p.z < 0.3]
    line = single_track(ctx, cmd, hx)
    if line:
        if ctx.line_waiting_for != line:
            ctx.log("fleet", f"the AGVs' line is not free ({line}): waiting off it")
            ctx.line_waiting_for = line
        return Command()
    if ctx.line_waiting_for:
        ctx.log("fleet", f"the AGVs' line is free of {ctx.line_waiting_for}: going on")
        ctx.line_waiting_for = None
    near = []
    leaving = abs(cmd.vx) > 0.01 or abs(cmd.yaw_rate) > 0.01
    if leaving and math.hypot(s.x - ctx.home[0], s.y - ctx.home[1]) < 0.4 and not ctx.lanes_completed:
        # leaving its dock (off everyone's way): the robot with the lower name goes first
        near = [p.name for p in on_floor if p.name < me and math.hypot(p.x - s.x, p.y - s.y) < LEAVE_CLEAR_M]
    if not near and abs(cmd.vx) < 0.05 and abs(cmd.yaw_rate) > 0.02:
        near = [p.name for p in on_floor if p.moving and math.hypot(p.x - s.x, p.y - s.y) < TURN_CLEAR_M + p.radius]
    if near:
        if ctx.turn_waiting_for != near[0]:
            ctx.log("fleet", f"{near[0]} is near: waiting")
            ctx.turn_waiting_for = near[0]
        return Command()
    if ctx.turn_waiting_for:
        ctx.log("fleet", f"clear of {ctx.turn_waiting_for}: going on")
        ctx.turn_waiting_for = None
    return cmd


LINE_HALF_M = 0.6  # an AGV this close to the cross-aisle's driving line is on it


def single_track(ctx: MissionContext, cmd: Command, hx: float) -> str | None:
    """The AGVs share one driving line along the cross-aisle, one at a time, like a single-track railway:
    about to go onto it (backing out of a lane, or leaving its dock), an AGV waits while another agv is
    on it, or one with a lower name waits to go onto it too. Returns who it waits for (None: go)."""
    s = ctx.s
    if abs(s.x - hx) < LINE_HALF_M or not (abs(cmd.vx) > 0.01 or abs(cmd.yaw_rate) > 0.01):
        return None  # on it already, or not going anywhere
    from_lane = -0.3 < s.x < 0.15 and cmd.vx < 0  # backing out of a lane, off the guide line
    leaving_dock = cmd.vx > 0.01 or (abs(cmd.vx) <= 0.01 and abs(cmd.yaw_rate) > 0.01)  # not backing in
    from_dock = leaving_dock and math.hypot(s.x - ctx.home[0], s.y - ctx.home[1]) < 0.4
    if not (from_lane or from_dock):
        return None
    me = fleet_name(ctx)
    for p in ctx.peer_list:
        if p.kind != "agv" or p.parked:
            continue
        if abs(p.x - hx) < LINE_HALF_M or (p.waiting and p.name < me):
            return p.name
    return None


def fleet_name(ctx: MissionContext) -> str:
    """This robot's name in its fleet (as its peers know it)."""
    return getattr(ctx, "name", "") or ""


class DriveTo(Once):
    """Drive off the lines through map-frame waypoints (differential drive), computed at the start."""

    def __init__(self, name, ctx, waypoints: Callable[[], list[tuple[float, float]]], final_yaw: float | None = None):
        super().__init__(name, ctx)
        self.waypoints_fn, self.final_yaw = waypoints, final_yaw

    def start(self) -> None:
        if self.ctx.s.on_line is not None:
            return
        self.wps = list(self.waypoints_fn())
        self.log("waypoints " + ", ".join(f"({x:.1f}, {y:.1f})" for x, y in self.wps))

    def run(self) -> Status:
        s = self.ctx.s
        if s.on_line is not None:
            return self.fail("on a guide line: reverse out first")
        while self.wps:
            last = len(self.wps) == 1
            cmd, arrived = drive_to(
                s.x, s.y, s.yaw, *self.wps[0], self.final_yaw if last else None, v_max=self.ctx.params.transit_speed
            )
            if not arrived:
                self.ctx.vehicle.send(fleet_rules(self.ctx, cmd))
                return Status.RUNNING
            self.wps.pop(0)
        self.ctx.vehicle.send(Command())
        return Status.SUCCESS


class GoToLineStart(DriveTo):
    """Along the cross-aisle to the start of an aisle's guide line, lined up to pick it up."""

    def __init__(self, name, ctx, lane: int):
        self.lane_idx = lane
        tc = agv_config(ctx)
        target = line_start_approach(ctx.layout, tc, lane)

        def route():
            s = ctx.s
            return [(cross_aisle_x(ctx.layout, tc), s.y), target]

        super().__init__(name, ctx, route, final_yaw=0.0)


class PickUpLine(Once):
    """Drive slowly onto the guide line until the line contact says so, on the lane's centre line, steering on
    visual odometry (re-localized at the previous line start, so it has drifted over a few metres only).
    Just before the line start it checks: not lined up, it backs up and tries again (MAX_TRIES).

    The depth camera is not used here: at the row ends it sees the ragged ends of the racks, not the
    lane's faces, and mixing it in made the line-up worse (measured: 2.8 cm error instead of 1.8 cm)."""

    SPEED = 0.25
    CHECK_AT = -0.25  # m: front this far before the line start: lined up, or back up
    BACK_TO = -1.0  # m: front back to here for another try
    TOL_M, TOL_DEG, MAX_TRIES = 0.03, 2.5, 3
    # m: give up this far past the line start (on the wheels' odometry, which is some 20 cm out after a long
    # drive along the cross-aisle from a dock in a fleet; on the guide line, the line contact says so at once)
    NO_CONTACT_PAST = 0.4

    def __init__(self, name, ctx, lane: int):
        super().__init__(name, ctx)
        self.lane_idx = lane

    def start(self) -> None:
        self.tries, self.backing = 1, False

    def errors(self) -> tuple[float, float]:
        """(offset of the AGV's centre from the lane centre line, heading off it), > 0 to the left."""
        s = self.ctx.s
        return s.y - self.ctx.layout.lane_center_y(self.lane_idx), wrap(s.yaw)

    def run(self) -> Status:
        c, s = self.ctx, self.ctx.s
        if s.on_line == self.lane_idx:
            c.vehicle.send(Command())
            self.log(f"on the guide line of lane {self.lane_idx + 1}")
            return Status.SUCCESS
        if s.on_line is not None:
            return self.fail(f"on the guide line of lane {s.on_line + 1}, not {self.lane_idx + 1}")
        front_x = s.x + agv_config(c).length / 2 * math.cos(s.yaw)
        ey, eh = self.errors()
        if self.backing:
            if front_x > self.BACK_TO:
                c.vehicle.send(Command(vx=-self.SPEED))
                return Status.RUNNING
            self.backing, self.tries = False, self.tries + 1
        if front_x > self.CHECK_AT and (abs(ey) > self.TOL_M or abs(eh) > math.radians(self.TOL_DEG)):
            if self.tries >= self.MAX_TRIES:
                return self.fail(f"could not line up with the guide line in {self.MAX_TRIES} tries")
            self.log(f"not lined up ({ey:+.2f} m, {math.degrees(eh):+.1f} deg): backing up to try again")
            self.backing = True
            c.vehicle.send(Command(vx=-self.SPEED))
            return Status.RUNNING
        if front_x > self.NO_CONTACT_PAST:
            return self.fail("no line contact past the line start")
        c.vehicle.send(follow_line(ey, eh, 0.0, self.SPEED))
        return Status.RUNNING


def obstacle_ahead(scan: np.ndarray, half_width: float = 0.4) -> float:
    """Distance to the nearest depth point straight ahead, within the AGV's width (inf: clear)."""
    if not len(scan):
        return math.inf
    ahead = scan[(scan[:, 0] > 0) & (np.abs(scan[:, 1]) < half_width)]
    return float(ahead[:, 0].min()) if len(ahead) else math.inf


class DriveAlongLine(Once):
    """Along the guide line to the far end (the wheels say how far), slowing down before the end, and
    stopping for anything in the way; waits for it to go, gives up after obstacle_timeout_s."""

    STOP_AT, SLOW_AT = 0.45, 1.5  # m: depth distance to an obstacle

    def __init__(self, name, ctx, lane: int, obstacle_timeout_s: float = 60.0):
        super().__init__(name, ctx)
        self.lane_idx, self.timeout = lane, obstacle_timeout_s
        self.end_x = line_end_stop(ctx.layout, agv_config(ctx))

    def start(self) -> None:
        self.blocked_since: float | None = None

    def run(self) -> Status:
        c, s = self.ctx, self.ctx.s
        if s.on_line != self.lane_idx:
            return self.fail(f"not on the guide line of lane {self.lane_idx + 1}")
        left = self.end_x - s.x
        if left <= 0.03:
            c.vehicle.send(Command())
            self.log(f"at the end of lane {self.lane_idx + 1}")
            return Status.SUCCESS
        speed = clamp(0.7 * left, 0.08, c.params.sweep_speed)
        gap = obstacle_ahead(c.vehicle.depth_scan())
        if gap < self.STOP_AT:
            if self.blocked_since is None:
                self.blocked_since = s.t
                self.log(f"something {gap:.2f} m ahead: waiting")
            if s.t - self.blocked_since > self.timeout:
                return self.fail("lane blocked")
            c.vehicle.send(Command())
            return Status.RUNNING
        if self.blocked_since is not None:
            self.log(f"clear after {s.t - self.blocked_since:.0f}s, carrying on")
            self.blocked_since = None
        if gap < self.SLOW_AT:
            speed = min(speed, 0.15)
        c.vehicle.send(Command(vx=speed))
        return Status.RUNNING


class ReverseOut(Once):
    """Back along the guide line and off it, into the cross-aisle; the lane is done when final."""

    def __init__(self, name, ctx, lane: int | None = None, final: bool = True):
        super().__init__(name, ctx)
        self.lane_idx, self.final = lane, final

    def run(self) -> Status:
        c, s = self.ctx, self.ctx.s
        stop_x = cross_aisle_x(c.layout, agv_config(c)) + 0.5
        if s.on_line is None and s.x <= stop_x:
            c.vehicle.send(Command())
            if self.final and self.lane_idx is not None:
                c.lanes_completed.append(self.lane_idx)
                self.log(f"lane {self.lane_idx + 1} done")
            return Status.SUCCESS
        if s.on_line is None and s.x > 0.0:
            return self.fail("not on a guide line")
        c.vehicle.send(fleet_rules(c, Command(vx=-clamp(0.8 * (s.x - stop_x) + 0.1, 0.1, c.params.sweep_speed))))
        return Status.RUNNING


class FailsafeReverseOut(ReverseOut):
    """ReverseOut as the start of a failsafe return (marks the mission aborted: battery low); does
    nothing if the AGV is already off the lines."""

    def __init__(self, name, ctx):
        super().__init__(name, ctx, None, final=False)

    def start(self) -> None:
        self.ctx.abort("battery low")

    def run(self) -> Status:
        if self.ctx.s.on_line is None and self.ctx.s.x < 0:
            return Status.SUCCESS
        return super().run()


def dock_route(ctx: MissionContext) -> list[tuple[float, float]]:
    """Along the cross-aisle line, never between the racks, then to the dock."""
    tc = agv_config(ctx)
    hx = cross_aisle_x(ctx.layout, tc)
    if not in_fleet_dock(ctx):
        return [(hx, ctx.s.y), ctx.home]
    return [(hx, ctx.s.y), (hx, ctx.home[1])]  # a fleet: along the line to in front of its dock (then backs in)


def in_fleet_dock(ctx: MissionContext) -> bool:
    """Its dock is a fleet's (rowpilot.fleet.homes): on the line behind the driving line, close to the wall,
    which it backs into straight, facing the rows, rather than turn on (ReturnToDock)."""
    return tuple(ctx.home) != tuple(ctx.layout.home)


class ReturnToDock(DriveTo):
    """Along the cross-aisle's driving line and to the dock. A fleet's dock: to in front of it on the line, facing
    the rows, then backing straight in (no turning near the wall and the other docks)."""

    BACK_SPEED = 0.3

    def __init__(self, name, ctx):
        super().__init__(name, ctx, lambda: dock_route(ctx), final_yaw=dock_yaw(ctx.layout, ctx.home))

    def start(self) -> None:
        super().start()
        self.backing = False

    def run(self) -> Status:
        c = self.ctx
        if not self.backing:
            st = super().run()
            if st != Status.SUCCESS or not in_fleet_dock(c):
                return st
            self.backing = True
        s, hx = c.s, c.home[0]
        if s.x <= hx + 0.03:
            c.vehicle.send(Command())
            return Status.SUCCESS
        ey = s.y - c.home[1]  # backing: keep on the dock's line
        speed = clamp(0.8 * (s.x - hx) + 0.05, 0.05, self.BACK_SPEED)
        c.vehicle.send(fleet_rules(c, Command(vx=-speed, yaw_rate=clamp(1.5 * ey - 1.0 * wrap(s.yaw), -0.3, 0.3))))
        return Status.RUNNING


class Dock(Once):
    """At the dock: stop and switch the motors off (stays done)."""

    def start(self) -> None:
        self.log("docking")

    def run(self) -> Status:
        self.ctx.vehicle.send(Command())
        if self.ctx.s.landed:
            self.ctx.vehicle.disarm()
            return Status.SUCCESS
        return Status.RUNNING


# ---- tree -------------------------------------------------------------------------------------


def agv_lane(ctx: MissionContext, i: int) -> py_trees.behaviour.Behaviour:
    n = f"Lane {i + 1}"
    return py_trees.composites.Sequence(
        n,
        memory=False,
        children=[
            GoToLineStart(f"{n}: GoToLineStart", ctx, i),
            PickUpLine(f"{n}: PickUpLine", ctx, i),
            DriveAlongLine(f"{n}: DriveAlongLine", ctx, i),
            ReverseOut(f"{n}: ReverseOut", ctx, i),
        ],
    )


def build_agv_tree(ctx: MissionContext) -> py_trees.behaviour.Behaviour:
    Seq, Sel = py_trees.composites.Sequence, py_trees.composites.Selector
    guard = Sel(
        "SafetyGuard",
        memory=False,
        children=[
            Seq(
                "AllHealthy",
                memory=False,
                children=[
                    NotAborted("NotAborted", ctx),
                    BatteryAboveReserve("BatteryAboveReserve", ctx),
                    LocalizationOK("LocalizationOK", ctx),
                ],
            ),
            py_trees.decorators.SuccessIsFailure(
                "Failsafe",
                Sel(
                    "FailsafeChoice",
                    memory=False,
                    children=[
                        Seq(
                            "PoseGlitch",
                            memory=False,
                            children=[VOLostBriefly("VOLostBriefly", ctx), Stop("Stop", ctx)],
                        ),
                        Seq(
                            "EmergencyStop",
                            memory=False,
                            children=[MustStopNow("MustStopNow", ctx), StopHere("StopHere", ctx)],
                        ),
                        Seq(
                            "ReturnAndDock",
                            memory=False,
                            children=[
                                MotorsOn("MotorsOn", ctx),
                                FailsafeReverseOut("Failsafe: ReverseOut", ctx),
                                ReturnToDock("Failsafe: ReturnToDock", ctx),
                                Dock("Failsafe: Dock", ctx),
                            ],
                        ),
                    ],
                ),
            ),
        ],
    )
    mission = Seq(
        "Mission",
        memory=False,
        children=[
            Preflight("Preflight", ctx),
            *[agv_lane(ctx, i) for i in ctx.lanes],  # every lane, or its share in a fleet
            ReturnToDock("ReturnToDock", ctx),
            Dock("Dock", ctx),
        ],
    )
    return Seq("Root", memory=False, children=[guard, mission])
