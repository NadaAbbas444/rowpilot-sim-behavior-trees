"""The sweep mission as a behaviour tree (py_trees).

Root (Sequence, re-evaluated every tick)
├── SafetyGuard (Selector)
│   ├── AllHealthy (Sequence): NotAborted, BatteryAboveReserve, VOHealthy, PathClear
│   └── Failsafe -> reported as FAILURE when it finishes, which ends the run
│       ├── VOGlitch (Sequence): VOLostBriefly, Hover        <- pauses the mission, then resumes
│       ├── EmergencyLand (Sequence): MustLandNow, LandHere  <- battery critical or VO lost too long
│       ├── Blocked (Sequence): PathBlockedBriefly, HoldForObstacle  <- something close ahead: wait
│       └── ReturnAndLand (Sequence): Airborne, ReturnHome, Land  <- low battery or a failed step
└── Mission (Sequence)
    ├── Preflight, Takeoff
    ├── Lane 1 (Sequence): GoToEntry, Align, Sweep in, TurnAround, Sweep out, Exit
    ├── ...         (closed lanes, the default; open lanes: GoToEntry, Align, Sweep, Exit)
    └── ReturnHome, Land

Because the guard sits in front of the mission and both are re-ticked every tick, a failing check
interrupts whatever mission node is running. Mission nodes are therefore written to be re-entrant:
each one remembers when it has finished (ctx.done), so after a VO glitch the mission picks up at
the node that was running instead of starting over.

Near-range obstacle check: every tick the context measures how far the nearest thing straight ahead is,
within the drone's width and at about its height (front_clearance), from all its depth sensors: the
stereo depth, and near-range sensors where it has them (the Lacewing's VL53L8s see from 2 cm, where the
stereo depth sees nothing under ~25 cm). Every forward velocity the mission sends is capped so that the
drone can stop short of it (MissionContext.send: (clearance - obstacle_stop_m) / obstacle_stop_time_s);
closer than obstacle_stop_m, PathClear fails and the drone holds position, backing off gently to keep that
distance; blocked for longer than obstacle_wait_s, the mission is aborted ("path blocked") and the drone
flies home.

In a fleet (rowpilot.fleet) the robots also share where they are, as real ones would over the radio
(MissionContext.peers: each one's own estimate). A peer in the way ahead counts for front_clearance like
anything the sensors see, so a robot also stops for one its sensors miss; and a robot leaving a lane waits
inside it while a peer is at the lane's mouth (sensors look ahead, not to the side, where it comes from).
Both are in peer_guard, which the AGV's driving nodes use too. Your own multi-robot logic can read
ctx.peer_list the same way.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass, field, replace

import numpy as np
import py_trees
from py_trees.common import Status

from .control import Command, LaneFollower, altitude_hold, clamp, goto_command
from .layout import WarehouseLayout
from .perception import LaneEstimate, LaneFilter, estimate_lane
from .vehicle import Vehicle, VehicleState


@dataclass
class MissionParams:
    altitude: float = 1.5
    sweep_speed: float = 0.8
    transit_speed: float = 1.0
    min_start_battery_pct: float = 40.0
    reserve_battery_pct: float = 25.0  # below this: stop sweeping and fly home
    critical_battery_pct: float = 12.0  # below this: land where you are
    vo_glitch_timeout_s: float = 3.0  # hover this long waiting for VO, then land
    align_timeout_s: float = 20.0
    lane_lost_timeout_s: float = 5.0
    lane_fix_gain: float = 0.05  # how strongly lane perception corrects the VO cross-track drift
    # Near-range obstacle check (distances from the drone's centre; its nose is ~0.2 m ahead of it)
    obstacle_stop_m: float = 0.5  # anything this close ahead: stop and hold (~0.3 m from the nose)
    obstacle_clear_m: float = 0.7  # ... until it is this far again (or gone)
    # Slow down so as to stop by obstacle_stop_m: the flight controller answers ~0.5 s late, then with a 0.3 s
    # lag; 2.5 s stops it 7+ cm short in the Python simulator at 0.8 m/s, 4+ cm at 1.2 (tests/test_mission.py)
    obstacle_stop_time_s: float = 2.5
    obstacle_half_width_m: float = 0.3  # the corridor ahead that must be clear: the drone's half width + margin
    obstacle_height_m: float = 0.3  # ... and this far above and below it
    obstacle_wait_s: float = 15.0  # blocked this long: give up (abort: fly home)
    obstacle_backoff_m: float = 0.3  # backs off at most this far from where it stopped (it cannot see behind)


@dataclass(frozen=True)
class Peer:
    """Another robot of the fleet, as it says where it is (its own estimate, map frame)."""

    name: str
    x: float
    y: float
    z: float
    radius: float  # its footprint, as a circle (m)
    kind: str = "drone"  # or "agv"
    parked: bool = False  # motors off at its spot, off everyone's way
    moving: bool = True  # driving, flying or turning (False: standing still, for now)
    waiting: bool = False  # waiting for another robot (to go first, or to get out of the way)


PEER_MARGIN_M = 0.4  # around other robots of a fleet, on top of the obstacle check's corridor and stop distance
MOUTH_CLEAR_M = 2.5  # a lane's mouth is busy while a peer is this close to it (plus its radius): about how
# far one comes along the cross-aisle while another crosses it on its way out of the lane


@dataclass
class MissionContext:
    vehicle: Vehicle
    layout: WarehouseLayout
    params: MissionParams = field(default_factory=MissionParams)
    dt: float = 0.1
    log_fn: Callable[[str, str], None] | None = None
    done: set[str] = field(default_factory=set)
    abort_reason: str | None = None
    vo_lost_since: float | None = None
    y_bias: float = 0.0  # lane-centric localization: correction added to the VO y estimate
    lane: LaneEstimate = field(default_factory=LaneEstimate)  # filtered over time
    lane_filter: LaneFilter = field(default_factory=LaneFilter)
    lanes_completed: list[int] = field(default_factory=list)
    s: VehicleState | None = None
    # In a fleet (rowpilot.fleet): this drone's take-off spot and its share of the lanes (None: the layout's
    # home, every lane)
    home: tuple[float, float] | None = None
    lanes: list[int] | None = None
    peers: Callable[[], list[Peer]] | None = None  # a fleet: where the other robots are (None: alone)
    name: str = ""  # a fleet: this robot's name, as its peers know it
    peer_list: list[Peer] = field(default_factory=list)  # this tick's
    waiting_for: str | None = None  # the peer it waits for at a lane's mouth
    hold_at: tuple[float, float] | None = None  # where it waits (map frame, its estimate)
    turn_waiting_for: str | None = None  # an AGV: the peer it waits for before turning on the spot
    line_waiting_for: str | None = None  # an AGV: the AGV it waits for to have the driving line

    @property
    def waiting(self) -> bool:
        """Waiting for another robot of the fleet (it tells the others: Peer.waiting)."""
        return bool(self.waiting_for or self.turn_waiting_for or self.line_waiting_for)

    front_clearance: float = math.inf  # distance to the nearest thing ahead (m), see the module docstring
    blocked_since: float | None = None
    blocked_at: tuple[float, float] = (0.0, 0.0)  # where the drone was when it stopped (map frame, VO)
    obstacle_stops: int = 0  # how often the near-range check stopped the drone
    wants_forward: bool = False  # the last command asked to fly forward (not just to turn on the spot)

    def __post_init__(self) -> None:
        self.home = self.home or self.layout.home
        if self.lanes is None:
            self.lanes = list(range(self.layout.n_lanes))

    def pre_tick(self) -> None:
        """Read sensors once per tick, so every node in the tick sees the same snapshot."""
        raw = self.vehicle.state()
        self.s = replace(raw, y=raw.y + self.y_bias)
        if raw.vo_healthy:
            self.vo_lost_since = None
        elif self.vo_lost_since is None:
            self.vo_lost_since = raw.t
        scan = self.vehicle.depth_scan()
        self.lane = self.lane_filter.update(estimate_lane(scan, self.layout.path_width), raw.t)
        self._lane_fix()
        self.peer_list = list(self.peers()) if self.peers else []
        self._near_range(scan)

    def _near_range(self, lane_scan: np.ndarray) -> None:
        """front_clearance from the vehicle's obstacle scan (its depth sensors at its own height; a vehicle
        without one: the lane scan). Only in the air: on the ground the sensors see the floor."""
        s, p = self.s, self.params
        if s.landed or s.z < 0.3:
            self.front_clearance, self.blocked_since = math.inf, None
            return
        obstacle_scan = getattr(self.vehicle, "obstacle_scan", None)
        pts = obstacle_scan(p.obstacle_height_m, p.obstacle_half_width_m) if obstacle_scan else lane_scan
        # peers move: a wider corridor for them, and stop further short of them
        radio = peer_clearance(self, p.obstacle_half_width_m + PEER_MARGIN_M) - PEER_MARGIN_M
        self.front_clearance = min(clearance_ahead(pts, p.obstacle_half_width_m), radio)
        if self.blocked_since is not None:
            blocked = self.front_clearance < p.obstacle_clear_m
        else:  # turning on the spot close to a rack is fine: only stop what flies towards it
            blocked = self.front_clearance < p.obstacle_stop_m and self.wants_forward
        if blocked:
            if self.blocked_since is None:
                self.blocked_since, self.blocked_at = s.t, (s.x, s.y)
                self.obstacle_stops += 1
                self.log("PathClear", f"something {self.front_clearance:.2f} m ahead: stopping")
        elif self.blocked_since is not None:
            self.log("PathClear", f"clear after {s.t - self.blocked_since:.1f}s")
            self.blocked_since = None

    def blocked_for(self) -> float:
        return 0.0 if self.blocked_since is None else self.s.t - self.blocked_since

    def _lane_fix(self) -> None:
        """Lane-centric localization. Inside a lane, the lane centre's map y is known, so the perceived
        offset tells us the drone's true y. Nudge the VO estimate towards it to cancel cross-track drift."""
        s, lay = self.s, self.layout
        if s.on_line is not None:  # on a guide line the position across the lane is known from the line
            return
        if not (s.vo_healthy and self.lane.valid and 0.5 < s.x < lay.row_length - 0.5):
            return
        if abs(math.sin(s.yaw)) > math.sin(math.radians(20)):  # only when pointing along the rows
            return
        lane_y = lay.lane_center_y(lay.nearest_lane(s.y))
        implied_y = lane_y - self.lane.lateral_offset * math.copysign(1.0, math.cos(s.yaw))
        self.y_bias += self.params.lane_fix_gain * (implied_y - s.y)
        self.s = replace(s, y=s.y + self.params.lane_fix_gain * (implied_y - s.y))

    def vo_lost_for(self) -> float:
        return 0.0 if self.vo_lost_since is None else self.s.t - self.vo_lost_since

    def abort(self, reason: str) -> None:
        if self.abort_reason is None:
            self.abort_reason = reason

    def log(self, node: str, msg: str) -> None:
        if self.log_fn:
            self.log_fn(node, msg)

    def send(self, cmd: Command) -> None:
        cmd.vz = cmd.vz or altitude_hold(self.s.z, self.params.altitude)
        p, d = self.params, self.front_clearance
        self.wants_forward = cmd.vx > 0.05
        if math.isfinite(d):  # something ahead: no faster than it can stop short of it
            backed = math.hypot(self.s.x - self.blocked_at[0], self.s.y - self.blocked_at[1])
            if d < p.obstacle_stop_m and (self.blocked_since is None or backed < p.obstacle_backoff_m):
                cap = -min(0.3, 1.0 * (p.obstacle_stop_m - d))  # too close (a gust, it came nearer): back off
            elif self.blocked_since is not None:  # stopped for it: hold until it is clear
                cap = 0.0
            else:
                cap = max(0.1, (d - p.obstacle_stop_m) / p.obstacle_stop_time_s)
            if cmd.vx > cap:
                cmd = replace(cmd, vx=cap)
        self.vehicle.send(mouth_guard(self, cmd, self.layout.lane_entry(0)[0]))


def peer_clearance(ctx: MissionContext, half_width: float, front: float = 0.0, backwards: bool = False) -> float:
    """How far ahead (behind: backwards) the nearest peer at about this robot's height is, within half_width
    of its axis (plus the peer's radius), from `front` of its centre; inf: none."""
    s = ctx.s
    yaw = s.yaw + (math.pi if backwards else 0.0)
    c, sn = math.cos(yaw), math.sin(yaw)
    best = math.inf
    for p in ctx.peer_list:
        if abs(p.z - s.z) > 0.6:  # flying over it, or it flies over this one
            continue
        dx, dy = p.x - s.x, p.y - s.y
        fwd, side = dx * c + dy * sn, -dx * sn + dy * c
        if fwd > 0 and abs(side) < half_width + p.radius:
            best = min(best, fwd - p.radius - front)
    return best


def mouth_guard(ctx: MissionContext, cmd: Command, mouth_x: float) -> Command:
    """The fleet's junctions, where a robot moves into the path of others from the side (its sensors look
    ahead, not to the side): leaving a lane (in it, near its mouth, going out), hold while a peer at about
    this height is at the lane's mouth (mouth_x, the lane's centre line) or, leaving its last lane in a fleet,
    where it will join the cross-aisle's home line (home_route). Alone: the command as it is."""
    s, lay = ctx.s, ctx.layout
    out = cmd.vx * math.cos(s.yaw) - cmd.vy * math.sin(s.yaw) < -0.02  # moving towards the near wall
    junctions = []
    # at the row start, the sweep done (the lane follower holds still badly): wait here, not out on the cross-aisle
    # (once waiting, a little further out too: it may overshoot a little, stopping)
    if ctx.peer_list and out and (-1.0 if ctx.waiting_for else -0.3) < s.x < 0.15:
        lane_y = lay.lane_center_y(lay.nearest_lane(s.y))
        junctions.append((mouth_x, lane_y))
        if in_fleet(ctx) and set(ctx.lanes) <= set(ctx.lanes_completed):  # its last lane: going home next
            junctions.append((ctx.home[0], lane_y))
    reach = MOUTH_CLEAR_M + (0.3 if ctx.waiting_for else 0.0)  # once waiting, wait until it is well clear
    busy = next(
        (
            p.name
            for p in ctx.peer_list
            for jx, jy in junctions
            if not p.parked
            and abs(p.z - s.z) < 0.6
            and p.x < -0.2
            # farther away, it takes this robot longer to get there: so much more reach
            and math.hypot(p.x - jx, p.y - jy) < reach + p.radius + max(0.0, s.x - jx - 1.5)
        ),
        None,
    )
    if not busy:
        if ctx.waiting_for:
            ctx.log("fleet", f"clear of {ctx.waiting_for}: going on")
        ctx.waiting_for = None
        return cmd
    if ctx.waiting_for is None:
        ctx.hold_at = None
    if ctx.waiting_for != busy:
        ctx.log("fleet", f"{busy} is in the way out of the lane: waiting in it")
        ctx.waiting_for = busy
    if ctx.hold_at is None:
        ctx.hold_at = (s.x, s.y)
    # hold where it stopped along its heading; keep the node's sideways and heading control (the lane
    # following keeps it centred on what its sensors see, which its position estimate does not)
    hx, hy = ctx.hold_at or (s.x, s.y)
    ahead = (hx - s.x) * math.cos(s.yaw) + (hy - s.y) * math.sin(s.yaw)
    return replace(cmd, vx=clamp(0.8 * ahead, -0.3, 0.3))


def peer_guard(
    ctx: MissionContext, cmd: Command, half_width: float, front: float, mouth_x: float, stop_m: float = 0.5
) -> Command:
    """The fleet's rules for a robot that drives itself (the AGV): slow down for, and stop short of, a peer
    ahead or behind, the way it is going; wait inside a lane while its mouth is busy (mouth_guard)."""
    if not ctx.peer_list:
        return cmd
    if abs(cmd.vx) > 0.01:
        d = peer_clearance(ctx, half_width, front, backwards=cmd.vx < 0)
        if math.isfinite(d):
            cap = max(0.0, (d - stop_m) / ctx.params.obstacle_stop_time_s)
            cmd = replace(cmd, vx=math.copysign(min(abs(cmd.vx), cap), cmd.vx))
    held = mouth_guard(ctx, cmd, mouth_x)
    # waiting at a lane's mouth, it stands still (on wheels it does not drift), so the others see it stopped
    return Command() if ctx.waiting_for else held


def clearance_ahead(points: np.ndarray, half_width: float) -> float:
    """Distance to the nearest point straight ahead (x > 0) within half_width of the drone's axis (inf: clear).
    points: (N, 2) or (N, 3) in the levelled body frame."""
    if not len(points):
        return math.inf
    ahead = points[(points[:, 0] > 0) & (np.abs(points[:, 1]) < half_width)]
    return float(ahead[:, 0].min()) if len(ahead) else math.inf


# ---- base classes ----------------------------------------------------------------------------
class Node(py_trees.behaviour.Behaviour):
    def __init__(self, name: str, ctx: MissionContext):
        super().__init__(name)
        self.ctx = ctx

    def log(self, msg: str) -> None:
        self.feedback_message = msg
        self.ctx.log(self.name, msg)


class Condition(Node):
    def check(self) -> bool:
        raise NotImplementedError

    def update(self) -> Status:
        return Status.SUCCESS if self.check() else Status.FAILURE


class Once(Node):
    """A mission step that succeeds once and then stays done, even if the tree is interrupted."""

    def initialise(self) -> None:
        if self.name not in self.ctx.done:
            self.t0 = self.ctx.s.t
            self.start()

    def update(self) -> Status:
        if self.name in self.ctx.done:
            return Status.SUCCESS
        status = self.run()
        if status == Status.SUCCESS:
            self.ctx.done.add(self.name)
            self.log(f"done in {self.ctx.s.t - self.t0:.1f}s")
        return status

    def start(self) -> None:
        pass

    def run(self) -> Status:
        raise NotImplementedError

    def fail(self, reason: str) -> Status:
        self.log(f"failed: {reason}")
        self.ctx.abort(f"{reason} ({self.name})")
        return Status.FAILURE


# ---- conditions ------------------------------------------------------------------------------
class NotAborted(Condition):
    def check(self) -> bool:
        return self.ctx.abort_reason is None


class BatteryAboveReserve(Condition):
    def check(self) -> bool:
        return self.ctx.s.battery_pct > self.ctx.params.reserve_battery_pct


class VOHealthy(Condition):
    def check(self) -> bool:
        return self.ctx.s.vo_healthy


class VOLostBriefly(Condition):
    def check(self) -> bool:
        return not self.ctx.s.vo_healthy and self.ctx.vo_lost_for() < self.ctx.params.vo_glitch_timeout_s


class PathClear(Condition):
    """Nothing closer than obstacle_stop_m straight ahead; once stopped for something, until it is
    obstacle_clear_m away or gone (the near-range check: see the module docstring)."""

    def check(self) -> bool:
        return self.ctx.blocked_since is None


class PathBlockedBriefly(Condition):
    """Something close ahead, for less than obstacle_wait_s: worth waiting for (a worker walking past).
    Blocked for longer: aborts the mission ("path blocked"), and the drone flies home."""

    def check(self) -> bool:
        c, p = self.ctx, self.ctx.params
        if c.blocked_since is None:
            return False
        if c.blocked_for() < p.obstacle_wait_s:
            return True
        if c.abort_reason is None:
            self.log(f"blocked for {c.blocked_for():.0f}s: giving up")
        c.abort("path blocked")
        return False


class MustLandNow(Condition):
    def check(self) -> bool:
        c, p = self.ctx, self.ctx.params
        if c.s.battery_pct <= p.critical_battery_pct:
            c.abort("battery critical")
        elif not c.s.vo_healthy and c.vo_lost_for() >= p.vo_glitch_timeout_s:
            c.abort("visual odometry lost")
        return c.abort_reason in ("battery critical", "visual odometry lost")


# ---- actions ---------------------------------------------------------------------------------
class Hover(Node):
    def initialise(self) -> None:
        self.log("holding position")

    def update(self) -> Status:
        self.ctx.send(Command())
        return Status.RUNNING


class Preflight(Once):
    def run(self) -> Status:
        s, p = self.ctx.s, self.ctx.params
        if s.battery_pct < p.min_start_battery_pct:
            return self.fail(f"battery {s.battery_pct:.0f}% below {p.min_start_battery_pct:.0f}%")
        if not s.vo_healthy:
            return self.fail("visual odometry not tracking")
        if not self.ctx.vehicle.arm():
            return self.fail("arming refused")
        self.log(f"armed, battery {s.battery_pct:.0f}%")
        return Status.SUCCESS


class Takeoff(Once):
    def start(self) -> None:
        self.log(f"climbing to {self.ctx.params.altitude:.1f} m")

    def run(self) -> Status:
        target = self.ctx.params.altitude
        self.ctx.send(Command(vz=altitude_hold(self.ctx.s.z, target)))
        return Status.SUCCESS if abs(self.ctx.s.z - target) < 0.1 else Status.RUNNING


class GoTo(Once):
    """Fly through map-frame waypoints using the VO pose. Waypoints are computed when the node starts."""

    def __init__(self, name, ctx, waypoints: Callable[[], list[tuple[float, float]]], final_yaw: float | None = None):
        super().__init__(name, ctx)
        self.waypoints_fn, self.final_yaw = waypoints, final_yaw

    def start(self) -> None:
        if getattr(self, "wps", None):  # interrupted earlier (e.g. a VO glitch): carry on, don't re-plan
            self.leg_start = (self.ctx.s.x, self.ctx.s.y)
            self.log("resuming towards " + ", ".join(f"({x:.1f}, {y:.1f})" for x, y in self.wps))
            return
        self.wps = list(self.waypoints_fn())
        self.leg_start = (self.ctx.s.x, self.ctx.s.y)
        self.log("waypoints " + ", ".join(f"({x:.1f}, {y:.1f})" for x, y in self.wps))

    def run(self) -> Status:
        s = self.ctx.s
        while self.wps:
            last = len(self.wps) == 1
            cmd, arrived = goto_command(
                s.x,
                s.y,
                s.yaw,
                *self.wps[0],
                self.final_yaw if last else None,
                start=self.leg_start,
                v_max=self.ctx.params.transit_speed,
            )
            if not arrived:
                self.ctx.send(cmd)
                return Status.RUNNING
            self.leg_start = self.wps.pop(0)
        self.ctx.send(Command())
        return Status.SUCCESS


class AlignToLane(Once):
    """Creep into the lane until perception says the drone is centred and pointing down it."""

    def __init__(self, name, ctx, lane: int):
        super().__init__(name, ctx)
        self.lane_idx, self.follower = lane, LaneFollower()

    WINDOW_S = 1.0

    def start(self) -> None:
        self.follower.reset()
        self.recent: list[tuple[float, float, float]] = []  # (t, offset, heading) of valid estimates

    def run(self) -> Status:
        c, est = self.ctx, self.ctx.lane
        if c.s.t - self.t0 > c.params.align_timeout_s:
            return self.fail("could not align")
        if not est.valid:
            self.recent.clear()
            c.send(Command(vx=0.15))  # creep forward until the rack faces come into view
            return Status.RUNNING
        c.send(self.follower.step(est, 0.15, c.dt))
        # Centred = over the last second, on average within 8 cm and 4 deg, and no frame far off. Single
        # depth frames are noisy on ragged rack faces; asking every frame to be within 8 cm rarely succeeds.
        self.recent.append((c.s.t, est.lateral_offset, est.heading_error))
        self.recent = [r for r in self.recent if r[0] > c.s.t - self.WINDOW_S - 1e-6]
        if self.recent[-1][0] - self.recent[0][0] < self.WINDOW_S - c.dt - 1e-6:
            return Status.RUNNING
        off = float(np.mean([r[1] for r in self.recent]))
        hdg = float(np.mean([r[2] for r in self.recent]))
        worst = max(abs(r[1]) for r in self.recent)
        if abs(off) < 0.08 and abs(hdg) < math.radians(4) and worst < 0.2:
            self.log(f"centred: offset {off:+.2f} m, heading {math.degrees(hdg):+.1f} deg")
            return Status.SUCCESS
        return Status.RUNNING


class SweepLane(Once):
    """Fly along the lane on the perceived centre line; hold it on VO if the faces drop out.

    direction +1 flies towards +x. The sweep ends at end_x (default: the end of the rows). A closed
    lane is swept twice: in to the turning point (stop_at_end: slow down to stop there, short of the
    end wall), and back out to the row start (final: only then does the lane count as done)."""

    def __init__(
        self,
        name,
        ctx,
        lane: int,
        direction: int | None = None,
        end_x: float | None = None,
        stop_at_end: bool = False,
        final: bool = True,
    ):
        super().__init__(name, ctx)
        self.lane_idx, self.follower = lane, LaneFollower()
        lay = ctx.layout
        self.direction = direction or lay.lane_direction(lane)
        self.end_x = end_x if end_x is not None else (lay.row_length if self.direction > 0 else 0.0)
        self.stop_at_end, self.final = stop_at_end, final

    def start(self) -> None:
        self.follower.reset()
        self.lost_since: float | None = None
        if not hasattr(self, "offsets"):  # keep the statistics across interruptions
            self.offsets: list[float] = []

    def remaining(self, x: float) -> float:
        """Distance still to fly along the lane (negative once past end_x)."""
        return (self.end_x - x) * self.direction

    def run(self) -> Status:
        c, est, lay = self.ctx, self.ctx.lane, self.ctx.layout
        left = self.remaining(c.s.x)
        if left <= 0.2:
            if self.final:
                c.lanes_completed.append(self.lane_idx)
            if self.offsets:
                rms = float(np.sqrt(np.mean(np.square(self.offsets))))
                what = "swept" if self.final else "in to the turning point"
                self.log(f"lane {self.lane_idx + 1} {what}, perceived RMS offset {rms:.3f} m")
            return Status.SUCCESS
        speed = c.params.sweep_speed
        if self.stop_at_end:  # brake well before the end wall: the flight controller reacts ~0.5 s late
            speed = clamp(0.5 * left, 0.15, speed)
        if est.valid:
            self.lost_since = None
            self.offsets.append(est.lateral_offset)
            c.send(self.follower.step(est, speed, c.dt))
            return Status.RUNNING
        # Rack faces not visible: hold the lane centre by VO. Near the end that is expected (the faces
        # run out of view at the row start, and at a closed end the camera sees the wall); mid-row it
        # means something is wrong, so slow down and give up after a while.
        near_end = left < 3.0
        if not near_end:
            self.lost_since = self.lost_since if self.lost_since is not None else c.s.t
            if c.s.t - self.lost_since > c.params.lane_lost_timeout_s:
                return self.fail("lane lost")
        d, lane_y = self.direction, lay.lane_center_y(self.lane_idx)
        cmd, _ = goto_command(
            c.s.x,
            c.s.y,
            c.s.yaw,
            c.s.x + 2.0 * d,
            lane_y,
            None,
            start=(c.s.x - d, lane_y),
            v_max=speed if near_end else 0.3,
        )
        c.send(cmd)
        return Status.RUNNING


def land_step(ctx: MissionContext) -> bool:
    """Hand the touchdown to the flight controller (it detects ground contact and disarms), then
    make sure the vehicle is disarmed. Returns True once landed."""
    if ctx.s.landed:
        ctx.vehicle.disarm()
        return True
    ctx.vehicle.land()
    return False


class Land(Node):
    def initialise(self) -> None:
        self.log("landing")

    def update(self) -> Status:
        if land_step(self.ctx):
            self.log("landed and disarmed")
            return Status.SUCCESS
        return Status.RUNNING


class MissionLand(Once):
    def start(self) -> None:
        self.log("landing")

    def run(self) -> Status:
        return Status.SUCCESS if land_step(self.ctx) else Status.RUNNING


class Airborne(Condition):
    def check(self) -> bool:
        return not self.ctx.s.landed


def in_fleet(ctx: MissionContext) -> bool:
    """One of several robots in the warehouse (rowpilot.fleet): its own take-off spot or share of the lanes."""
    return tuple(ctx.home) != tuple(ctx.layout.home) or len(ctx.lanes) < ctx.layout.n_lanes


def home_route(ctx: MissionContext) -> list[tuple[float, float]]:
    """Back to the take-off spot without cutting through racks: leave the lane along its axis
    on the near cross-aisle side (the only way out of a closed lane), then cross the cross-aisle.
    In a fleet, the cross-aisle has one-way lines: out to the lanes along the line in front of the racks
    (x = -cross_aisle, as entry_route), home along the line of the take-off spots, so drones going out and
    drones coming home never meet head on; they follow or cross, and the near-range check handles that."""
    lay, s = ctx.layout, ctx.s
    hx, hy = ctx.home
    back = [(hx, s.y if s.x <= 0 else lay.lane_center_y(lay.nearest_lane(s.y)))] if in_fleet(ctx) else []
    if s.x > 0:  # inside the rows or in the far cross-aisle
        lane_y = lay.lane_center_y(lay.nearest_lane(s.y))
        return [(min(s.x, lay.row_length + lay.cross_aisle), lane_y), (-lay.cross_aisle, lane_y), *back, (hx, hy)]
    return [*back, (hx, hy)]


def entry_route(ctx: MissionContext, entry: tuple[float, float], prev: tuple[float, float] | None):
    """To a lane's entry: straight there from the take-off spot (prev None) or out of the previous lane's
    exit. In a fleet, out onto the cross-aisle's outward line first (home_route)."""
    if prev is None:
        prev = (ctx.layout.lane_entry(0)[0], ctx.home[1]) if in_fleet(ctx) else None
    return [entry] if prev is None else [prev, entry]


class ReturnHome(GoTo):
    def __init__(self, name, ctx):
        super().__init__(name, ctx, lambda: home_route(ctx), final_yaw=None)


class FailsafeReturnHome(ReturnHome):
    """Same route as ReturnHome. Being a Once node, it keeps its progress if a VO glitch interrupts it
    and re-plans from wherever the drone is when it resumes."""

    def start(self) -> None:
        self.ctx.abort("battery low")
        super().start()


# ---- tree ------------------------------------------------------------------------------------
def build_tree(ctx: MissionContext) -> py_trees.behaviour.Behaviour:
    Seq, Sel = py_trees.composites.Sequence, py_trees.composites.Selector
    lay = ctx.layout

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
                    VOHealthy("VOHealthy", ctx),
                    PathClear("PathClear", ctx),
                ],
            ),
            py_trees.decorators.SuccessIsFailure(
                "Failsafe",
                Sel(
                    "FailsafeChoice",
                    memory=False,
                    children=[
                        Seq(
                            "VOGlitch",
                            memory=False,
                            children=[VOLostBriefly("VOLostBriefly", ctx), Hover("Hover", ctx)],
                        ),
                        Seq(
                            "EmergencyLand",
                            memory=False,
                            children=[MustLandNow("MustLandNow", ctx), Land("LandHere", ctx)],
                        ),
                        Seq(
                            "Blocked",
                            memory=False,
                            children=[PathBlockedBriefly("PathBlockedBriefly", ctx), Hover("HoldForObstacle", ctx)],
                        ),
                        Seq(
                            "ReturnAndLand",
                            memory=False,
                            children=[
                                Airborne("Airborne", ctx),
                                FailsafeReturnHome("Failsafe: ReturnHome", ctx),
                                Land("Failsafe: Land", ctx),
                            ],
                        ),
                    ],
                ),
            ),
        ],
    )

    lanes = []
    for k, i in enumerate(ctx.lanes):  # every lane, or this drone's share in a fleet
        n = f"Lane {i + 1}"
        prev_exit = lay.lane_exit(ctx.lanes[k - 1]) if k > 0 else None
        entry = lay.lane_entry(i)

        def route(prev=prev_exit, entry=entry):
            return entry_route(ctx, entry, prev)

        steps = [
            GoTo(f"{n}: GoToEntry", ctx, route, final_yaw=lay.lane_yaw(i)),
            AlignToLane(f"{n}: Align", ctx, i),
        ]
        if lay.closed_end:  # a dead end: in to the turning point, turn round, back out the same lane
            turn = (lay.turn_x(), lay.lane_center_y(i))
            steps += [
                SweepLane(f"{n}: Sweep in", ctx, i, +1, end_x=turn[0], stop_at_end=True, final=False),
                GoTo(f"{n}: TurnAround", ctx, lambda turn=turn: [turn], final_yaw=math.pi),
                SweepLane(f"{n}: Sweep out", ctx, i, -1, end_x=0.0),
            ]
        else:
            steps.append(SweepLane(f"{n}: Sweep", ctx, i))
        steps.append(GoTo(f"{n}: Exit", ctx, lambda i=i: [lay.lane_exit(i)], final_yaw=None))
        lanes.append(Seq(n, memory=False, children=steps))

    mission = Seq(
        "Mission",
        memory=False,
        children=[
            Preflight("Preflight", ctx),
            Takeoff("Takeoff", ctx),
            *lanes,
            ReturnHome("ReturnHome", ctx),
            MissionLand("Land", ctx),
        ],
    )
    return Seq("Root", memory=False, children=[guard, mission])


def tree_to_dict(root: py_trees.behaviour.Behaviour) -> dict:
    """Nodes and edges, for drawing the tree in a node editor."""
    nodes, edges = [], []
    for node in root.iterate():
        nodes.append({"id": str(node.id), "name": node.name, "type": type(node).__name__})
        edges += [{"source": str(node.id), "target": str(ch.id)} for ch in node.children]
    return {"nodes": nodes, "edges": edges}
