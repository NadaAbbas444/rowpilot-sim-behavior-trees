"""Several robots in the same warehouse: a fleet.

Each member of a fleet is one drone (a robot profile: rowpilot.robots) with its own name, its own take-off spot
in the near cross-aisle (lined up across it, FLEET_SPACING_M apart), its own share of the lanes (round-robin:
member k of n sweeps lanes k, k+n, k+2n ...), and in the full simulation its own Gazebo model and sensor topics,
ArduPilot instance, localization and onboard computer. Every drone sees the others with its depth sensors, so
the near-range obstacle check (rowpilot.mission) keeps them apart, as it would any other obstacle.

A fleet of one is the single drone, exactly as before: same name, model, ports and topics.

    python -m rowpilot run --fleet 3                      the Python simulator, three drones
    FLEET="lacewing iris" ./scripts/run_ardupilot_sim.sh     Gazebo + ArduPilot + localization, one of each
    FLEET="iris iris" MISSION=none ./scripts/run_ardupilot_sim.sh
                                                          the simulation only: fly them with your own code

Gazebo endpoints of member k (k = 0, 1, ...): MAVLink on TCP 5760 + 10k (ArduPilot SITL's -I k), its model and
sensor topics /<model>_<k>/..., its pose estimate on /rowpilot/<name>/vio/odometry (docs/fleets.md).

    python -m rowpilot.fleet <name> [<name> ...] [--lanes N] [--json]   the members and their endpoints
"""

from __future__ import annotations

import argparse
import json
import math
from collections.abc import Callable
from dataclasses import asdict, dataclass, field
from pathlib import Path

import py_trees
from py_trees.common import Status

from .agv import AgvSim, build_agv_tree
from .layout import WarehouseLayout
from .mission import MissionContext, MissionParams, Peer, SweepLane, build_tree
from .runner import RunConfig, RunResult
from .sim import SimConfig, SimVehicle

AGV = "agv"  # a fleet member that is the warehouse AGV (every other name is a drone profile)

TreeFactory = Callable[[MissionContext], py_trees.behaviour.Behaviour]
FLEET_SPACING_M = 1.0  # between the members' take-off spots, across the cross-aisle
MAVLINK_PORT, FC_IMU_PORT, FDM_PORT, PORT_STEP = 5760, 5762, 9002, 10  # ArduPilot SITL instance k: + 10k
ODOMETRY_TOPIC = "/rowpilot/vio/odometry"


@dataclass(frozen=True)
class Member:
    """One robot of a fleet: who it is, where it starts, which lanes it sweeps, how to reach it in Gazebo."""

    index: int
    size: int  # how many in the fleet
    robot: str  # its profile (rowpilot.robots), e.g. lacewing
    name: str  # lacewing (alone), lacewing_0, lacewing_1 ... (in a fleet)
    home: tuple[float, float]
    lanes: tuple[int, ...]

    @property
    def suffix(self) -> str:
        return "" if self.size == 1 else f"_{self.index}"

    def model(self, base: str) -> str:
        """Its Gazebo model (also its sensor topics' prefix): the profile's model, e.g. rp_lacewing_1."""
        return base + self.suffix

    @property
    def mavlink_url(self) -> str:
        return f"tcp:127.0.0.1:{MAVLINK_PORT + PORT_STEP * self.index}"

    @property
    def fc_imu_url(self) -> str:
        """ArduPilot's second MAVLink port, where the flight controller's IMU is read (rowpilot.fc_imu)."""
        return f"tcp:127.0.0.1:{FC_IMU_PORT + PORT_STEP * self.index}"

    @property
    def fdm_port(self) -> int:
        """The port ArduPilotPlugin (in Gazebo) and ArduPilot SITL exchange the physics on."""
        return FDM_PORT + PORT_STEP * self.index

    @property
    def odometry_topic(self) -> str:
        """Where its localization publishes its pose (gz-transport)."""
        return ODOMETRY_TOPIC if self.size == 1 else f"/rowpilot/{self.name}/vio/odometry"


PEER_RADIUS = {
    False: 0.22,
    True: 0.45,
}  # a drone's, an AGV's (its half width and a margin): as the others steer by it
BACK_LINE_M = 1.0  # with AGVs in the fleet, every robot parks this much further back, off their driving line
# (an AGV there stands 20 cm clear of one on the line and 25 cm clear of the wall: the cross-aisle is 1.5 m deep)
GAP_M = {0: 1.0, 1: 1.5, 2: 1.5}  # between neighbouring spots on that line, by how many of the two are AGVs


def homes(
    layout: WarehouseLayout, n: int, spacing: float = FLEET_SPACING_M, robots: list[str] | None = None
) -> list[tuple[float, float]]:
    """Take-off spots (an AGV's: its dock), along the cross-aisle. Drones only: the k-th in front of lane k
    (its first lane: it flies straight out and back without crossing anyone's spot), or, with more drones
    than lanes, spacing apart. With AGVs: every robot on a line BACK_LINE_M behind the home, off the AGVs' driving line
    along the cross-aisle, GAP_M apart (a 1.5 m AGV turning on its dock clears its
    neighbours); the drones fly over the AGVs."""
    hx, hy = layout.home
    kinds = robots or ["drone"] * n
    if AGV not in kinds:
        many = len(kinds) > layout.n_lanes
        return [(hx, hy + (k * spacing if many else layout.lane_center_y(k))) for k in range(len(kinds))]
    out, y = [], hy
    for k, r in enumerate(kinds):
        if k:
            y += GAP_M[(r == AGV) + (kinds[k - 1] == AGV)]
        out.append((hx - BACK_LINE_M, y))
    return out


def split_lanes(n_lanes: int, n: int) -> list[tuple[int, ...]]:
    """Round-robin: member k sweeps lanes k, k+n, k+2n ... (a member may get none)."""
    return [tuple(range(k, n_lanes, n)) for k in range(n)]


def members(
    layout: WarehouseLayout,
    robots: list[str],
    homes_: list[tuple[float, float] | None] | None = None,
    lanes: list[tuple[int, ...] | None] | None = None,
) -> list[Member]:
    """The fleet: one member per entry of robots (profile names, or "agv"; repeat one for several of the
    same). homes_, lanes: per member, its own take-off spot (x, y) and lanes (from 0) instead of the default
    ones (None: the default), e.g. from a scenario file (rowpilot.scenario). A ValueError says what is wrong."""
    if not robots:
        raise ValueError("a fleet needs at least one robot")
    n = len(robots)
    width = (layout.n_lanes - 1) * layout.pitch + layout.path_width / 2  # the cross-aisle's usable width
    spots = homes(layout, n, robots=robots) if n > 1 else [layout.home]  # alone: the usual home
    shares = split_lanes(layout.n_lanes, n)
    given = list(homes_ or []) + [None] * n
    for k in range(n):
        if given[k] is not None:
            spots[k] = (float(given[k][0]), float(given[k][1]))
            check_home(layout, robots[k], spots[k])
        elif max(0.0, spots[k][1] - layout.home[1]) > width:
            raise ValueError(f"{n} take-off spots do not fit across this warehouse (fewer robots, or more lanes)")
    for i in range(n):
        for j in range(i + 1, n):
            gap = math.dist(spots[i], spots[j])
            need = 1.2 if AGV in (robots[i], robots[j]) else 0.6
            if gap < need:
                raise ValueError(f"robots {i + 1} and {j + 1} start {gap:.2f} m apart: at least {need} m")
    own = list(lanes or []) + [None] * n
    for k in range(n):
        if own[k] is not None:
            bad = [i + 1 for i in own[k] if not 0 <= i < layout.n_lanes]
            if bad:
                raise ValueError(f"robot {k + 1}: lane {bad[0]} is not in this warehouse (lanes 1-{layout.n_lanes})")
            shares[k] = tuple(own[k])
    return [
        Member(k, n, r, r if n == 1 else f"{r}_{k}", home, share)
        for k, (r, home, share) in enumerate(zip(robots, spots, shares, strict=True))
    ]


def check_home(layout: WarehouseLayout, robot: str, home: tuple[float, float]) -> None:
    """A take-off spot (an AGV's dock) must be on the floor of the cross-aisle, clear of the walls and rows."""
    x, y = home
    wall = layout.home[0] - 2.0  # the near facade (gazebo_world.infrastructure)
    reach = 0.8 if robot == AGV else 0.3  # an AGV is 1.5 m long, facing the rows
    near = wall + reach < x < -reach
    far = not layout.closed_end and layout.row_length + reach < x < layout.far_x - reach
    if not (near or far):
        where = f"between x = {wall + reach:.2f} and {-reach:.2f}"
        raise ValueError(f"{robot} at ({x:g}, {y:g}): not in the cross-aisle ({where}, in front of the racks)")
    y0, y1 = layout.rack_centers_y()[0], layout.rack_centers_y()[-1]
    if not y0 <= y <= y1:
        raise ValueError(f"{robot} at ({x:g}, {y:g}): outside the warehouse across (y from {y0:g} to {y1:g})")


# ---- a fleet in the Python simulator ---------------------------------------------------------------


@dataclass
class FleetResult:
    outcome: str  # "completed" when every member completed, else the first other outcome
    duration_s: float
    members: list[RunResult]  # each with .robot, the member's name
    collisions: int = 0  # drones that flew into each other
    min_separation_m: float = math.inf  # the closest two airborne drones came (centre to centre)
    events: list[dict] = field(default_factory=list)

    def summary(self) -> dict:
        return {
            "outcome": self.outcome,
            "duration_s": self.duration_s,
            "collisions": self.collisions,
            "min_separation_m": round(self.min_separation_m, 3) if math.isfinite(self.min_separation_m) else None,
            "members": [{"robot": m.robot, **m.summary()} for m in self.members],
        }


def run_fleet(
    cfg: RunConfig | None = None,
    n: int = 2,
    on_event: Callable[[dict], None] | None = None,
    *,
    tree_factory: TreeFactory | list[TreeFactory] = build_tree,
    on_tick: Callable[[dict], bool | None] | None = None,
    robots: list[str] | None = None,
    homes: list[tuple[float, float] | None] | None = None,
    lanes: list[tuple[int, ...] | None] | None = None,
) -> FleetResult:
    """n robots in one warehouse, in the Python simulator: each its own simulated drone (or agv: a robots
    entry "agv"), mission tree and share of the lanes; each sees the others (depth and near-range sensors)
    and is stopped by its obstacle check. Events and ticks carry the member's name ("robot"); events of a tree
    built from an editor graph carry the node's graph id ("id"). on_tick sees every member's every tick;
    returning False stops the run (all members "stopped"). tree_factory: one for every member, or a list, one
    per member (default: each robot its kind's mission tree). robots: the members' profiles, or "agv";
    the simulator models one kind of drone, so a drone's profile only names it (drone_0 ... without)."""
    cfg = cfg or RunConfig()
    lay = cfg.layout
    team = members(lay, list(robots) if robots else ["drone"] * n, homes, lanes)
    n = len(team)
    factories = list(tree_factory) if isinstance(tree_factory, list) else [tree_factory] * n
    if len(factories) != n:
        raise ValueError(f"{len(factories)} trees for {n} robots")
    if tree_factory is build_tree:  # the default: each robot its own kind's mission tree
        factories = [build_agv_tree if m.robot == AGV else build_tree for m in team]
    sims, ctxs, roots = [], [], []
    for m in team:
        sc = SimConfig(**{**asdict(cfg.sim), "seed": cfg.sim.seed + 100 * m.index})
        if m.robot == AGV:
            sim = AgvSim(lay, sc, cfg.agv, home=m.home)
        else:
            sim = SimVehicle(lay, sc, home=m.home)
        sims.append(sim)
    for sim in sims:
        sim.others = [o for o in sims if o is not sim]
    events: list[dict] = []
    per_events: list[list[dict]] = [[] for _ in team]
    traces: list[list[dict]] = [[] for _ in team]
    lane_sq: list[dict[int, list[float]]] = [{} for _ in team]
    outcomes: list[str | None] = [None] * n
    ids: list[dict[str, str]] = [{} for _ in team]  # node name -> graph id, per member

    def emitter(k: int):
        def emit(ev: dict) -> None:
            ev["robot"] = team[k].name
            if ev.get("node") in ids[k]:
                ev["id"] = ids[k][ev["node"]]
            events.append(ev)
            per_events[k].append(ev)
            if on_event:
                on_event(ev)

        return emit

    for m, sim in zip(team, sims, strict=True):
        emit = emitter(m.index)
        ctx = MissionContext(
            sim,
            lay,
            MissionParams(**asdict(cfg.mission)),
            dt=1.0 / cfg.tick_hz,
            log_fn=lambda node, msg, emit=emit, sim=sim: emit(
                {"t": round(sim.t, 2), "type": "log", "node": node, "msg": msg}
            ),
            home=m.home,
            lanes=list(m.lanes),
        )
        ctxs.append(ctx)
        root = factories[m.index](ctx)
        ids[m.index].update({b.name: b.graph_id for b in root.iterate() if getattr(b, "graph_id", None) is not None})
        roots.append(root)
    for k, ctx in enumerate(ctxs):  # the fleet's radio: where every other robot says it is
        ctx.name = team[k].name
        ctx.peers = lambda k=k: [
            Peer(
                team[j].name,
                c.s.x,
                c.s.y,
                c.s.z,
                PEER_RADIUS[team[j].robot == AGV],
                team[j].robot,
                parked=outcomes[j] is not None or sims[j].crashed or (not c.s.armed and c.s.landed),
                moving=_moving(sims[j]),
                waiting=c.waiting,
            )
            for j, c in enumerate(ctxs)
            if j != k and c.s is not None  # finished ones too: still standing there
        ]
    last: list[dict[str, Status]] = [{} for _ in team]
    steps_per_tick = max(1, round(1.0 / (cfg.tick_hz * cfg.sim_dt)))
    collisions, min_sep = 0, math.inf
    t = 0.0
    stopped = False
    while t < cfg.max_time_s and any(o is None for o in outcomes) and not stopped:
        for k, (sim, ctx, root) in enumerate(zip(sims, ctxs, roots, strict=True)):
            if outcomes[k] is not None:
                continue
            ctx.pre_tick()
            root.tick_once()
            for node in root.iterate():
                if last[k].get(node.name) != node.status:
                    last[k][node.name] = node.status
                    emitter(k)({"t": round(sim.t, 2), "type": "status", "node": node.name, "status": node.status.value})
            tip = root.tip()
            traces[k].append(
                {
                    "t": round(sim.t, 2),
                    "x": sim.x,
                    "y": sim.y,
                    "z": sim.z,
                    "yaw": sim.yaw,
                    "est_x": ctx.s.x,
                    "est_y": ctx.s.y,
                    "battery": sim.battery,
                    "vo_ok": ctx.s.vo_healthy,
                    "node": tip.name if tip else "",
                    "robot": team[k].name,
                }
            )
            if on_tick and on_tick(traces[k][-1]) is False:
                stopped = True
            if isinstance(tip, SweepLane) and 0 < lay.progress_along_lane(tip.lane_idx, sim.x) < lay.row_length:
                lane_sq[k].setdefault(tip.lane_idx, []).append((sim.y - lay.lane_center_y(tip.lane_idx)) ** 2)
            if sim.crashed:
                outcomes[k] = "crashed"
                if getattr(sim, "crash_reason", None):
                    emitter(k)(
                        {"t": round(sim.t, 2), "type": "log", "node": "sim", "msg": f"crash: {sim.crash_reason}"}
                    )
            elif root.status != Status.RUNNING and sim.at_rest:
                outcomes[k] = (
                    "completed"
                    if root.status == Status.SUCCESS
                    else f"aborted: {ctx.abort_reason or 'safety check failed before take-off'}"
                )
        if stopped:
            outcomes = [o or "stopped" for o in outcomes]
            break
        flying = [s for s in sims if s.z > 0.3 and not s.crashed]
        for i, a in enumerate(flying):
            for b in flying[i + 1 :]:
                min_sep = min(min_sep, math.hypot(a.x - b.x, a.y - b.y))
        for _ in range(steps_per_tick):
            for k, sim in enumerate(sims):
                if outcomes[k] is None:
                    was = sim.crashed
                    sim.step(cfg.sim_dt)
                    if sim.crashed and not was and any(_touch(sim, o) for o in sim.others):
                        collisions += 1
        t += steps_per_tick * cfg.sim_dt
    results = []
    for k, (sim, ctx) in enumerate(zip(sims, ctxs, strict=True)):
        oc = outcomes[k] or "timeout"
        rms = {lane: math.sqrt(sum(v) / len(v)) for lane, v in sorted(lane_sq[k].items())}
        worst = max((math.sqrt(max(v)) for v in lane_sq[k].values()), default=0.0)
        results.append(
            _named(
                team[k].name,
                RunResult(
                    oc,
                    round(sim.t, 2),
                    round(sim.battery, 1),
                    ctx.lanes_completed,
                    rms,
                    worst,
                    per_events[k],
                    traces[k],
                    ctx.obstacle_stops,
                ),
            )  # fmt: skip
        )
    bad = [r.outcome for r in results if r.outcome != "completed"]
    return FleetResult(bad[0] if bad else "completed", round(t, 2), results, collisions, min_sep, events)


def _moving(sim: SimVehicle) -> bool:
    """Driving, flying or turning, as its peers would see it."""
    if isinstance(sim, AgvSim):
        return abs(sim.v) > 0.03 or abs(sim.w) > 0.03
    return math.hypot(sim.vx, sim.vy, sim.vz) > 0.05


def _touch(a: SimVehicle, b: SimVehicle) -> bool:
    """a, which has just crashed, did so into b: close enough, and at b's height (a drone flies over an AGV)."""
    reach = {True: 0.8, False: a.cfg.drone_radius + 0.03}  # an AGV's half length, a drone's radius
    near = math.hypot(a.x - b.x, a.y - b.y) < reach[isinstance(a, AgvSim)] + reach[isinstance(b, AgvSim)]
    return near and abs(a.z - b.z) < 0.3


def _named(name: str, r: RunResult) -> RunResult:
    r.robot = name  # which member it is (FleetResult.summary)
    return r


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="A fleet's members and their Gazebo endpoints.")
    ap.add_argument("robots", nargs="+", help="robot profiles, one per member (repeat one for several)")
    ap.add_argument("--lanes", type=int, default=WarehouseLayout.n_lanes)
    ap.add_argument("--json", action="store_true")
    ap.add_argument("--scenario", type=Path, help="a scenario file: its robots' spots and lanes (rowpilot.scenario)")
    a = ap.parse_args(argv)
    from .robots import profile

    if a.scenario:
        from .scenario import load as load_scenario

        team = load_scenario(a.scenario).members()
    else:
        team = members(WarehouseLayout(n_lanes=a.lanes), a.robots)
    rows = [
        {
            **asdict(m),
            "model": m.model("rp_agv" if m.robot == AGV else profile(m.robot).model),
            "mavlink": "" if m.robot == AGV else m.mavlink_url,
            "fdm_port": m.fdm_port,
            "odometry_topic": m.odometry_topic,
        }
        for m in team
    ]
    if a.json:
        print(json.dumps(rows))
    else:
        for r in rows:
            lanes = ", ".join(str(i + 1) for i in r["lanes"]) or "none"
            print(f"{r['name']:<12} {r['model']:<16} {r['mavlink']:<20} home {r['home']}  lanes {lanes}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
