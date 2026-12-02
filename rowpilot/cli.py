"""Command line: run a mission, print the tree.

python -m rowpilot run --out runs/nominal
python -m rowpilot run --battery 45 --out runs/low-battery
python -m rowpilot run --vo-dropout 30:1.5 --vo-dropout 120:10 --out runs/vo
python -m rowpilot run --lanes 1 --obstacle 6:L1:0.2:0:40 --out runs/obstacle   # someone in lane 1 for 40 s
python -m rowpilot run --fleet 3 --out runs/fleet       # three drones sharing the lanes (rowpilot.fleet)
python -m rowpilot run --robot agv --out runs/agv   # the warehouse AGV instead of the drone
python -m rowpilot tree [--robot agv]
python -m rowpilot agv-gazebo  # the AGV in a running Gazebo (VEHICLE=agv scripts/run_ardupilot_sim.sh)
python -m rowpilot editor          # the behaviour tree editor at http://127.0.0.1:8000
"""

from __future__ import annotations

import argparse
import csv
import dataclasses
import json
import math
import sys
from pathlib import Path

import py_trees

from .agv import AgvSim, build_agv_tree
from .layout import WarehouseLayout
from .mission import MissionContext, MissionParams, build_tree, tree_to_dict
from .runner import ROBOTS, RunConfig, run_mission
from .sim import SimConfig, SimVehicle


def _dropout(s: str) -> tuple[float, float]:
    t0, d = s.split(":")
    return float(t0), float(d)


def _obstacle(s: str) -> tuple:
    """X:Y[:R[:FROM:UNTIL]]; Y may be Lk, the centre of lane k (1-based)."""
    parts = s.split(":")
    if len(parts) not in (2, 3, 5):
        raise argparse.ArgumentTypeError("X:Y[:RADIUS[:FROM:UNTIL]], e.g. 6:L1 or 6:3.2:0.2:0:30")
    y = parts[1] if parts[1].upper().startswith("L") else float(parts[1])
    r = float(parts[2]) if len(parts) > 2 else 0.2
    t0, t1 = (float(parts[3]), float(parts[4])) if len(parts) == 5 else (0.0, math.inf)
    return float(parts[0]), y, r, t0, t1


def _obstacles(layout: WarehouseLayout, obs: list[tuple]) -> list[tuple[float, float, float, float, float]]:
    out = []
    for x, y, r, t0, t1 in obs:
        if isinstance(y, str):
            y = layout.lane_center_y(int(y[1:]) - 1)
        out.append((x, y, r, t0, t1))
    return out


def _layout(a) -> WarehouseLayout:
    return WarehouseLayout(
        n_lanes=a.lanes, row_length=a.length, path_width=a.path_width, closed_end=not a.open_ends, overhang=a.overhang
    )


def _stream(kind: str, **data) -> None:
    """One message for the editor (rowpilot/editor/runs.py reads these from the run's output)."""
    print("@rowpilot " + json.dumps({"kind": kind, **data}, default=float), flush=True)


def _stream_hooks() -> dict:
    """run_ardupilot callbacks that stream to the editor, and 'stop' on stdin to end the run."""
    import _thread
    import threading

    def watch_stdin() -> None:
        for line in sys.stdin:
            if line.strip() == "stop":
                _stream("event", type="system", source="editor", node="editor", msg="stop requested: landing")
                _thread.interrupt_main()  # KeyboardInterrupt: land in place, end the run
                return

    threading.Thread(target=watch_stdin, daemon=True).start()
    return {
        "on_event": lambda ev: _stream("event", **ev),
        "on_tick": lambda row: _stream("tick", **row),
        "say": lambda source, msg, t=None: _stream("event", t=t, type="system", source=source, node=source, msg=msg),
    }


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(
        prog="rowpilot", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    sub = p.add_subparsers(dest="cmd", required=True)
    for name in ("run", "tree", "world", "px4", "ardupilot", "agv-gazebo"):
        sp = sub.add_parser(name)
        sp.add_argument("--lanes", type=int, default=6)
        sp.add_argument("--length", type=float, default=WarehouseLayout.row_length, help="row length (m)")
        sp.add_argument("--path-width", type=float, default=1.6, help="free lane width (m)")
        sp.add_argument(
            "--open-ends",
            action="store_true",
            help="lanes open at the far end too (default: dead ends, as in the warehouse)",
        )
        sp.add_argument(
            "--overhang",
            choices=("none", "light", "heavy"),
            default="none",
            help="things sticking out into the lanes from the top of the racks, some hanging to 1.85 m (no lower)",
        )
        sp.add_argument(
            "--scenario",
            type=Path,
            help="a scenario file (YAML: warehouse, mission, robots with their spots, lanes and trees; "
            "rowpilot/scenario.py): instead of the options above",
        )
    for name in ("run", "tree"):
        sub.choices[name].add_argument("--robot", choices=ROBOTS, default="drone", help="a drone, or the warehouse AGV")
    r = sub.choices["run"]
    r.add_argument("--seed", type=int, default=0)
    r.add_argument("--battery", type=float, default=100.0, help="start battery (%%)")
    r.add_argument("--wind", type=float, default=0.3, help="gust strength (m/s)")
    r.add_argument("--vo-dropout", type=_dropout, action="append", default=[], metavar="START:SECONDS")
    r.add_argument(
        "--fleet", type=int, default=1, metavar="N", help="N drones in the warehouse, lanes split (rowpilot.fleet)"
    )
    r.add_argument(
        "--obstacle",
        type=_obstacle,
        action="append",
        default=[],
        metavar="X:Y[:R[:FROM:UNTIL]]",
        help="something in the way (an upright cylinder, radius R, default 0.2 m; Y may be Lk: lane k's centre), "
        "there from FROM to UNTIL s (default: all the time)",
    )
    r.add_argument("--altitude", type=float, default=1.5)
    r.add_argument("--speed", type=float, default=0.8, help="sweep speed (m/s)")
    r.add_argument("--out", type=Path, help="directory for events.jsonl, trace.csv, summary.json, path.png")
    r.add_argument("--quiet", action="store_true")
    sub.choices["tree"].add_argument("--json", action="store_true", help="nodes and edges for a node editor")
    w = sub.choices["world"]
    w.add_argument("--template", type=Path, required=True, help="PX4 Tools/simulation/gz/worlds/default.sdf")
    w.add_argument("--out", type=Path, required=True)
    w.add_argument(
        "--assets-dir", type=Path, help="Gazebo model folder for the floor and stock textures; omit for plain colours"
    )
    w.add_argument(
        "--vehicle",
        action="append",
        default=[],
        metavar="URI[@X,Y[,Z[,YAW]]]",
        help="model to place at home (e.g. model://rp_lacewing, ArduPilot), or at X,Y (Z: else --vehicle-z); "
        "repeat for a fleet",
    )
    w.add_argument("--vehicle-z", type=float, default=0.2, help="its height at home (m): 0 for the AGV")
    x = sub.choices["px4"]
    x.add_argument("--url", default="udpin://0.0.0.0:14540", help="MAVLink connection to PX4")
    x.add_argument("--world", default="warehouse")
    x.add_argument("--model", default="rp_x500_0")
    x.add_argument("--max-time", type=float, default=900.0)
    x.add_argument("--out", type=Path)
    ap = sub.choices["ardupilot"]
    ap.add_argument("--url", default="tcp:127.0.0.1:5760", help="MAVLink connection to ArduPilot SITL")
    ap.add_argument("--max-sim-time", type=float, default=900.0)
    ap.add_argument(
        "--vehicle",
        default="",
        help="the drone: a profile in robots/ or on ROWPILOT_ROBOTS (rowpilot.robots); default: the Lacewing where "
        "its CAD is, else the Iris",
    )
    ap.add_argument("--fleet", default="", help='a fleet, one profile per member ("lacewing iris"): with --member')
    ap.add_argument("--member", type=int, default=0, help="which member of --fleet this is (0, 1, ...)")
    ap.add_argument("--out", type=Path)
    ap.add_argument("--tree", type=Path, help="fly this tree (a graph saved by the editor) instead of the mission")
    ap.add_argument(
        "--stream",
        action="store_true",
        help="print every event, tick and flight-stack message as a JSON line for the editor; "
        "a line 'stop' on stdin lands the drone and ends the run",
    )
    tg = sub.choices["agv-gazebo"]
    tg.add_argument("--max-sim-time", type=float, default=1200.0)
    tg.add_argument("--out", type=Path)
    tg.add_argument("--tree", type=Path, help="drive this tree (a graph saved by the editor) instead of the mission")
    tg.add_argument("--fleet", default="", help='a fleet, a drone profile or "agv" per member: with --member')
    tg.add_argument("--member", type=int, default=0, help="which member of --fleet this AGV is (0, 1, ...)")
    tg.add_argument(
        "--stream",
        action="store_true",
        help="print every event, tick and message as a JSON line for the editor; 'stop' on stdin stops it",
    )
    ed = sub.add_parser("editor", help="the behaviour tree editor (web page + API)")
    ed.add_argument("--host", default="127.0.0.1")
    ed.add_argument("--port", type=int, default=8000)
    ed.add_argument("--trees", type=Path, default=Path("trees"), help="folder for saved trees")
    ed.add_argument("--ardupilot", type=Path, default=Path.home() / "ardupilot", help="for Gazebo runs")
    ed.add_argument("--ardupilot-gazebo", type=Path, default=Path.home() / "ardupilot_gazebo", help="for Gazebo runs")
    a = p.parse_args(argv)

    if a.cmd == "editor":
        try:
            import uvicorn

            from .editor.runs import GazeboSetup
            from .editor.server import WEB_DIST, create_app
        except ImportError:
            print('the editor needs its extras: pip install -e ".[editor]"', file=sys.stderr)
            return 1
        if not (WEB_DIST / "index.html").is_file():
            print(f"web page not built ({WEB_DIST}): cd web && npm ci && npm run build; API only", file=sys.stderr)
        gazebo = GazeboSetup(ardupilot=a.ardupilot, ardupilot_gazebo=a.ardupilot_gazebo)
        for sim, name in (("gazebo", "Gazebo"), ("isaac", "Isaac Sim")):
            missing = gazebo.missing(sim)
            print(f"{name} runs: " + ("ready" if not missing else "not available, missing " + "; ".join(missing)))
        print(f"rowpilot editor on http://{a.host}:{a.port}")
        uvicorn.run(create_app(a.trees, gazebo=gazebo), host=a.host, port=a.port, log_level="warning")
        return 0

    scenario = None
    if a.scenario:
        from .scenario import ScenarioError, load

        try:
            scenario = load(a.scenario)
        except (ScenarioError, OSError) as e:
            print(f"rowpilot: {e}", file=sys.stderr)
            return 2
    layout = scenario.layout if scenario else _layout(a)
    params = scenario.mission if scenario else MissionParams()

    def member(kind: str):
        """This process's fleet member (--fleet/--member, or --scenario), or None: the robot alone."""
        if scenario:
            team = scenario.members()
        elif a.fleet:
            from .fleet import members

            team = members(layout, a.fleet.split())
        else:
            return None, 1
        return team[a.member], len(team)

    if a.cmd == "world":
        from .gazebo_world import spawn_pose, write_world

        vehicles = []
        for v in a.vehicle:
            uri, _, at = v.partition("@")
            c = [float(c) for c in at.split(",")] if at else [*layout.home]
            vehicles.append((uri, c[0], c[1], c[2] if len(c) > 2 else a.vehicle_z, c[3] if len(c) > 3 else 0.0))
        write_world(layout, a.template, a.out, assets_dir=a.assets_dir, vehicle=vehicles, vehicle_z=a.vehicle_z)
        print(f"wrote {a.out}; spawn with PX4_GZ_MODEL_POSE={spawn_pose(layout)}")
        return 0

    if a.cmd == "px4":
        from .px4 import run_px4

        res = run_px4(layout, MissionParams(), a.url, a.world, a.model, a.max_time, a.out)
        print(json.dumps(res, indent=1))
        return 0 if res["outcome"] != "crashed" else 1

    if a.cmd == "agv-gazebo":
        from .agv_gazebo import run_agv_gazebo

        hooks = {}
        if a.tree:
            from .editor.nodes import build_from_graph

            graph = json.loads(a.tree.read_text())
            hooks["tree_factory"] = lambda ctx: build_from_graph(graph, ctx)
        if a.stream:
            hooks.update(_stream_hooks())
        fleet_kw: dict = {}
        m, n = member("agv")
        if m is not None:
            from .fleet import PEER_RADIUS
            from .fleet_radio import FleetRadio

            fleet_kw = {
                "name": m.name,
                "model": m.model("rp_agv"),
                "home": m.home,
                "lanes": list(m.lanes),
                "odometry_topic": m.odometry_topic,
                "radio": FleetRadio(m.name, "agv", PEER_RADIUS[True]) if n > 1 else None,
            }
        res = run_agv_gazebo(layout, params, max_sim_time_s=a.max_sim_time, out=a.out, **fleet_kw, **hooks)
        if a.stream:
            _stream("summary", **res)
        else:
            print(json.dumps(res, indent=1))
        return 0

    if a.cmd == "ardupilot":
        from .airframe import vehicle
        from .ardupilot import run_ardupilot

        fleet_kw: dict = {}
        m, n = member("drone")
        if m is not None:
            from .fleet import PEER_RADIUS
            from .fleet_radio import FleetRadio

            v = vehicle(m.robot)
            v = dataclasses.replace(v, model=m.model(v.model))
            a.url = m.mavlink_url
            fleet_kw = {
                "name": m.name,
                "home": m.home,
                "lanes": list(m.lanes),
                "odometry_topic": m.odometry_topic,
                "radio": FleetRadio(m.name, "drone", PEER_RADIUS[False]) if n > 1 else None,
            }
        else:
            from .robots import default_drone

            v = vehicle(a.vehicle or default_drone())
        hooks: dict = {}
        if a.tree:
            from .editor.nodes import build_from_graph

            graph = json.loads(a.tree.read_text())
            hooks["tree_factory"] = lambda ctx: build_from_graph(graph, ctx)
        if a.stream:
            hooks.update(_stream_hooks())
        res = run_ardupilot(
            layout,
            params,
            a.url,
            model=v.model,
            max_sim_time_s=a.max_sim_time,
            out=a.out,
            home_z=v.home_z,
            rig=v.rig,
            imu_xyz=v.fc_imu_xyz,
            **fleet_kw,
            **hooks,
        )
        if a.stream:
            _stream("summary", **res)
        else:
            print(json.dumps(res, indent=1))
        return 0

    if a.cmd == "tree":
        if a.robot == "agv":
            root = build_agv_tree(MissionContext(AgvSim(layout), layout))
        else:
            root = build_tree(MissionContext(SimVehicle(layout), layout))
        print(json.dumps(tree_to_dict(root), indent=1) if a.json else py_trees.display.unicode_tree(root))
        return 0

    cfg = RunConfig(
        robot=a.robot,
        layout=layout,
        sim=SimConfig(
            seed=a.seed,
            start_battery_pct=a.battery,
            wind_sigma=a.wind,
            vo_dropouts=a.vo_dropout,
            obstacles=_obstacles(layout, a.obstacle),
        ),
        mission=MissionParams(altitude=a.altitude, sweep_speed=a.speed),
    )

    def show(ev: dict) -> None:
        if ev["type"] in ("log", "end"):
            print(f"{ev['t']:7.1f}s  {ev['node']:<24} {ev['msg']}")

    if scenario:
        cfg = dataclasses.replace(
            cfg,
            layout=layout,
            mission=params,
            max_time_s=scenario.max_time_s,
            sim=dataclasses.replace(scenario.sim, obstacles=_obstacles(layout, a.obstacle)),
        )
    if scenario or a.fleet > 1:
        if not scenario and a.robot != "drone":
            print("--fleet: drones only, so far", file=sys.stderr)
            return 2
        from .fleet import run_fleet

        def show_fleet(ev: dict) -> None:
            if ev["type"] in ("log", "end"):
                print(f"{ev['t']:7.1f}s  {ev['robot']:<9} {ev['node']:<24} {ev['msg']}")

        if scenario:
            from .editor.nodes import AS_DRAWN, build_from_graph

            def factory(k: int, robot: str):
                f = scenario.tree_file(k)
                if f is None:
                    return build_agv_tree if robot == "agv" else build_tree
                g = {**json.loads(f.read_text()), AS_DRAWN: True}  # its own tree: as drawn
                return lambda ctx, g=g: build_from_graph(g, ctx)

            fr = run_fleet(
                cfg,
                len(scenario.robots),
                on_event=None if a.quiet else show_fleet,
                tree_factory=[factory(k, r) for k, r in enumerate(scenario.fleet)],
                robots=scenario.fleet,
                homes=[r.home for r in scenario.robots],
                lanes=[r.lanes for r in scenario.robots],
            )
        else:
            fr = run_fleet(cfg, a.fleet, on_event=None if a.quiet else show_fleet)
        print(json.dumps(fr.summary(), indent=1))
        if a.out:
            a.out.mkdir(parents=True, exist_ok=True)
            (a.out / "summary.json").write_text(json.dumps(fr.summary(), indent=1))
            with open(a.out / "events.jsonl", "w") as f:
                f.writelines(json.dumps(e) + "\n" for e in fr.events)
            try:
                from .plot import plot_fleet

                plot_fleet(fr, layout, str(a.out / "path.png"))
            except ImportError:
                pass
        return 0 if fr.collisions == 0 and fr.outcome != "crashed" else 1

    res = run_mission(cfg, on_event=None if a.quiet else show)
    print(json.dumps(res.summary(), indent=1))
    if a.out:
        a.out.mkdir(parents=True, exist_ok=True)
        with open(a.out / "events.jsonl", "w") as f:
            f.writelines(json.dumps(e) + "\n" for e in res.events)
        with open(a.out / "trace.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(res.trace[0]))
            w.writeheader()
            w.writerows(
                {k: (round(float(v), 4) if isinstance(v, float) else v) for k, v in t.items()} for t in res.trace
            )
        (a.out / "summary.json").write_text(json.dumps(res.summary(), indent=1))
        try:
            from .plot import plot_run

            plot_run(res, layout, str(a.out / "path.png"), robot=a.robot)
        except ImportError:
            print("matplotlib not installed, skipping path.png", file=sys.stderr)
    return 0 if res.outcome != "crashed" else 1


if __name__ == "__main__":
    sys.exit(main())
