"""A scenario: a whole setup in one YAML file, to keep, change and pass around.

    warehouse:                    # rowpilot.layout.WarehouseLayout: lanes, row_length, path_width, open_ends, ...
      lanes: 6
      overhang: light             # stock sticking out up high: none (default), light, heavy (rowpilot/overhang.py)
    mission:                      # rowpilot.mission.MissionParams: altitude, sweep_speed, obstacle_stop_m, ...
      altitude: 1.5
    python_sim:                   # the Python simulator only (rowpilot.sim.SimConfig): seed, wind, battery, ...
      seed: 0
    robots:                       # one entry per robot; several: a fleet (rowpilot.fleet)
      - robot: lacewing           # a drone profile (python -m rowpilot.robots list), or agv
        home: [-2.5, 0.0]         # optional: its take-off spot (an AGV: its dock), x y in m; else the default
        lanes: [1, 2, 3]          # optional: the lanes it sweeps (from 1); else round-robin
        tree: my-tree             # optional: its own tree, flown as drawn: a saved tree's name or a .json path

The same file works everywhere: the editor (Run settings: Load / Save scenario), the Python simulator
(python -m rowpilot run --scenario FILE) and Gazebo (SCENARIO=FILE ./scripts/run_ardupilot_sim.sh). The map,
the Gazebo world and every robot's mission all take the spots and lanes from it (fleet.members).

    python -m rowpilot.scenario check FILE      what it sets up: each robot, its spot and lanes
    python -m rowpilot.scenario env FILE        the run script's variables (FLEET, WAREHOUSE_ARGS, TREE_<k>)
"""

from __future__ import annotations

import argparse
import dataclasses
import shlex
import sys
from dataclasses import dataclass, field
from pathlib import Path

import yaml

from .layout import WarehouseLayout
from .mission import MissionParams
from .sim import SimConfig


def default_drone() -> str:
    """The drone a scenario without robots flies (rowpilot.robots.default_drone)."""
    from .robots import default_drone as d

    return d()


REPO = Path(__file__).resolve().parents[1]
TREES_DIR = REPO / "trees"  # where the editor saves trees (python -m rowpilot editor --trees)
AGV = "agv"

# YAML names for WarehouseLayout fields that read better another way
WAREHOUSE_ALIASES = {"lanes": "n_lanes"}
PYTHON_SIM_ALIASES = {"battery": "start_battery_pct", "wind": "wind_sigma"}


class ScenarioError(ValueError):
    pass


@dataclass
class RobotSpec:
    robot: str
    home: tuple[float, float] | None = None
    lanes: tuple[int, ...] | None = None  # from 0
    tree: str | None = None  # a saved tree's name, or a .json path (relative to the scenario file)


@dataclass
class Scenario:
    layout: WarehouseLayout = field(default_factory=WarehouseLayout)
    mission: MissionParams = field(default_factory=MissionParams)
    sim: SimConfig = field(default_factory=SimConfig)
    max_time_s: float = 1800.0
    robots: list[RobotSpec] = field(default_factory=lambda: [RobotSpec(default_drone())])
    path: Path | None = None  # the file it was read from (tree paths are relative to it)

    @property
    def fleet(self) -> list[str]:
        return [r.robot for r in self.robots]

    def members(self):
        """The robots as fleet members, with their spots and lanes (rowpilot.fleet.members)."""
        from .fleet import members

        return members(self.layout, self.fleet, [r.home for r in self.robots], [r.lanes for r in self.robots])

    def tree_file(self, k: int, trees_dir: Path = TREES_DIR) -> Path | None:
        """Robot k's own tree as a file (None: its kind's shared tree)."""
        t = self.robots[k].tree
        if not t:
            return None
        if t.endswith(".json"):
            p = Path(t).expanduser()
            return p if p.is_absolute() or self.path is None else (self.path.parent / p).resolve()
        return trees_dir / f"{t}.json"

    def warehouse_args(self) -> list[str]:
        lay = self.layout
        args = ["--lanes", str(lay.n_lanes), "--length", f"{lay.row_length:g}", "--path-width", f"{lay.path_width:g}"]
        args += [] if lay.closed_end else ["--open-ends"]
        return args + ([] if lay.overhang == "none" else ["--overhang", lay.overhang])

    def to_dict(self) -> dict:
        """The scenario as its YAML has it: only what differs from the defaults, besides the robots."""

        def changed(obj, default, aliases=None) -> dict:
            back = {v: k for k, v in (aliases or {}).items()}
            out = {}
            for f in dataclasses.fields(obj):
                v, d = getattr(obj, f.name), getattr(default, f.name)
                seq = isinstance(v, (tuple, list))
                if (list(v) != list(d)) if seq else (v != d):
                    out[back.get(f.name, f.name)] = [list(x) if isinstance(x, tuple) else x for x in v] if seq else v
            return out

        gh = changed(self.layout, WarehouseLayout(), WAREHOUSE_ALIASES)
        if "closed_end" in gh:
            gh["open_ends"] = not gh.pop("closed_end")
        gh = {"lanes": self.layout.n_lanes, **gh}
        sim = changed(self.sim, SimConfig(), PYTHON_SIM_ALIASES)
        if self.max_time_s != 1800.0:
            sim["max_time_s"] = self.max_time_s
        robots = []
        for r in self.robots:
            d: dict = {"robot": r.robot}
            if r.home is not None:
                d["home"] = [round(float(c), 3) for c in r.home]
            if r.lanes is not None:
                d["lanes"] = [i + 1 for i in r.lanes]
            if r.tree:
                d["tree"] = r.tree
            robots.append(d)
        out: dict = {"warehouse": gh}
        if m := changed(self.mission, MissionParams()):
            out["mission"] = m
        if sim:
            out["python_sim"] = sim
        out["robots"] = robots
        return out

    def to_yaml(self) -> str:
        head = "# rowpilot scenario (rowpilot/scenario.py, docs/scenarios.md)\n"
        return head + yaml.safe_dump(self.to_dict(), sort_keys=False, default_flow_style=None)


def _fields(section: str, data, cls, aliases: dict | None = None) -> dict:
    if data is None:
        return {}
    if not isinstance(data, dict):
        raise ScenarioError(f"{section}: expected a mapping (key: value), got {data!r}")
    names = {f.name: f for f in dataclasses.fields(cls)}
    out = {}
    for k, v in data.items():
        name = (aliases or {}).get(k, k)
        if name not in names:
            known = ", ".join(sorted({*(aliases or {}), *names} - set((aliases or {}).values())))
            raise ScenarioError(f"{section}: no setting {k!r}; it takes {known}")
        out[name] = v
    return out


def _number(where: str, v) -> float:
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        raise ScenarioError(f"{where}: expected a number, got {v!r}")
    return float(v)


def from_dict(data: dict | None, path: Path | None = None) -> Scenario:
    """A scenario from its YAML's contents. ScenarioError says what is wrong and where."""
    data = data or {}
    if not isinstance(data, dict):
        raise ScenarioError("a scenario is a mapping: warehouse, mission, python_sim, robots")
    unknown = set(data) - {"warehouse", "mission", "python_sim", "robots"}
    if unknown:
        raise ScenarioError(f"no section {sorted(unknown)[0]!r}; a scenario has warehouse, mission, python_sim, robots")
    layout_raw = dict(data.get("warehouse") or {})
    if "open_ends" in layout_raw:
        layout_raw["closed_end"] = not layout_raw.pop("open_ends")
    gh = _fields("warehouse", layout_raw, WarehouseLayout, WAREHOUSE_ALIASES)
    try:
        layout = WarehouseLayout(**gh)
    except ValueError as e:
        raise ScenarioError(f"warehouse: {e}") from e
    try:
        mission = MissionParams(**_fields("mission", data.get("mission"), MissionParams))
        sim_raw = dict(data.get("python_sim") or {})
        max_time = float(sim_raw.pop("max_time_s", 1800.0))
        sim_fields = _fields("python_sim", sim_raw, SimConfig, PYTHON_SIM_ALIASES)
        if "vo_dropouts" in sim_fields:
            sim_fields["vo_dropouts"] = [tuple(d) for d in sim_fields["vo_dropouts"]]
        sim = SimConfig(**sim_fields)
    except TypeError as e:
        raise ScenarioError(str(e)) from e
    raw = data.get("robots") or [{"robot": default_drone()}]
    if not isinstance(raw, list):
        raise ScenarioError("robots: expected a list, one entry per robot (- robot: lacewing)")
    robots = []
    for k, r in enumerate(raw, 1):
        where = f"robots[{k}]"
        if isinstance(r, str):
            r = {"robot": r}
        if not isinstance(r, dict) or "robot" not in r:
            raise ScenarioError(f"{where}: needs robot: (a drone profile, or agv)")
        extra = set(r) - {"robot", "home", "lanes", "tree"}
        if extra:
            raise ScenarioError(f"{where}: no setting {sorted(extra)[0]!r}; a robot takes robot, home, lanes, tree")
        home = r.get("home")
        if home is not None:
            if not isinstance(home, (list, tuple)) or len(home) != 2:
                raise ScenarioError(f"{where}.home: expected [x, y] in m, got {home!r}")
            home = (_number(f"{where}.home", home[0]), _number(f"{where}.home", home[1]))
        lanes = r.get("lanes")
        if lanes is not None:
            if not isinstance(lanes, (list, tuple)) or not all(
                isinstance(i, int) and not isinstance(i, bool) for i in lanes
            ):
                raise ScenarioError(f"{where}.lanes: expected lane numbers from 1, e.g. [1, 3], got {lanes!r}")
            lanes = tuple(i - 1 for i in lanes)
        tree = r.get("tree")
        if tree is not None and not isinstance(tree, str):
            raise ScenarioError(f"{where}.tree: expected a saved tree's name or a .json path, got {tree!r}")
        robots.append(RobotSpec(str(r["robot"]), home, lanes, tree or None))
    if not robots:
        raise ScenarioError("robots: at least one")
    sc = Scenario(layout, mission, sim, max_time, robots, path)
    try:
        sc.members()  # spots and lanes fit this warehouse
    except ValueError as e:
        raise ScenarioError(f"robots: {e}") from e
    return sc


def loads(text: str, path: Path | None = None) -> Scenario:
    try:
        data = yaml.safe_load(text)
    except yaml.YAMLError as e:
        raise ScenarioError(f"not valid YAML: {e}") from e
    return from_dict(data, path)


def load(path: Path | str) -> Scenario:
    path = Path(path).expanduser().resolve()
    try:
        return loads(path.read_text(), path)
    except ScenarioError as e:
        raise ScenarioError(f"{path.name}: {e}") from e


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("check", "env"):
        sub.add_parser(name).add_argument("file", type=Path)
    a = ap.parse_args(argv)
    try:
        sc = load(a.file)
    except (ScenarioError, OSError) as e:
        print(f"rowpilot.scenario: {e}", file=sys.stderr)
        return 2
    team = sc.members()
    if a.cmd == "check":
        lay = sc.layout
        kind = "open" if not lay.closed_end else "dead-end"
        print(f"warehouse: {lay.n_lanes} {kind} lanes, {lay.row_length:g} m rows")
        for m, r in zip(team, sc.robots, strict=True):
            lanes = ", ".join(str(i + 1) for i in m.lanes) or "none"
            tree = f", its own tree {r.tree}" if r.tree else ""
            print(f"  {m.name:<12} at ({m.home[0]:g}, {m.home[1]:g})  lanes {lanes}{tree}")
        return 0
    env = {"FLEET": " ".join(sc.fleet), "WAREHOUSE_ARGS": shlex.join(sc.warehouse_args())}
    for k in range(len(sc.robots)):
        if (f := sc.tree_file(k)) is not None:
            env[f"TREE_{k}"] = str(f)
    for k, v in env.items():
        print(f"{k}={shlex.quote(v)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
