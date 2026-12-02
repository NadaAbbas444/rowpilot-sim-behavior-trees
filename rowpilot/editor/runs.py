"""Mission runs started from the editor, in one of three simulators:

- "python": rowpilot's own simulator (sim.py), in a thread. Fast (any speed), no Gazebo, ArduPilot
  or OpenVINS: the tree, perception and control against a modelled drone.
- "gazebo": the full chain, as scripts/run_ardupilot_sim.sh runs it: Gazebo (with its window, the
  drone and live camera screens), ArduCopter SITL, OpenVINS on the drone's simulated stereo camera, and the tree
  flying ArduPilot over MAVLink. Real time. The script's `rowpilot ardupilot --stream` prints the run
  as JSON lines, which are read here; OpenVINS's own log is followed for its initialisation.
- "isaac": the same full chain with NVIDIA Isaac Sim in place of Gazebo (the run script with SIM=isaac;
  the Lacewing only). It runs as a Gazebo run does: same script, messages and results.

A run records everything it produces as a list of messages:

    {"kind": "event", "t": ..., "type": "status" | "log" | "end", "node": name, "id": graph id, ...}
    {"kind": "event", "t": ..., "type": "system", "source": "ardupilot" | "mavlink" | "ekf" | "vio" | "sim"
                      | "setup" | "editor", "node": source, "msg": ...}      what the flight stack says
    {"kind": "tick", "t", "x", "y", "z", "yaw", "est_x", "est_y", "battery", "vo_ok", "node"}
    {"kind": "end", "status": "finished" | "stopped" | "error", "summary": {...}, "error": str | None}

With several drones (a fleet, rowpilot.fleet: Settings.fleet), every drone flies the same tree, each only its
share of the lanes; events and ticks carry the drone's name ("robot": lacewing_0, iris_1 ...), and the
summary is the fleet's (fleet_summary) with each drone's in "members".

A viewer (the WebSocket in server.py) reads the list from the start and then waits for more, so
it can connect late, reconnect, or several viewers can watch one run.
"""

from __future__ import annotations

import asyncio
import json
import os
import re
import shlex
import signal
import subprocess
import threading
import time
import traceback
import uuid
from dataclasses import dataclass, field
from pathlib import Path

from ..layout import WarehouseLayout
from ..mission import MissionParams
from ..runner import RunConfig, run_mission
from ..sim import SimConfig
from .nodes import build_from_graph

REPO = Path(__file__).resolve().parents[2]


def _default_drone() -> str:
    from ..robots import default_drone

    return default_drone()


@dataclass
class Settings:
    """What the editor's Run panel sets: the simulator, the warehouse and the mission."""

    simulator: str = "python"  # "python", "gazebo" or "isaac"
    robot: str = "drone"  # "drone" (the vehicle below) or "agv" (the warehouse AGV: no ArduPilot, not in Isaac)
    lanes: int = 6
    open_ends: bool = False
    row_length: float = WarehouseLayout.row_length
    path_width: float = 1.6
    overhang: str = "none"  # things sticking out into the lanes up high: none, light, heavy (rowpilot/overhang.py)
    # python simulator only
    seed: int = 0
    battery: float = 100.0
    wind: float = 0.3
    vo_dropouts: list[tuple[float, float]] = field(default_factory=list)
    speed: float = 20.0
    max_time_s: float = 1800.0
    # both
    altitude: float = 1.5
    sweep_speed: float = 0.8
    # the drones: one robot profile (rowpilot.robots) per drone, e.g. ["lacewing"] or ["lacewing", "iris"].
    # In Gazebo, each flies as its profile says; the Python simulator models one kind of drone, so there only
    # how many counts. Several: a fleet (rowpilot.fleet), the lanes split between them. Not the AGV or Isaac Sim.
    fleet: list[str] = field(default_factory=lambda: [_default_drone()])
    # each drone's tree, by fleet position: "" the tree on the canvas (shared: each drone its lanes), or a saved
    # tree's name (its own, flown as drawn: every lane in it). Missing entries: "".
    trees: list[str] = field(default_factory=list)
    # each robot's take-off spot [x, y] (m) and lanes (from 1), by fleet position: None, or missing, the default
    # (rowpilot.fleet.homes, round-robin). A scenario file sets them (rowpilot.scenario).
    homes: list[list[float] | None] = field(default_factory=list)
    mission_params: dict[str, float] = field(default_factory=dict)  # the mission's other parameters (MissionParams)
    lanes_of: list[list[int] | None] = field(default_factory=list)
    # gazebo and isaac only
    gazebo_window: bool = True  # the simulator's window (Gazebo's or Isaac Sim's)

    def kind(self, k: int) -> str:
        """Robot k's kind: "agv" or "drone" (alone: Settings.robot)."""
        if len(self.fleet) < 2:
            return self.robot
        return "agv" if self.fleet[k] == "agv" else "drone"

    def tree_of(self, k: int) -> str:
        return self.trees[k] if k < len(self.trees) else ""

    def _own(self, values: list, k: int):
        return values[k] if k < len(values) else None

    def robots(self) -> list[str]:
        """The robots, a profile or "agv" each (alone: the AGV if Settings.robot says so)."""
        return ["agv"] if len(self.fleet) < 2 and self.robot == "agv" else list(self.fleet)

    def members(self):
        """The robots as fleet members, with their own spots and lanes (rowpilot.fleet.members)."""
        from ..fleet import members

        n = len(self.robots())
        homes = [tuple(h) if (h := self._own(self.homes, k)) else None for k in range(n)]
        lanes = [tuple(i - 1 for i in ls) if (ls := self._own(self.lanes_of, k)) else None for k in range(n)]
        return members(self.layout(), self.robots(), homes, lanes)

    def scenario(self):
        """These settings as a scenario (rowpilot.scenario): the warehouse, mission, robots and the Python
        simulator's settings."""
        from ..scenario import RobotSpec, Scenario

        robots = [
            RobotSpec(
                r,
                tuple(h) if (h := self._own(self.homes, k)) else None,
                tuple(i - 1 for i in ls) if (ls := self._own(self.lanes_of, k)) else None,
                self.tree_of(k) or None,
            )
            for k, r in enumerate(self.robots())
        ]
        rc = self.run_config()
        return Scenario(rc.layout, rc.mission, rc.sim, self.max_time_s, robots)

    @property
    def vehicle(self) -> str:
        """The (first) drone's profile."""
        return self.fleet[0]

    def layout(self) -> WarehouseLayout:
        return WarehouseLayout(
            n_lanes=self.lanes,
            row_length=self.row_length,
            path_width=self.path_width,
            closed_end=not self.open_ends,
            overhang=self.overhang,
        )

    def run_config(self) -> RunConfig:
        return RunConfig(
            layout=self.layout(),
            sim=SimConfig(
                seed=self.seed,
                start_battery_pct=self.battery,
                wind_sigma=self.wind,
                vo_dropouts=[tuple(d) for d in self.vo_dropouts],
            ),
            mission=MissionParams(
                **{**self.mission_params, "altitude": self.altitude, "sweep_speed": self.sweep_speed}
            ),
            max_time_s=self.max_time_s,
            robot=self.robot,
        )

    def warehouse_args(self) -> list[str]:
        """The warehouse as `rowpilot world` / `rowpilot ardupilot` options."""
        args = ["--lanes", str(self.lanes), "--length", f"{self.row_length:g}", "--path-width", f"{self.path_width:g}"]
        args += ["--open-ends"] if self.open_ends else []
        return args + ([] if self.overhang == "none" else ["--overhang", self.overhang])


def fleet_trees(s: Settings) -> str:
    """Who flies what, in words."""

    team = s.members()
    return "; ".join(
        f"{m.name} its tree {s.tree_of(m.index)!r}"
        if s.tree_of(m.index)
        else f"{m.name} the {'canvas' if s.kind(m.index) == s.robot else 'mission'} tree, lanes "
        + (", ".join(str(i + 1) for i in m.lanes) or "none")
        for m in team
    )


def fleet_summary(fleet: dict) -> dict:
    """A fleet's summary with the fields of one drone's on top (the editor shows those): every lane swept,
    the worst lane error and the lowest battery of any drone, and the longest flight."""
    ms = fleet["members"]
    out = {
        "duration_s": max((m.get("duration_s", 0.0) for m in ms), default=0.0),
        "battery_end_pct": min((m.get("battery_end_pct", 0.0) for m in ms), default=0.0),
        "lanes_completed": sorted({lane for m in ms for lane in m.get("lanes_completed", [])}),
        "lane_rms_error_m": {k: v for m in ms for k, v in (m.get("lane_rms_error_m") or {}).items()},
        "max_lane_error_m": max((m.get("max_lane_error_m", 0.0) for m in ms), default=0.0),
        "obstacle_stops": sum(m.get("obstacle_stops", 0) for m in ms),
    }
    return {**out, **fleet}


class Run:
    """A run in the Python simulator (and the message log every run kind shares).
    graphs: each drone's tree in a fleet (the canvas tree, or its own with AS_DRAWN set); default: graph."""

    def __init__(self, graph: dict, settings: Settings, graphs: list[dict] | None = None):
        self.id = uuid.uuid4().hex[:12]
        self.graph, self.settings = graph, settings
        self.graphs = graphs or [graph] * max(1, len(settings.fleet))
        self.status = "running"
        self.summary: dict | None = None
        self.error: str | None = None
        self.created = time.time()
        self.messages: list[dict] = []
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._waiters: set[tuple[asyncio.AbstractEventLoop, asyncio.Event]] = set()
        self.thread = threading.Thread(target=self._run, name=f"run-{self.id}", daemon=True)

    # ---- producer (the run's thread) ---------------------------------------------------------
    def _push(self, msg: dict) -> None:
        with self._lock:
            self.messages.append(msg)
            waiters = list(self._waiters)
        for loop, ev in waiters:
            try:
                loop.call_soon_threadsafe(ev.set)
            except RuntimeError:  # that viewer's event loop has closed
                pass

    def _system(self, source: str, msg: str, t: float = 0.0, robot: str | None = None) -> None:
        ev = {"kind": "event", "t": t, "type": "system", "source": source, "node": source, "msg": msg}
        self._push({**ev, "robot": robot} if robot else ev)

    def _run(self) -> None:
        s = self.settings
        wall0 = time.monotonic()
        if s.robot == "agv":
            self._system(
                "sim",
                "Python simulator: the tree drives a modelled warehouse AGV (plain motor control: on the "
                "guide line in the aisles, on its wheels' odometry in the cross-aisle)",
            )
        else:
            self._system(
                "sim",
                "Python simulator: the tree, lane perception and control against a modelled drone "
                "(no Gazebo, ArduPilot or OpenVINS; choose Gazebo in Run settings for those)",
            )

        def on_tick(row: dict) -> bool:
            self._push({"kind": "tick", **row})
            if s.speed > 0:
                ahead = row["t"] / s.speed - (time.monotonic() - wall0)
                if ahead > 0:
                    self._stop.wait(ahead)
            return not self._stop.is_set()

        try:
            kw = {
                "on_event": lambda ev: self._push({"kind": "event", **ev}),
                "tree_factory": lambda ctx: build_from_graph(self.graph, ctx),
                "on_tick": on_tick,
            }
            if len(s.fleet) > 1 or any(s.homes) or any(s.lanes_of):  # a fleet, or a robot with its own spot
                from ..fleet import run_fleet

                team = s.members()
                kw["tree_factory"] = [lambda ctx, g=g: build_from_graph(g, ctx) for g in self.graphs[: len(team)]]
                if len(team) > 1:
                    self._system("sim", f"{len(team)} robots: {fleet_trees(s)} (rowpilot.fleet)")
                fleet = run_fleet(
                    s.run_config(),
                    len(team),
                    robots=s.robots(),
                    homes=[m.home for m in team],
                    lanes=[m.lanes for m in team],
                    **kw,
                )
                self.summary = fleet_summary(fleet.summary())
                outcome = fleet.outcome
            else:
                res = run_mission(s.run_config(), **kw)
                self.summary, outcome = res.summary(), res.outcome
            self.status = "stopped" if outcome == "stopped" else "finished"
        except Exception as e:  # a node raised: report it to the editor instead of losing the thread
            self.status, self.error = "error", f"{type(e).__name__}: {e}"
            traceback.print_exc()
        self._finish()

    def _finish(self) -> None:
        self._push({"kind": "end", "status": self.status, "summary": self.summary, "error": self.error})

    # ---- control ---------------------------------------------------------------------------------
    def start(self) -> Run:
        self.thread.start()
        return self

    def stop(self) -> None:
        self._stop.set()

    def kill(self) -> None:
        self.stop()

    @property
    def done(self) -> bool:
        return self.status != "running"

    def info(self) -> dict:
        return {
            "id": self.id,
            "simulator": self.settings.simulator,
            "status": self.status,
            "created": self.created,
            "summary": self.summary,
            "error": self.error,
            "messages": len(self.messages),
        }

    # ---- consumers ---------------------------------------------------------------------------------
    async def follow(self, start: int = 0):
        """Yield batches of messages from index `start` on, as they come, until the run has ended."""
        loop, ev = asyncio.get_running_loop(), asyncio.Event()
        key = (loop, ev)
        with self._lock:
            self._waiters.add(key)
        try:
            n = start
            while True:
                ev.clear()
                with self._lock:
                    batch = self.messages[n:]
                if batch:
                    n += len(batch)
                    yield batch
                    if batch[-1]["kind"] == "end":
                        return
                    continue
                await ev.wait()
        finally:
            with self._lock:
                self._waiters.discard(key)


# ---- the full chain: Gazebo + ArduPilot SITL + OpenVINS -----------------------------------------------
@dataclass
class GazeboSetup:
    """Where the full simulation lives (scripts/setup_ardupilot_sim.sh puts it there)."""

    ardupilot: Path = Path.home() / "ardupilot"
    ardupilot_gazebo: Path = Path.home() / "ardupilot_gazebo"
    script: Path = REPO / "scripts" / "run_ardupilot_sim.sh"
    runs_dir: Path = REPO / "runs"
    check_tools: bool = True  # tests run a stand-in script and skip the checks
    isaac_python: Path = Path(os.environ.get("ISAAC_PYTHON", REPO / ".venv-isaac/bin/python"))

    def missing(self, simulator: str = "gazebo", robot: str = "drone") -> list[str]:
        """What is not there yet, in words; empty when the full simulation can run in that simulator for
        that robot. Isaac Sim needs ArduPilot, OpenVINS and .venv-sim, not Gazebo or its plugin; the AGV
        (Gazebo only) needs Gazebo and OpenVINS, not ArduPilot (plain motor control)."""
        if not self.check_tools:
            return [] if self.script.is_file() else [f"{self.script} is missing"]
        need = {"the run script": self.script}
        if robot != "agv":
            need["ArduCopter SITL (scripts/setup_ardupilot_sim.sh)"] = self.ardupilot / "build/sitl/bin/arducopter"
        need |= {
            "the simulation's Python environment .venv-sim (scripts/setup_ardupilot_sim.sh)": REPO
            / ".venv-sim/bin/python",
            "the OpenVINS bridge build/vio/vio_bridge (scripts/setup_ardupilot_sim.sh)": REPO / "build/vio/vio_bridge",
        }
        if simulator == "isaac":
            need["Isaac Sim (scripts/setup_isaac_sim.sh)"] = self.isaac_python
        elif robot != "agv":
            need["the ardupilot_gazebo plugin (scripts/setup_ardupilot_sim.sh)"] = self.ardupilot_gazebo / "build"
        out = [what for what, path in need.items() if not path.exists()]
        has_gz = any((Path(d) / "gz").is_file() for d in os.environ.get("PATH", "").split(os.pathsep))
        if simulator != "isaac" and not has_gz:
            out.append("Gazebo Harmonic (the gz command)")
        return out


ANSI = re.compile(r"\x1b\[[0-9;]*m")
MEMBER_LINE = re.compile(r"^\[([a-z][a-z0-9_]*)\] (.*)$")  # a fleet's mission lines: "[lacewing_0] ..."


def openvins_line(line: str) -> str | None:
    """The OpenVINS log lines worth showing (it prints its state at 20 Hz); None for the rest."""
    line = ANSI.sub("", line).strip()
    if line.startswith("[vio_bridge] listening"):
        return "VIO bridge running: D435i infrared pair + IMU -> OpenVINS"
    if "failed static init" in line:
        return "OpenVINS waiting to initialise: " + line.split("failed static init:", 1)[1].strip()
    if line.startswith("[init]: successful initialization"):
        return "OpenVINS initialised"
    if line.startswith(("[init]: orientation", "[init]: position", "[init]: velocity", "[init]: bias")):
        return "OpenVINS " + line.removeprefix("[init]: ")
    return None


class GazeboRun(Run):
    """A run of the full simulation: starts the run script and turns its output into messages."""

    STOP_GRACE_S = 60.0  # landing and closing everything after "stop"
    STOP_STALL_S = 15.0  # after "stop", this long without a line from the run: nothing is landing, end it all
    LEFTOVER_S = 5.0  # the script has exited: this long for what it started to let go of its output

    def __init__(self, graph: dict, settings: Settings, setup: GazeboSetup, graphs: list[dict] | None = None):
        super().__init__(graph, settings, graphs)
        self.setup = setup
        self.out = setup.runs_dir / f"editor-{time.strftime('%Y%m%d-%H%M%S')}-{self.id[:6]}"
        self.proc: subprocess.Popen | None = None
        self.t = 0.0  # latest simulation time, for the flight stack's messages
        self.mission_started = False  # the mission process is up (it reads 'stop' and lands)
        self.members: dict[str, dict] = {}  # a fleet: each drone's summary, by name
        self.last_output = time.monotonic()  # when the run script last printed a line
        self._killing = False
        self._kill_lock = threading.Lock()
        self._eof = threading.Event()  # the run script's output has ended

    def _system(self, source: str, msg: str, t: float | None = None, robot: str | None = None) -> None:
        super()._system(source, msg, self.t if t is None else t, robot)

    def _run(self) -> None:
        s, setup = self.settings, self.setup
        try:
            self.out.mkdir(parents=True, exist_ok=True)
            tree = self.out / "tree.json"
            tree.write_text(json.dumps(self.graph, indent=1))
            env = {
                **os.environ,
                "PYTHONNOUSERSITE": "1",
                "TREE": str(tree),
                "STREAM": "1",
                "OUT_DIR": str(self.out),
                "VEHICLE": "agv" if s.robot == "agv" else s.vehicle,
                "FLEET": " ".join(s.fleet) if len(s.fleet) > 1 else ("" if s.robot == "agv" else s.vehicle),
                "SIM": "isaac" if s.simulator == "isaac" else "gazebo",
                "HEADLESS": "0" if s.gazebo_window else "1",
                "WAREHOUSE_ARGS": shlex.join(s.warehouse_args()),
            }
            # the spots, lanes and mission as a scenario file (its trees: TREE_<k> below)
            sc = s.scenario()
            for r in sc.robots:
                r.tree = None
            (self.out / "scenario.yaml").write_text(sc.to_yaml())
            env["SCENARIO"] = str(self.out / "scenario.yaml")
            if len(s.fleet) > 1:  # each drone's own tree, if it has one (the run script's TREE_<k>)
                for k, g in enumerate(self.graphs):
                    if g is not self.graph:
                        own = self.out / f"tree_{k}.json"
                        own.write_text(json.dumps(g, indent=1))
                        env[f"TREE_{k}"] = str(own)
                self._system("setup", f"{len(s.fleet)} drones: {fleet_trees(s)}")
            cmd = [str(setup.script), str(setup.ardupilot), str(setup.ardupilot_gazebo)]
            sim = "Isaac Sim" if s.simulator == "isaac" else "Gazebo"
            what = (
                " + ".join(s.fleet)
                if len(s.fleet) > 1
                else ("the warehouse AGV, no ArduPilot" if s.robot == "agv" else s.vehicle)
            )
            self._system("setup", f"starting the full simulation in {sim} ({what}); results in {self.out}")
            if self._stop.is_set():  # stopped before it started
                raise _StoppedEarly
            self.proc = subprocess.Popen(
                cmd,
                env=env,
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
                start_new_session=True,  # its own process group, so it can all be ended together
            )
            if self._stop.is_set():  # Stop came while it was being started (stop() saw no process yet)
                threading.Thread(target=self.kill, daemon=True).start()
            threading.Thread(target=self._follow_openvins, daemon=True).start()
            threading.Thread(target=self._reap, daemon=True).start()
            for line in self.proc.stdout:
                self.last_output = time.monotonic()
                self._line(line.rstrip("\n"))
            self._eof.set()
            code = self.proc.wait()
            if self.members:
                ms = [{"robot": n, **m} for n, m in self.members.items()]
                bad = [m["outcome"] for m in ms if m.get("outcome") != "completed"]
                n = len(self.settings.fleet)
                if len(ms) < n:
                    bad.append(f"{n - len(ms)} of {n} drones ended without a summary")
                self.summary = fleet_summary({"outcome": bad[0] if bad else "completed", "members": ms})
            if self.summary is not None:
                self.status = "stopped" if self._stop.is_set() else "finished"
            elif self._stop.is_set():
                self.status = "stopped"
            else:
                self.status, self.error = "error", f"the simulation ended (exit code {code}) before the mission did"
        except _StoppedEarly:
            self.status = "stopped"
        except Exception as e:
            self.status, self.error = "error", f"{type(e).__name__}: {e}"
            traceback.print_exc()
        self._eof.set()
        self._stop.set()  # ends the OpenVINS log follower
        self._finish()

    def _line(self, line: str) -> None:
        robot = None
        if len(self.settings.fleet) > 1 and (m := MEMBER_LINE.match(line)):
            robot, line = m.groups()
        if line.startswith("@rowpilot "):
            self.mission_started = True
            try:
                msg = json.loads(line[len("@rowpilot ") :])
            except json.JSONDecodeError:
                return
            kind = msg.pop("kind", None)
            if robot:
                msg["robot"] = robot
            if kind == "summary":
                msg["duration_s"] = msg.pop("sim_duration_s", 0.0)
                if robot:
                    self.members[robot] = msg
                else:
                    self.summary = msg
            elif kind == "tick":
                self.t = msg["t"]
                self._push({"kind": "tick", **msg})
            elif kind == "event":
                if msg.get("t") is None:
                    msg["t"] = self.t
                self._push({"kind": "event", **msg})
            return
        if line.strip():  # the run script's own progress, and any error output
            self._system("setup", line.rstrip(), robot=robot)

    def _follow_openvins(self) -> None:
        """OpenVINS writes to its own log file (each drone's, in a fleet): show its initialisation as it happens."""

        s = self.settings
        if len(s.fleet) > 1:
            logs = {m.name: self.out / m.name / "openvins.log" for m in s.members()}
        else:
            logs = {"": self.out / "openvins.log"}
        pos = dict.fromkeys(logs, 0)
        said: set[tuple[str, str]] = set()
        while not self._stop.is_set():
            for name, path in logs.items():
                if not path.is_file():
                    continue
                with open(path, errors="replace") as f:
                    f.seek(pos[name])
                    chunk = f.read()
                    pos[name] = f.tell()
                for raw in chunk.splitlines():
                    msg = openvins_line(raw)
                    if msg and (name, msg) not in said:
                        said.add((name, msg))
                        self._system("vio", msg, robot=name or None)
            self._stop.wait(0.5)

    def stop(self) -> None:
        """Land and end: 'stop' to the mission process, then end the whole simulation if it has not ended
        within STOP_GRACE_S, or at once if the run goes quiet (a landing streams ticks; a simulator that has
        died does not). Still starting up (nothing flying yet), or Stop pressed again: end it at once."""
        if self.done:
            return
        again = self._stop.is_set()
        self._stop.set()  # before looking at self.proc: _run looks at _stop after setting it, so one of us kills
        p = self.proc
        if again:  # Stop again while landing: do not wait any longer
            if p is not None and not self._killing:
                self._system("editor", "stop again: closing the simulation now")
                threading.Thread(target=self.kill, daemon=True).start()
            return
        if p is None or not self.mission_started or p.poll() is not None:
            # starting up (no process yet: _run ends it as soon as it is there), or the script has gone but
            # what it started is still there
            if p is not None and p.poll() is not None:
                self._system("editor", "stop: the run script has ended, closing what it left running")
            else:
                self._system("editor", "stopped while starting: closing the simulation")
            if p is not None:
                threading.Thread(target=self.kill, daemon=True).start()
            return
        self._system("editor", "stop: landing, then closing the simulation")
        try:
            p.stdin.write("stop\n")
            p.stdin.flush()
        except (BrokenPipeError, OSError, ValueError):
            pass
        threading.Thread(target=self._kill_later, daemon=True).start()

    def _kill_later(self) -> None:
        p, t0 = self.proc, time.monotonic()
        while True:
            try:
                p.wait(0.25)
                return
            except subprocess.TimeoutExpired:
                pass
            if self._killing:
                return
            now = time.monotonic()
            if now - t0 > self.STOP_GRACE_S:
                why = f"not ended {self.STOP_GRACE_S:g} s after stop"
                break
            if now - max(self.last_output, t0) > self.STOP_STALL_S:
                why = f"nothing from the simulation for {self.STOP_STALL_S:g} s (the simulator has stopped?)"
                break
        self._system("editor", why + ": closing it")
        self.kill()

    def _reap(self) -> None:
        """Once the run script has exited, whatever it started and left behind in its process group (holding
        its output, and ArduPilot's ports) goes too, so the run always ends."""
        p = self.proc
        p.wait()
        if not self._eof.wait(self.LEFTOVER_S):
            self._killpg(signal.SIGKILL)

    def _killpg(self, sig: int) -> bool:
        """sig to the run script's process group; False when nothing is left in it."""
        try:
            os.killpg(self.proc.pid, sig)
            return True
        except ProcessLookupError:
            return False
        except PermissionError:  # the group id reused by another user's processes
            return False

    def kill(self) -> None:
        """End the run script's process group (its exit trap closes Gazebo, ArduPilot and OpenVINS), then
        anything left in it. Also when the script itself has already exited."""
        self._stop.set()
        p = self.proc
        if p is None:  # not started: _run sees _stop and does not start it, or kills it once it is there
            return
        with self._kill_lock:
            if self._killing:
                return
            self._killing = True
        for sig, wait in ((signal.SIGTERM, 15.0), (signal.SIGKILL, 5.0)):
            if not self._killpg(sig):
                return
            try:
                p.wait(wait)
                break
            except subprocess.TimeoutExpired:
                continue
        self._killpg(signal.SIGKILL)  # the script has gone: what it left behind


class _StoppedEarly(Exception):
    """Stop before the run script was started."""


class RunManager:
    """Keeps the latest runs; at most `max_active` Python runs and one full-chain run (Gazebo or Isaac
    Sim: they share ArduPilot's ports) at once."""

    def __init__(self, keep: int = 20, max_active: int = 4, gazebo: GazeboSetup | None = None):
        self.keep, self.max_active = keep, max_active
        self.gazebo = gazebo or GazeboSetup()
        self.runs: dict[str, Run] = {}

    def simulators(self) -> dict:
        out = {"python": {"available": True, "missing": []}}
        for sim in ("gazebo", "isaac"):
            missing = self.gazebo.missing(sim)
            out[sim] = {"available": not missing, "missing": missing}
        agv = self.gazebo.missing("gazebo", "agv")
        out["gazebo_agv"] = {"available": not agv, "missing": agv}
        return out

    def start(self, graph: dict, settings: Settings, graphs: list[dict] | None = None) -> Run:
        active = [r for r in self.runs.values() if not r.done]
        if settings.robot not in ("drone", "agv"):
            raise ValueError(f"unknown robot {settings.robot!r}")
        if not settings.fleet:
            raise ValueError("no drone chosen")
        if len(settings.fleet) > 1:
            if settings.simulator == "isaac":
                raise ValueError("Isaac Sim flies one drone; choose Gazebo or the Python simulator for several")

            settings.members()  # ValueError: the take-off spots or lanes do not fit this warehouse
        if settings.simulator in ("gazebo", "isaac"):
            name = "Isaac Sim" if settings.simulator == "isaac" else "Gazebo"
            kinds = {settings.kind(k) for k in range(len(settings.fleet))}
            if settings.simulator == "isaac" and kinds != {"drone"}:
                raise ValueError("Isaac Sim flies the drones only")
            if "drone" in kinds:
                from ..robots import ProfileError, profile

                for vehicle in dict.fromkeys(v for v in settings.fleet if v != "agv"):
                    try:
                        drone = profile(vehicle)
                    except ProfileError as e:
                        raise ValueError(str(e)) from e
                    if settings.simulator not in drone.simulators:
                        sims = ", ".join(drone.simulators)
                        raise ValueError(f"{name} does not fly the {drone.title} (it flies in {sims})")
                    why = drone.unavailable()
                    if why:
                        raise ValueError(why)
            missing = list(
                dict.fromkeys(m for kind in sorted(kinds) for m in self.gazebo.missing(settings.simulator, kind))
            )
            if missing:
                raise ValueError(f"the {name} simulation is not set up: missing " + "; ".join(missing))
            if any(isinstance(r, GazeboRun) for r in active):
                raise RuntimeError("a Gazebo or Isaac Sim run is already going (one at a time); stop it first")
            run: Run = GazeboRun(graph, settings, self.gazebo, graphs)
        else:
            if len(active) >= self.max_active:
                raise RuntimeError(f"{len(active)} runs are already going; stop one first")
            run = Run(graph, settings, graphs)
        self.runs[run.id] = run
        for old in sorted(self.runs.values(), key=lambda r: r.created)[: max(0, len(self.runs) - self.keep)]:
            if old.done:
                del self.runs[old.id]
        return run.start()

    def get(self, run_id: str) -> Run | None:
        return self.runs.get(run_id)

    def stop_all(self) -> None:
        for r in self.runs.values():
            r.stop()
        for r in self.runs.values():
            r.thread.join(timeout=5)
            if r.thread.is_alive():
                r.kill()
