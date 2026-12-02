"""The editor's web server (FastAPI).

    GET  /api/node-types               the node palette: types, categories, parameters
    GET  /api/default-tree             the mission tree (mission.build_tree) as a graph
    GET  /api/lane?lane=7              one lane's subtree, as in the mission tree (for Add lane)
    GET  /api/layout                   warehouse geometry and the planned path, for the map (?fleet=a,b: a fleet's)
    GET  /api/simulators               which simulators can run here (Gazebo needs the full setup)
    GET  /api/robots                   the drones' profiles (rowpilot.robots), and why one cannot fly here
    POST /api/validate                 {graph, settings} -> {errors: [{node, message}]}
    POST /api/runs                     {graph, settings} -> run info (422 with errors if the graph is wrong)
    GET  /api/runs, /api/runs/{id}     run info and summary
    POST /api/runs/{id}/stop
    WS   /api/runs/{id}/stream         every message of the run, from the start, in batches (see runs.py)
    GET/PUT/DELETE /api/trees/{name}   saved trees (JSON files in the trees folder); GET /api/trees lists them

The built web page (web/dist) is served at /, if it has been built.
"""

from __future__ import annotations

import json
import re
from contextlib import asynccontextmanager
from dataclasses import asdict, fields
from pathlib import Path
from typing import Annotated, Any, Literal

from fastapi import FastAPI, HTTPException, Query, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field, field_validator

from ..agv import planned_route as agv_route
from ..layout import WarehouseLayout
from ..mission import MissionParams
from ..robots import default_drone
from .nodes import AS_DRAWN, GRAPH_VERSION, default_graph, lane_graph, node_types, validate
from .runs import GazeboSetup, RunManager, Settings

WEB_DIST = Path(__file__).resolve().parents[2] / "web" / "dist"
TREE_NAME = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]{0,63}$")


class GraphNode(BaseModel):
    id: str
    type: str
    name: str
    params: dict[str, Any] = {}
    position: dict[str, float] | None = None


class GraphEdge(BaseModel):
    source: str
    target: str


class Graph(BaseModel):
    version: int = GRAPH_VERSION
    nodes: list[GraphNode]
    edges: list[GraphEdge] = []


class SettingsModel(BaseModel):
    simulator: Literal["python", "gazebo", "isaac"] = "python"
    robot: Literal["drone", "agv"] = "drone"
    fleet: list[Annotated[str, Field(pattern=r"^[a-z][a-z0-9_]*$")]] = Field(
        default_factory=lambda: [default_drone()],
        min_length=1,
        max_length=8,
        description="the robots: a drone profile (GET /api/robots) or agv each",
    )
    trees: list[Annotated[str, Field(pattern=r"^$|^[A-Za-z0-9_.-]{1,64}$")]] = Field(
        [], max_length=8, description="each drone's tree: '' the canvas tree, or a saved tree's name"
    )
    homes: list[tuple[float, float] | None] = Field([], max_length=8, description="each robot's spot [x, y], or null")
    lanes_of: list[list[Annotated[int, Field(ge=1, le=20)]] | None] = Field(
        [], max_length=8, description="each robot's lanes (from 1), or null: round-robin"
    )
    mission_params: dict[str, float] = Field({}, description="the mission's other parameters (MissionParams)")
    vehicle: str | None = Field(None, pattern=r"^[a-z][a-z0-9_]*$", description="old settings: one drone (fleet)")
    gazebo_window: bool = True
    lanes: int = Field(6, ge=1, le=20)
    open_ends: bool = False
    row_length: float = Field(WarehouseLayout.row_length, ge=3, le=100)
    path_width: float = Field(1.6, ge=0.8, le=4)
    overhang: Literal["none", "light", "heavy"] = "none"
    seed: int = Field(0, ge=0)
    battery: float = Field(100.0, ge=0, le=100)
    wind: float = Field(0.3, ge=0, le=3)
    vo_dropouts: list[tuple[float, float]] = []
    altitude: float = Field(1.5, ge=0.5, le=2.4)
    sweep_speed: float = Field(0.8, ge=0.1, le=2)
    speed: float = Field(20.0, ge=0, le=1000, description="simulated seconds per real second, 0 = flat out")
    max_time_s: float = Field(1800.0, ge=1, le=7200)

    @field_validator("mission_params")
    @classmethod
    def _mission_params(cls, v: dict[str, float]) -> dict[str, float]:
        known = {f.name for f in fields(MissionParams)}
        bad = sorted(set(v) - known)
        if bad:
            raise ValueError(f"no mission parameter {bad[0]!r}")
        return v

    def settings(self) -> Settings:
        d = self.model_dump()
        vehicle = d.pop("vehicle")
        if vehicle and "fleet" not in self.model_fields_set:
            d["fleet"] = [vehicle]
        return Settings(**d)


class ScenarioText(BaseModel):
    text: str = Field(max_length=200_000)


class RunRequest(BaseModel):
    graph: Graph
    settings: SettingsModel = SettingsModel()


def _graph(g: Graph) -> dict:
    return g.model_dump(exclude_none=True)


def layout_info(lay: WarehouseLayout, robot: str = "drone", fleet: list[str] | None = None, team=None) -> dict:
    """The warehouse for the map; with several robots (a fleet: a profile or "agv" each), each one's
    take-off spot or dock ("homes"), its lanes ("lanes_of", from 0) and which of them sweeps each lane
    ("lane_drone": its index, per lane; -1: nobody). team: the members (rowpilot.fleet.members), with any spots
    and lanes of their own; else the default ones."""
    from ..fleet import members

    if team is None:
        team = members(lay, fleet if fleet and len(fleet) > 1 else [robot])
    owner = [-1] * lay.n_lanes
    for m in reversed(team):
        for lane in m.lanes:
            owner[lane] = m.index
    return {
        "homes": [m.home for m in team],
        "lanes_of": [list(m.lanes) for m in team],
        "lane_drone": owner,
        "n_lanes": lay.n_lanes,
        "row_length": lay.row_length,
        "rack_depth": lay.rack_depth,
        "pitch": lay.pitch,
        "cross_aisle": lay.cross_aisle,
        "closed_end": lay.closed_end,
        "far_x": lay.far_x,
        "home": lay.home,
        "rack_centers_y": lay.rack_centers_y(),
        "lane_centers_y": [lay.lane_center_y(i) for i in range(lay.n_lanes)],
        "planned_route": agv_route(lay)
        if robot == "agv"
        else lay.planned_route(list(team[0].lanes), team[0].home),  # alone: from its own spot
    }


def create_app(
    trees_dir: Path | str = "trees", runs: RunManager | None = None, gazebo: GazeboSetup | None = None
) -> FastAPI:
    manager = runs or RunManager(gazebo=gazebo)

    @asynccontextmanager
    async def lifespan(app: FastAPI):
        yield
        manager.stop_all()

    app = FastAPI(title="rowpilot behaviour tree editor", version="0.1.0", lifespan=lifespan)
    trees = Path(trees_dir)
    app.state.runs = manager

    @app.get("/api/health")
    def health() -> dict:
        return {"ok": True}

    @app.get("/api/node-types")
    def get_node_types() -> list[dict]:
        return node_types()

    @app.get("/api/default-tree")
    def get_default_tree(
        lanes: Annotated[int, Query(ge=1, le=20)] = 6,
        open_ends: bool = False,
        robot: Literal["drone", "agv"] = "drone",
    ) -> dict:
        return default_graph(WarehouseLayout(n_lanes=lanes, closed_end=not open_ends), robot)

    @app.get("/api/lane")
    def get_lane(
        lane: Annotated[int, Query(ge=1, le=20)],
        open_ends: bool = False,
        robot: Literal["drone", "agv"] = "drone",
    ) -> dict:
        return lane_graph(lane, closed_end=not open_ends, robot=robot)

    @app.get("/api/layout")
    def get_layout(
        lanes: Annotated[int, Query(ge=1, le=20)] = 6,
        open_ends: bool = False,
        row_length: Annotated[float, Query(ge=3, le=100)] = WarehouseLayout.row_length,
        path_width: Annotated[float, Query(ge=0.8, le=4)] = 1.6,
        robot: Literal["drone", "agv"] = "drone",
        fleet: Annotated[str, Query(pattern=r"^[a-z0-9_,]{0,200}$")] = "",
    ) -> dict:
        return layout_info(
            WarehouseLayout(n_lanes=lanes, row_length=row_length, path_width=path_width, closed_end=not open_ends),
            robot,
            [r for r in fleet.split(",") if r],
        )

    @app.post("/api/layout")
    def post_layout(settings: SettingsModel) -> dict:
        """The warehouse for the map, for these run settings: the robots' own spots and lanes too (422: they
        do not fit)."""
        s = settings.settings()
        try:
            team = s.members()
        except ValueError as e:
            raise HTTPException(422, detail=str(e)) from e
        return layout_info(s.layout(), s.robot, team=team)

    @app.post("/api/scenario/export")
    def export_scenario(settings: SettingsModel) -> dict:
        """These run settings as a scenario file (YAML: rowpilot/scenario.py)."""
        return {"text": settings.settings().scenario().to_yaml()}

    @app.post("/api/scenario/import")
    def import_scenario(body: ScenarioText) -> dict:
        """Run settings from a scenario file (422 with what is wrong). Robots' trees are saved trees' names
        here; a .json path is dropped (with a warning): save that tree in the editor first."""
        from ..scenario import ScenarioError, loads

        try:
            sc = loads(body.text)
        except ScenarioError as e:
            raise HTTPException(422, detail=str(e)) from e
        lay, warnings = sc.layout, []
        trees_ = []
        for k, r in enumerate(sc.robots):
            if r.tree and r.tree.endswith(".json"):
                warnings.append(f"robot {k + 1}: {r.tree} is a file; in the editor, save it as a tree first")
                trees_.append("")
            elif r.tree and not (trees / f"{r.tree}.json").is_file():
                warnings.append(f"robot {k + 1}: no saved tree {r.tree!r}")
                trees_.append("")
            else:
                trees_.append(r.tree or "")
        fleet = sc.fleet
        robot = "agv" if fleet == ["agv"] else ("drone" if "agv" not in fleet else None)
        out = {
            "lanes": lay.n_lanes,
            "row_length": lay.row_length,
            "path_width": lay.path_width,
            "open_ends": not lay.closed_end,
            "overhang": lay.overhang,
            "altitude": sc.mission.altitude,
            "sweep_speed": sc.mission.sweep_speed,
            "mission_params": {
                f: v
                for f, v in vars(sc.mission).items()
                if f not in ("altitude", "sweep_speed") and v != getattr(MissionParams(), f)
            },
            "seed": sc.sim.seed,
            "battery": sc.sim.start_battery_pct,
            "wind": sc.sim.wind_sigma,
            "vo_dropouts": [list(d) for d in sc.sim.vo_dropouts],
            "max_time_s": sc.max_time_s,
            "fleet": fleet if fleet != ["agv"] else [default_drone()],
            "trees": trees_ if len(fleet) > 1 else [],
            "homes": [list(r.home) if r.home else None for r in sc.robots],
            "lanes_of": [[i + 1 for i in r.lanes] if r.lanes is not None else None for r in sc.robots],
            **({"robot": robot} if robot else {}),
        }
        return {"settings": out, "warnings": warnings}

    @app.get("/api/simulators")
    def get_simulators() -> dict:
        return manager.simulators()

    @app.get("/api/robots")
    def get_robots() -> list[dict]:
        """The drones (robot profiles: robots/<name>/robot.yaml and ROWPILOT_ROBOTS), and why one cannot fly here."""
        from ..robots import describe

        return describe()

    @app.get("/api/settings/defaults")
    def get_settings_defaults() -> dict:
        return asdict(Settings())

    @app.post("/api/validate")
    def post_validate(req: RunRequest) -> dict:
        s = req.settings.settings()
        return {"errors": validate(_graph(req.graph), s.layout(), s.robot)}

    def member_graphs(graph: dict, s: Settings) -> tuple[list[dict] | None, list[dict]]:
        """Each robot's tree in a fleet: the canvas tree (for robots of the canvas tree's kind, Settings.robot),
        its kind's mission tree (the other kind), or its own saved tree (flown as drawn); and what is wrong with
        them (a missing tree, a tree with problems: messages naming the robot and the tree)."""
        if len(s.fleet) < 2:
            return None, []

        out, errors = [], []
        for m in s.members():
            name, kind = s.tree_of(m.index), s.kind(m.index)
            if not name:
                out.append(graph if kind == s.robot else default_graph(s.layout(), kind))
                continue
            p = trees / f"{name}.json"
            if not TREE_NAME.match(name) or not p.is_file():
                errors.append(
                    {"node": None, "message": f"{m.name}'s tree {name!r} is not saved (Save it, or choose another)"}
                )
                continue
            own = {**json.loads(p.read_text()), AS_DRAWN: True}
            for e in validate(own, s.layout(), kind):
                errors.append({"node": None, "message": f"{m.name}'s tree {name!r}: {e['message']}"})
            out.append(own)
        return out, errors

    @app.post("/api/runs", status_code=201)
    def post_run(req: RunRequest) -> dict:
        graph, settings = _graph(req.graph), req.settings.settings()
        errors = validate(graph, settings.layout(), settings.robot)
        try:
            graphs, more = member_graphs(graph, settings)
        except ValueError as e:  # the fleet does not fit this warehouse
            raise HTTPException(409, detail=str(e)) from e
        if errors or more:
            raise HTTPException(422, detail={"errors": errors + more})
        try:
            run = manager.start(graph, settings, graphs)
        except ValueError as e:  # the Gazebo simulation is not set up
            raise HTTPException(409, detail=str(e)) from e
        except RuntimeError as e:
            raise HTTPException(429, detail=str(e)) from e
        return run.info()

    @app.get("/api/runs")
    def list_runs() -> list[dict]:
        return [r.info() for r in sorted(manager.runs.values(), key=lambda r: -r.created)]

    def _run(run_id: str):
        run = manager.get(run_id)
        if run is None:
            raise HTTPException(404, detail=f"no run {run_id}")
        return run

    @app.get("/api/runs/{run_id}")
    def get_run(run_id: str) -> dict:
        return _run(run_id).info()

    @app.post("/api/runs/{run_id}/stop")
    def stop_run(run_id: str) -> dict:
        run = _run(run_id)
        run.stop()
        return run.info()

    @app.websocket("/api/runs/{run_id}/stream")
    async def stream_run(ws: WebSocket, run_id: str, start: int = 0) -> None:
        run = manager.get(run_id)
        await ws.accept()
        if run is None:
            await ws.send_json([{"kind": "end", "status": "error", "summary": None, "error": f"no run {run_id}"}])
            await ws.close()
            return
        try:
            async for batch in run.follow(start):
                await ws.send_json(batch)
            await ws.close()
        except WebSocketDisconnect:
            pass

    # ---- saved trees ------------------------------------------------------------------------------
    def _tree_path(name: str) -> Path:
        if not TREE_NAME.match(name):
            raise HTTPException(400, detail="tree names: letters, digits, '_', '-', '.', up to 64")
        return trees / f"{name}.json"

    @app.get("/api/trees")
    def list_trees() -> list[dict]:
        if not trees.is_dir():
            return []
        return [
            {"name": p.stem, "modified": p.stat().st_mtime}
            for p in sorted(trees.glob("*.json"), key=lambda p: -p.stat().st_mtime)
        ]

    @app.get("/api/trees/{name}")
    def get_tree(name: str) -> dict:
        p = _tree_path(name)
        if not p.is_file():
            raise HTTPException(404, detail=f"no tree {name}")
        return json.loads(p.read_text())

    @app.put("/api/trees/{name}")
    def put_tree(name: str, graph: Graph) -> dict:
        p = _tree_path(name)
        trees.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps(_graph(graph), indent=1))
        return {"name": name, "modified": p.stat().st_mtime}

    @app.delete("/api/trees/{name}", status_code=204)
    def delete_tree(name: str) -> None:
        p = _tree_path(name)
        if not p.is_file():
            raise HTTPException(404, detail=f"no tree {name}")
        p.unlink()

    # ---- the web page -------------------------------------------------------------------------------
    if (WEB_DIST / "index.html").is_file():
        app.mount("/assets", StaticFiles(directory=WEB_DIST / "assets"), name="assets")

        @app.get("/{path:path}", include_in_schema=False)
        def page(path: str) -> FileResponse:
            if path.startswith("api/"):
                raise HTTPException(404, detail=f"no API endpoint /{path}")
            f = (WEB_DIST / path).resolve()
            inside = f.is_relative_to(WEB_DIST.resolve())
            return FileResponse(f if path and inside and f.is_file() else WEB_DIST / "index.html")

    return app
