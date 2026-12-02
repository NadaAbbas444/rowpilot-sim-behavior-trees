"""Robot profiles: each drone the simulation can fly is a folder with a robot.yaml, not code.

A profile says what the scripts, the CLI and the editor need to know about a drone: its Gazebo model, its
sensors (where they are, what they see), its ArduPilot parameters, the onboard computer the localization
runs on, and the localization itself (OpenVINS, configured from the sensors, or a command of your own that
publishes odometry). The mission never sees any of it: it only talks to the Vehicle interface.

Profiles are found in the repository's robots/ folder and in every folder on ROWPILOT_ROBOTS (separated by
the system's path separator, ':' on Linux), each either a profile folder (with robot.yaml) or a folder of
them. docs/robots.md describes the format; robots/iris/robot.yaml is a complete example.

    python -m rowpilot.robots list                    the profiles found, and whether each can fly here
    python -m rowpilot.robots default                 the drone flown when none is named
    python -m rowpilot.robots env <name> [--gz DIR]   shell variables for scripts/run_ardupilot_sim.sh
    python -m rowpilot.robots install <gz_dir> [--require NAME]
                                                      generate every available profile's Gazebo files
"""

from __future__ import annotations

import argparse
import importlib
import json
import os
import re
import shlex
import shutil
import sys
from collections.abc import Callable
from dataclasses import dataclass, field, fields
from pathlib import Path
from typing import Any

import yaml

from .airframe import Vehicle
from .board import BOARDS
from .sensors import D435i, OV9281Stereo, PiCamera3, SensorRig, Stereo, rig_model_sdf

REPO = Path(__file__).resolve().parent.parent
ROBOTS_DIR = REPO / "robots"
ODOMETRY_TOPIC = "/rowpilot/vio/odometry"  # what the localization publishes (nav_msgs/Odometry, see vio_link)
NAME = re.compile(r"^[a-z][a-z0-9_]*$")
# The drone flown when none is named: the Lacewing where its CAD is (it is private), else the Iris (public)
DEFAULT_DRONES = ("lacewing", "iris")
RESERVED = {"agv"}  # the warehouse AGV is a robot of its own kind, not a drone profile

# Sensor types a profile can name; each takes its class's fields as keys (sensors.py documents them).
STEREO_TYPES: dict[str, type] = {
    "d435i": D435i,  # a stereo camera with its own depth output and IMU (any such camera, with its numbers)
    "stereo_pair": OV9281Stereo,  # two mono cameras, no depth output: depth by stereo matching
    "ov9281_stereo": OV9281Stereo,
}
SIDE_CAMERA_TYPES: dict[str, type] = {"picam3": PiCamera3}
SIMULATORS = ("gazebo", "isaac")


class ProfileError(ValueError):
    """A robot.yaml that cannot be used, with what is wrong and where."""


@dataclass(frozen=True)
class Localization:
    """openvins: rowpilot writes OpenVINS's configuration from the sensors and runs it (vio_bridge).
    command: a command of your own, run in the profile folder on the emulated onboard computer, that publishes
    the drone's pose on ROWPILOT_ODOMETRY_TOPIC (see docs/robots.md for what it gets in its environment)."""

    estimator: str = "openvins"  # "openvins" or "command"
    command: str = ""
    downsample: bool = False  # OpenVINS: track on the images halved (large images, small onboard computer)


@dataclass(frozen=True)
class Profile:
    name: str
    folder: Path
    title: str
    description: str = ""
    model: str = ""  # the Gazebo model with the sensors, also the sensor topic prefix (/<model>/...)
    home_z: float = 0.0  # body frame origin above the floor at rest (m)
    board: str = "pc"  # the onboard computer the localization runs on (rowpilot.board), or pc: unlimited
    simulators: tuple[str, ...] = ("gazebo",)
    params: tuple[str, ...] = ()  # ArduPilot parameter files, after copter.parm and gps_denied.parm
    imu: str = "flight_controller"  # the IMU the localization uses: flight_controller or camera
    imu_xyz: tuple[float, float, float] = (0.0, 0.0, 0.0)  # the flight controller's IMU on the body (m)
    rig: SensorRig | None = None  # None: the profile's vehicle hook gives it (built from private files)
    airframe: dict = field(default_factory=dict)  # uri, base_link, models, generate, sensor_mass, sensor_visual
    localization: Localization = field(default_factory=Localization)
    hooks: dict = field(default_factory=dict)  # install / vehicle / check: "module:function"
    private: bool = False  # its design is not public (the files come from elsewhere: see its description)
    camera_label: str = ""  # the stereo camera's name in the Gazebo window (default: from its type)

    # ---- what the scripts fly --------------------------------------------------------------------

    def vehicle(self, gz_dir: Path | None = None) -> Vehicle:
        if "vehicle" in self.hooks:
            return _hook(self.hooks["vehicle"])(gz_dir)
        return Vehicle(self.model, self.rig, self.home_z, "", self.imu_xyz, self.board)

    def imu_pose(self, gz_dir: Path | None = None) -> tuple[float, float, float, float, float, float] | None:
        """Where the IMU the localization uses is on the body (x y z roll pitch yaw, FLU), or None if it is not
        known yet (a private profile before its install hook ran). The flight controller's IMU comes from the
        vehicle, as the localization's own frame alignment takes it (a vehicle hook may place it at the
        airframe's centre of mass rather than at imu_xyz)."""
        if self.imu == "camera":
            if not isinstance(self.rig.stereo if self.rig else None, D435i):
                return None
            from .openvins_config import camera_imu_spec

            return camera_imu_spec(self.model, self.rig.stereo).pose
        try:
            xyz = self.vehicle(gz_dir).fc_imu_xyz
        except FileNotFoundError:
            return None
        return (*xyz, 0.0, 0.0, 0.0)

    def unavailable(self) -> str | None:
        """Why this profile cannot fly on this computer (its private files are missing), or None."""
        if "check" not in self.hooks:
            return None
        try:
            _hook(self.hooks["check"])()
        except FileNotFoundError as e:
            return str(e)
        return None

    def param_files(self, gz_dir: Path, ardupilot: Path | None = None) -> list[Path]:
        """The ArduPilot parameter files, in order. Entries are relative to the profile folder, or start with
        {gz} (the generated files) or {ardupilot} (the ArduPilot checkout)."""
        out = []
        for p in self.params:
            s = p.replace("{gz}", str(gz_dir)).replace("{ardupilot}", str(ardupilot or Path.home() / "ardupilot"))
            out.append(Path(s) if Path(s).is_absolute() else self.folder / s)
        return out

    def openvins_dir(self, gz_dir: Path) -> Path:
        return gz_dir / f"openvins_{self.name}"

    # ---- generating the Gazebo files ---------------------------------------------------------------

    def install(self, gz_dir: Path) -> None:
        """Write this drone's Gazebo models (and OpenVINS's configuration) into gz_dir."""
        if "install" in self.hooks:
            _hook(self.hooks["install"])(gz_dir)
            return
        models = gz_dir / "models"
        a = self.airframe
        if "models" in a:  # the drone's own Gazebo models (airframe, meshes), copied as they are
            src = self.folder / a["models"]
            for m in sorted(p for p in src.iterdir() if p.is_dir()):
                shutil.copytree(m, models / m.name, dirs_exist_ok=True)
        if "generate" in a:  # or generated by code
            _hook(a["generate"])(gz_dir)
        out = models / self.model
        out.mkdir(parents=True, exist_ok=True)
        note = f"{self.title}, from robots/{self.name}/robot.yaml."
        sdf = rig_model_sdf(
            self.model,
            a["uri"],
            a.get("base_link", "base_link"),
            self.rig,
            note,
            float(a.get("sensor_mass", 0.1)),
            bool(a.get("sensor_visual", True)),
        )
        (out / "model.sdf").write_text(sdf)
        (out / "model.config").write_text(
            f'<?xml version="1.0"?>\n<model>\n  <name>{self.model}</name>\n  <version>1.0</version>\n'
            f'  <sdf version="1.9">model.sdf</sdf>\n  <description>{_xml(self.description or note)}'
            "</description>\n</model>\n"
        )
        if self.localization.estimator == "openvins":
            from .openvins_config import camera_imu_spec, fc_imu_spec, write_openvins_config

            assert self.rig is not None
            if self.imu == "camera":
                if not isinstance(self.rig.stereo, D435i):
                    raise ProfileError(f"{self.name}: imu: camera needs a stereo camera with an IMU (type d435i)")
                imu = camera_imu_spec(self.model, self.rig.stereo)
            else:
                imu = fc_imu_spec(self.model, self.imu_xyz)
            write_openvins_config(
                self.openvins_dir(gz_dir), self.rig.stereo, imu, self.model, self.localization.downsample
            )

    # ---- the run script's view ---------------------------------------------------------------------

    def shell_env(self, gz_dir: Path, ardupilot: Path | None = None) -> dict[str, str]:
        """What scripts/run_ardupilot_sim.sh and ardupilot/install.sh read (eval'd as shell variables)."""
        rig = self.rig
        if rig is None:  # a private drone's: from what its install hook generated, once it has
            try:
                rig = self.vehicle(gz_dir).rig
            except FileNotFoundError:
                rig = None
        stereo: Stereo | None = rig.stereo if rig else None
        matched = stereo is not None and stereo.depth().kind == "stereo"
        d435 = isinstance(stereo, D435i)
        imu_pose = self.imu_pose(gz_dir)
        return {
            "MODEL": self.model,
            "IMU_POSE": " ".join(f"{v:g}" for v in imu_pose) if imu_pose else "",
            "HOME_Z": f"{self.home_z:g}",
            "FRAME_PARM": ",".join(str(p) for p in self.param_files(gz_dir, ardupilot)),
            "PROFILE_BOARD": self.board,
            "PROFILE_DIR": str(self.folder),
            "SIMULATORS": " ".join(self.simulators),
            "IMU_SOURCE": self.imu,
            "LOCALIZATION": self.localization.estimator,
            "LOCALIZATION_CMD": self.localization.command,
            "OV_CONFIG": str(self.openvins_dir(gz_dir) / "estimator_config.yaml"),
            "CAMS": " ".join(stereo.ir(s).name for s in ("left", "right")) if stereo else "",
            "STEREO_MATCHING": "1" if matched else "0",
            "CAMERA_LABEL": self.camera_label or ("D435i infrared" if d435 else "Stereo pair"),
            "DEPTH_LABEL": "D435i depth" if d435 else "Stereo-matched depth",
        }


def _xml(s: str) -> str:
    return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


def _hook(ref: str) -> Callable[..., Any]:
    mod, _, fn = ref.partition(":")
    if not fn:
        raise ProfileError(f"hook {ref!r}: write it as module:function")
    return getattr(importlib.import_module(mod), fn)


# ---- reading robot.yaml ------------------------------------------------------------------------------


def _tuples(v: Any) -> Any:
    return tuple(_tuples(x) for x in v) if isinstance(v, list) else v


def _build(kind: str, types: dict[str, type], spec: dict, where: str) -> Any:
    spec = dict(spec)
    t = spec.pop("type", None)
    if t not in types:
        raise ProfileError(f"{where}: {kind} type must be one of {', '.join(types)}, not {t!r}")
    cls = types[t]
    known = {f.name for f in fields(cls)}
    extra = set(spec) - known
    if extra:
        has, takes = ", ".join(sorted(extra)), ", ".join(sorted(known))
        raise ProfileError(f"{where}: {kind} ({t}) has no {has}; it takes {takes}")
    return cls(**{k: _tuples(v) for k, v in spec.items()})


def _tof_types() -> dict[str, type]:
    try:  # the multizone time-of-flight sensor, where sensors.py has it
        from .sensors import VL53L8
    except ImportError:
        return {}
    return {"vl53l8": VL53L8}


def _rig(spec: dict, where: str) -> SensorRig:
    if "stereo" not in spec:
        raise ProfileError(f"{where}: sensors needs a stereo camera (stereo:) for the localization and the lanes")
    stereo = _build("stereo", STEREO_TYPES, spec["stereo"], where)
    side = spec.get("side_camera")
    picam = _build("side_camera", SIDE_CAMERA_TYPES, side, where) if side else None
    kw: dict[str, Any] = {}
    if spec.get("tofs"):
        kw["tofs"] = tuple(_build("tof", _tof_types(), t, where) for t in spec["tofs"])
    return SensorRig(stereo=stereo, picam=picam, camera_imu=spec.get("imu", "flight_controller") == "camera", **kw)


def load(folder: Path) -> Profile:
    """The profile in folder/robot.yaml."""
    path = folder / "robot.yaml"
    try:
        data = yaml.safe_load(path.read_text()) or {}
    except yaml.YAMLError as e:
        raise ProfileError(f"{path}: {e}") from e
    where = str(path)
    name = data.get("name", folder.name)
    if not isinstance(name, str) or not NAME.match(name) or name in RESERVED:
        raise ProfileError(f"{where}: name {name!r} must be lower case letters, digits and _ (not agv)")
    for key in ("title", "model"):
        if not data.get(key):
            raise ProfileError(f"{where}: {key} is missing")
    known = {f.name for f in fields(Profile)} - {"folder", "rig", "localization", "hooks", "private"}
    known |= {"sensors", "localization", "hooks", "private", "imu"}
    extra = set(data) - known
    if extra:
        raise ProfileError(f"{where}: unknown keys {', '.join(sorted(extra))}")
    board = data.get("board", "pc")
    if board != "pc" and board not in BOARDS:
        raise ProfileError(f"{where}: board must be pc or one of {', '.join(BOARDS)}")
    sims = tuple(data.get("simulators", ["gazebo"]))
    if not set(sims) <= set(SIMULATORS):
        raise ProfileError(f"{where}: simulators can be {', '.join(SIMULATORS)}")
    hooks = dict(data.get("hooks") or {})
    if set(hooks) - {"install", "vehicle", "check"}:
        raise ProfileError(f"{where}: hooks are install, vehicle and check")
    sensors = data.get("sensors")
    rig = _rig(sensors, where) if sensors else None
    if rig is None and "vehicle" not in hooks:
        raise ProfileError(f"{where}: sensors is missing (or a vehicle hook that gives them)")
    airframe = dict(data.get("airframe") or {})
    if "install" not in hooks and "uri" not in airframe:
        raise ProfileError(f"{where}: airframe.uri is missing: the Gazebo model the sensors are fixed to")
    loc = data.get("localization", "openvins")
    loc = {"estimator": loc} if isinstance(loc, str) else dict(loc)
    if "command" in loc:
        loc.setdefault("estimator", "command")
    est = loc.get("estimator")
    if est not in ("openvins", "command") or (est == "command" and not loc.get("command")):
        raise ProfileError(f"{where}: localization is openvins, or command: <the command that runs yours>")
    imu = (sensors or {}).get("imu", data.get("imu", "flight_controller"))
    if imu not in ("flight_controller", "camera"):
        raise ProfileError(f"{where}: sensors.imu is flight_controller or camera")
    return Profile(
        name=name,
        folder=folder.resolve(),
        title=data["title"],
        description=" ".join(str(data.get("description", "")).split()),
        model=data["model"],
        home_z=float(data.get("home_z", 0.0)),
        board=board,
        simulators=sims,
        params=tuple(data.get("params") or ()),
        imu=imu,
        imu_xyz=tuple(float(v) for v in data.get("imu_xyz", (0.0, 0.0, 0.0))),
        rig=rig,
        airframe=airframe,
        localization=Localization(**loc),
        hooks=hooks,
        private=bool(data.get("private", False)),
        camera_label=str(data.get("camera_label", "")),
    )


def search_path() -> list[Path]:
    extra = [Path(p).expanduser() for p in os.environ.get("ROWPILOT_ROBOTS", "").split(os.pathsep) if p]
    return [ROBOTS_DIR, *extra]


def profiles() -> dict[str, Profile]:
    """Every profile found, by name (the repository's first, then ROWPILOT_ROBOTS's, in order)."""
    out: dict[str, Profile] = {}
    for root in search_path():
        folders = [root] if (root / "robot.yaml").is_file() else sorted(root.glob("*/robot.yaml"))
        for f in folders:
            p = load(f if f.is_dir() else f.parent)
            if p.name in out:
                raise ProfileError(f"two robots named {p.name}: {out[p.name].folder} and {p.folder}")
            out[p.name] = p
    return out


def profile(name: str) -> Profile:
    found = profiles()
    if name not in found:
        raise ProfileError(f"no robot {name!r}: there are {', '.join(found) or 'none'} (see docs/robots.md)")
    return found[name]


def by_model(model: str) -> Profile:
    """The profile whose Gazebo model this is, a fleet member's (<model>_<k>) included."""
    for p in profiles().values():
        if p.model == model or re.fullmatch(re.escape(p.model) + r"_\d+", model):
            return p
    raise ProfileError(f"no robot has the Gazebo model {model!r}")


def default_drone() -> str:
    """The drone flown when none is named: the first of DEFAULT_DRONES that can fly on this computer."""
    found = profiles()
    for name in DEFAULT_DRONES:
        if name in found and not found[name].unavailable():
            return name
    return DEFAULT_DRONES[-1]


def default_model() -> str:
    """The default drone's Gazebo model (its sensor topics' prefix), for the tools' --model."""
    return profile(default_drone()).model


def names() -> list[str]:
    return list(profiles())


def describe() -> list[dict]:
    """The profiles for the editor: name, title, description, the simulators, why one cannot fly here, and
    whether it is the drone flown when none is named."""
    default = default_drone()
    return [
        {
            "name": p.name,
            "title": p.title,
            "description": p.description,
            "simulators": list(p.simulators),
            "private": p.private,
            "unavailable": p.unavailable(),
            "default": p.name == default,
        }
        for p in profiles().values()
    ]


def install(gz_dir: Path, require: str | list[str] | None = None) -> list[str]:
    """Generate every available profile's Gazebo files; one that cannot be (its private files are missing) is
    skipped, unless it is required. Returns the names installed."""
    required = [require] if isinstance(require, str) else list(require or [])
    done = []
    for p in profiles().values():
        why = p.unavailable()
        if why:
            if p.name in required:
                raise FileNotFoundError(why)
            print(f"{p.name} skipped: {why}")
            continue
        p.install(gz_dir)
        done.append(p.name)
    for r in required:
        if r not in done:
            profile(r)  # says there is no such robot
    return done


# ---- fleets: several of them in one simulation ----------------------------------------------------


def _find_model(name: str, roots: list[Path]) -> Path:
    for r in roots:
        if (r / name / "model.sdf").is_file():
            return r / name
    raise FileNotFoundError(f"Gazebo model {name} not found in {', '.join(str(r) for r in roots)}")


def _copy_model(src: Path, dst: Path, subs: list[tuple[str, str]]) -> None:
    """A model folder copied to dst (meshes and all), with text substitutions in its model.sdf/model.config."""
    shutil.copytree(src, dst, dirs_exist_ok=True)
    for f in ("model.sdf", "model.config"):
        if (dst / f).is_file():
            text = (dst / f).read_text()
            for a, b in subs:
                text = text.replace(a, b)
            (dst / f).write_text(text)


AGV = "agv"  # a fleet member that is the warehouse AGV (a robot of its own kind, not a profile)
AGV_MODEL = "rp_agv"


def _install_agv_member(gz_dir: Path, member) -> str:
    """An AGV of a fleet: the AGV's model (ardupilot/install.sh writes it) as rp_agv_<k>, its topics
    /rp_agv_<k>/... (its motors: /model/rp_agv_<k>/cmd_vel), and OpenVINS's configuration on them."""
    model = member.model(AGV_MODEL)
    if model == AGV_MODEL:
        return model
    models = gz_dir / "models"
    _copy_model(
        models / AGV_MODEL,
        models / model,
        [
            (f'<model name="{AGV_MODEL}">', f'<model name="{model}">'),
            (f"/{AGV_MODEL}/", f"/{model}/"),
            (f"<name>{AGV_MODEL}</name>", f"<name>{model}</name>"),
        ],
    )
    ov, dst = gz_dir / "openvins_agv", gz_dir / f"openvins_agv{member.suffix}"
    if ov.is_dir():
        shutil.copytree(ov, dst, dirs_exist_ok=True)
        for f in dst.glob("*.yaml"):
            f.write_text(f.read_text().replace(f"/{AGV_MODEL}/", f"/{model}/"))
    return model


def install_member(gz_dir: Path, member, model_roots: list[Path] | None = None) -> str:
    """One fleet member's Gazebo files (rowpilot.fleet), from its profile's, already installed in gz_dir: the
    model with its sensors as <model>_<k> (its topics /<model>_<k>/...), its airframe as <airframe>_<k> talking
    to its own ArduPilot SITL instance (fdm port 9002 + 10k), and OpenVINS's configuration on its own topics.
    Returns the member's model name. A fleet of one needs nothing: the profile's files are the member's.
    An AGV (robot "agv"): its own model and OpenVINS configuration, no ArduPilot."""
    if member.robot == AGV:
        return _install_agv_member(gz_dir, member)
    p = profile(member.robot)
    base, model = p.model, member.model(p.model)
    if model == base:
        return model
    models = gz_dir / "models"
    roots = [models, *(model_roots or [])]
    sensor_sdf = (models / base / "model.sdf").read_text()
    m = re.search(r"<include[^>]*>\s*<uri>model://([^<]+)</uri>", sensor_sdf)
    if not m:
        raise ProfileError(f"{base}: cannot find the airframe it includes")
    airframe = m.group(1)
    frame = f"{airframe}{member.suffix}"
    _copy_model(
        _find_model(airframe, roots),
        models / frame,
        [
            (f'<model name="{airframe}">', f'<model name="{frame}">'),
            ("<fdm_port_in>9002</fdm_port_in>", f"<fdm_port_in>{member.fdm_port}</fdm_port_in>"),
            (f"<topic>/{airframe}/", f"<topic>/{frame}/"),
            (f"<name>{airframe}</name>", f"<name>{frame}</name>"),
        ],
    )
    _copy_model(
        models / base,
        models / model,
        [
            (f'<model name="{base}">', f'<model name="{model}">'),
            (f"<uri>model://{airframe}</uri>", f"<uri>model://{frame}</uri>"),
            (f"/{base}/", f"/{model}/"),
            (f"<name>{base}</name>", f"<name>{model}</name>"),
        ],
    )
    ov = p.openvins_dir(gz_dir)
    if ov.is_dir():
        dst = ov.with_name(ov.name + member.suffix)
        shutil.copytree(ov, dst, dirs_exist_ok=True)
        for f in dst.glob("*.yaml"):
            f.write_text(f.read_text().replace(f"/{base}/", f"/{model}/"))
    return model


def member_env(member, gz_dir: Path, ardupilot: Path | None = None) -> dict[str, str]:
    """What the run script needs about one fleet member: its profile's, with the member's own names, ports and
    topics. KIND: drone, or agv (no ArduPilot: no MAVLINK_URL)."""
    common = {
        "NAME": member.name,
        "INDEX": str(member.index),
        "ODOMETRY_TOPIC": member.odometry_topic,
        "HOME_X": f"{member.home[0]:g}",
        "HOME_Y": f"{member.home[1]:g}",
        "LANES": ",".join(str(i) for i in member.lanes),
    }
    if member.robot == AGV:
        return {
            **common,
            "KIND": "agv",
            "MODEL": member.model(AGV_MODEL),
            "OV_CONFIG": str(gz_dir / f"openvins_agv{member.suffix}" / "estimator_config.yaml"),
            "IMU_SOURCE": "camera",
            "LOCALIZATION": "openvins",
            "CAMS": "infra1 infra2",
            "STEREO_MATCHING": "0",
            "PROFILE_BOARD": "pc",
            "FRAME_PARM": "",
            "MAVLINK_URL": "",
            "FC_IMU_URL": "",
            "HOME_Z": "0",
            "HOME_YAW": "0",
            "CAMERA_LABEL": "D435i infrared",
            "DEPTH_LABEL": "D435i depth",
        }
    p = profile(member.robot)
    env = p.shell_env(gz_dir, ardupilot)
    ov = p.openvins_dir(gz_dir)
    env.update(
        KIND="drone",
        MODEL=member.model(p.model),
        OV_CONFIG=str(ov.with_name(ov.name + member.suffix) / "estimator_config.yaml"),
        MAVLINK_URL=member.mavlink_url,
        FC_IMU_URL=member.fc_imu_url,
    )
    return {**common, **env}


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("list")
    sub.add_parser("default")
    e = sub.add_parser("env")
    e.add_argument("name")
    e.add_argument("--gz", type=Path, default=REPO / "build" / "gz")
    e.add_argument("--ardupilot", type=Path)
    i = sub.add_parser("install")
    i.add_argument("gz_dir", type=Path)
    i.add_argument("--require", action="append", default=[], help="fail unless this robot can be installed")
    fl = sub.add_parser("fleet", help="install a fleet's members (after install) and print each one's variables")
    fl.add_argument("gz_dir", type=Path)
    fl.add_argument("robots", nargs="+", help='one profile (or "agv") per member')
    fl.add_argument("--lanes", type=int, default=6)
    fl.add_argument("--ardupilot", type=Path)
    fl.add_argument("--model-path", default="", help="more Gazebo model folders (':'-separated), for airframes")
    fl.add_argument("--no-install", action="store_true", help="only print the variables")
    fl.add_argument("--scenario", type=Path, help="a scenario file: its robots' spots and lanes (rowpilot.scenario)")
    a = ap.parse_args(argv)
    try:
        if a.cmd == "list":
            for d in describe():
                state = f"  (not here: {d['unavailable']})" if d["unavailable"] else ""
                print(f"{d['name']:<12} {d['title']}{state}")
        elif a.cmd == "default":
            print(default_drone())
        elif a.cmd == "env":
            for k, v in profile(a.name).shell_env(a.gz, a.ardupilot).items():
                print(f"{k}={shlex.quote(v)}")
        elif a.cmd == "fleet":
            from .fleet import members
            from .layout import WarehouseLayout

            roots = [Path(p) for p in a.model_path.split(":") if p]
            if a.scenario:
                from .scenario import load as load_scenario

                team = load_scenario(a.scenario).members()
            else:
                team = members(WarehouseLayout(n_lanes=a.lanes), a.robots)
            for m in team:
                if not a.no_install:
                    install_member(a.gz_dir, m, roots)
                env = member_env(m, a.gz_dir, a.ardupilot)
                print(" ".join(f"{k}={shlex.quote(v)}" for k, v in env.items()))
        else:
            print(json.dumps({"installed": install(a.gz_dir, a.require)}))
    except (ProfileError, FileNotFoundError, ValueError) as err:
        print(f"rowpilot.robots: {err}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
