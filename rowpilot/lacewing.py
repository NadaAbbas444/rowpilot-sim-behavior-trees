"""The Lacewing drone, from its CAD on this machine. The design is not public.

The Lacewing was designed by Mohamed Keshk (mohamed.t.keshk@gmail.com); its SolidWorks model (an
sw_urdf_exporter folder: urdf/<name>.urdf, meshes/*.STL) is not part of this repository. To fly the
Lacewing in the simulation, ask its designer for the CAD, then put the folder at private/lacewing/
(ignored by git) or point LACEWING_CAD at it. Nothing taken from it is written into the code: this
module reads it when the Gazebo files are generated (ardupilot/install.sh), into the build folder:

    <gz>/models/lacewing/      the airframe (quad_sdf) and its simplified meshes
    <gz>/models/rp_lacewing/   with the drone's sensors
    <gz>/models/lacewing/airframe.json   what the scripts need (sensor rig, rest height)

    python -m rowpilot.lacewing <gz_dir> [--cad DIR] [--require]

From the CAD: the rotor positions and spin directions (the props' names say CW/CCW), the meshes as
they are (the body exactly as designed) with the CAD's colours, and the mass distribution of the parts
it has. The CAD's axes are turned to rowpilot's body frame (FLU): its front is the side of the props
named Front. Not in the CAD, and estimated here:
  - mass: 1 kg all up (as weighed). The parts the CAD has stay where it puts them; the rest (battery,
    electronics) is assumed centred between the rotors, at the CAD's height. The inertia is the CAD's,
    scaled to 1 kg;
  - thrust: MAX_THRUST_N per motor, for the CAD's motors and props (estimate; measure on a thrust stand);
  - sensors: the Lacewing's own, placed from sensors.json beside the CAD (private): two Arducam OV9281
    global-shutter mono cameras at its two lens openings on the front face, 30 deg down (resolution, field
    of view and frame rate from the OV9281's spec: sensors.OV9281Stereo). OpenVINS localizes on them with
    the flight controller's IMU (no camera IMU), and depth for the lanes is computed from the pair
    (rowpilot.stereo_depth): the cameras give none. Looking down: a Holybro PMW3901 optical-flow sensor,
    which measures flow only, and a Waveshare TOF Laser Range Sensor Mini (rangefinder) beside it, fused by
    ArduPilot's EKF3 with OpenVINS. At the front corners: two ST VL53L8 multizone time-of-flight sensors, aimed
    as the design has their boards (tof_poses); their points join the stereo depth for the lanes and feed the
    mission's near-range obstacle check.
    The localization runs on a Radxa Cubie A7Z (emulated: rowpilot.board).
"""

from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import xml.etree.ElementTree as ET
from dataclasses import asdict, replace
from pathlib import Path

import numpy as np

from .airframe import Quad, Rotor, Vehicle, quad_sdf
from .cad_import import read_stl
from .openvins_config import fc_imu_spec, write_openvins_config
from .sensors import VL53L8, OV9281Stereo, SensorRig, _rot, rig_model_sdf

DESIGNER = "Mohamed Keshk (mohamed.t.keshk@gmail.com)"
MASS_KG = 1.0  # all up, as weighed
MAX_THRUST_N = 10.0  # per motor, for the CAD's motors and props (estimate)
# Landing feet under the rotors, simulated: the Lacewing V1 design has none, and resting on its belly its
# cameras are too close to the floor for OpenVINS to start before take-off. sensors.json's
# "feet_m" overrides it (0 for none).
FEET_M = 0.04
REPO = Path(__file__).resolve().parent.parent
MODEL, SENSOR_MODEL = "lacewing", "rp_lacewing"
# The CAD's front is -y and its left +x; rowpilot's body frame is x forward, y left: a quarter turn.
CAD_TO_BODY = (0.0, 0.0, math.pi / 2)
# sw_urdf_exporter prop link -> the model's mesh file
PROP_MESHES = {
    "Front_Right": "prop_front_right.stl",
    "Back_Left": "prop_back_left.stl",
    "Front_Left": "prop_front_left.stl",
    "Back_Right": "prop_back_right.stl",
}
MESHES = {"base_link.STL": "body.stl"} | {f"{link}.STL": mesh for link, mesh in PROP_MESHES.items()}
# The ArduPilot quad layouts the props can spin in: FRAME_TYPE -> (name, prop link -> (motor output,
# counter-clockwise from above)). Quad X: the front-right prop counter-clockwise; X reversed ("props out",
# BetaFlightXReversed): every prop the other way, motors in Betaflight's order.
LAYOUTS = {
    1: (
        "quad X",
        {"Front_Right": (0, True), "Back_Left": (1, True), "Front_Left": (2, False), "Back_Right": (3, False)},
    ),
    18: (
        "quad X reversed (props out)",
        {"Back_Right": (0, True), "Front_Right": (1, False), "Back_Left": (2, False), "Front_Left": (3, True)},
    ),
}


class CadMissing(FileNotFoundError):
    def __init__(self, where: str):
        super().__init__(
            f"The Lacewing's CAD is not here ({where}). Its design is not public: ask its designer, {DESIGNER}, "
            "then put the sw_urdf_exporter folder at private/lacewing/ or set LACEWING_CAD."
        )


def find_cad(cad: Path | None = None) -> Path:
    """The CAD folder: cad, else $LACEWING_CAD, else private/lacewing/. Raises CadMissing."""
    folder = cad or Path(os.environ.get("LACEWING_CAD") or REPO / "private" / "lacewing")
    if not (folder / "meshes" / "base_link.STL").is_file() or not list((folder / "urdf").glob("*.urdf")):
        raise CadMissing(str(folder))
    return folder


# ---- reading the CAD -----------------------------------------------------------------------------


def _floats(text: str | None, n: int = 3) -> np.ndarray:
    return np.array([float(x) for x in (text or "0 " * n).split()][:n])


def read_urdf(urdf: Path) -> dict:
    """The sw_urdf_exporter URDF: per link its inertial (xyz, mass, inertia matrix) and colour, per joint
    its child link and origin (xyz, rpy)."""
    root = ET.parse(urdf).getroot()
    links, joints = {}, {}
    for link in root.findall("link"):
        inertial = link.find("inertial")
        i = inertial.find("inertia").attrib
        rgba = link.find("visual/material/color")
        links[link.get("name")] = {
            "com": _floats(inertial.find("origin").get("xyz")),
            "mass": float(inertial.find("mass").get("value")),
            "inertia": np.array(
                [
                    [float(i["ixx"]), float(i["ixy"]), float(i["ixz"])],
                    [float(i["ixy"]), float(i["iyy"]), float(i["iyz"])],
                    [float(i["ixz"]), float(i["iyz"]), float(i["izz"])],
                ]
            ),
            "rgba": tuple(float(c) for c in _floats(rgba.get("rgba"), 4)) if rgba is not None else None,
        }
    for joint in root.findall("joint"):
        origin = joint.find("origin")
        joints[joint.find("child").get("link")] = {
            "xyz": _floats(origin.get("xyz")),
            "rpy": _floats(origin.get("rpy")),
        }
    return {"links": links, "joints": joints}


def prop_spins(cad: Path) -> dict[str, bool]:
    """Counter-clockwise or not, per prop link, from the prop part's name in the exporter's CSV, which says CW or
    CCW (e.g. "HQProp_5inch_CCW-1", "Gemfan Hurricane 51466 CW-2")."""
    import csv
    import re

    spins = {}
    for csv_file in (cad / "urdf").glob("*.csv"):
        for row in csv.DictReader(csv_file.open()):
            if row.get("Link Name") not in PROP_MESHES:
                continue
            for v in row.values():
                m = re.search(r"(?<![A-Z])(CCW|CW)(?![A-Z])", (v or "").upper())
                if m:
                    spins[row["Link Name"]] = m.group(1) == "CCW"
                    break
    return spins


def frame_layout(spins: dict[str, bool]) -> tuple[int, str, dict[str, tuple[int, bool]]]:
    """The ArduPilot layout (FRAME_TYPE, name, link -> (motor output, CCW)) the props' spins fit. Without the
    spins in the CAD: quad X. Raises ValueError if they fit none."""
    if set(spins) < set(PROP_MESHES):
        print("Lacewing: the CAD does not say which way every prop spins: taken as quad X", flush=True)
        return 1, *LAYOUTS[1]
    for frame_type, (name, motors) in LAYOUTS.items():
        if all(spins[link] == ccw for link, (_, ccw) in motors.items()):
            return frame_type, name, motors
    odd = ", ".join(f"{link} {'CCW' if spins[link] else 'CW'}" for link in PROP_MESHES)
    raise ValueError(f"the props spin in no ArduPilot quad layout (quad X, or all reversed): {odd}")


def _rpy(R: np.ndarray) -> tuple[float, float, float]:
    """roll, pitch, yaw of a rotation (sensors._rot's convention)."""
    pitch = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    return (float(math.atan2(R[2, 1], R[2, 2])), pitch, float(math.atan2(R[1, 0], R[0, 0])))


_YZ = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0]])


def body_inertial(link: dict) -> tuple[np.ndarray, np.ndarray, bool]:
    """The body link's centre of mass and inertia in the URDF's (Z-up) frame. sw_urdf_exporter writes them in
    the SolidWorks part's own axes; for a part drawn Y-up they come out with y and z swapped, while the meshes
    and joints are Z-up. A flat body turns most easily about its long axes and least about the vertical, so
    if the vertical moment is not the largest, swap y and z back. Returns (com, inertia, swapped)."""
    com, inertia = link["com"], link["inertia"]
    if inertia[2, 2] < max(inertia[0, 0], inertia[1, 1]):
        return _YZ @ com, _YZ @ inertia @ _YZ.T, True
    return com, inertia, False


def principal_moments(inertia: np.ndarray, rotors: list[Rotor]) -> np.ndarray:
    """The body's (roll, pitch, yaw) moments, put on the right axes. sw_urdf_exporter writes the inertia in the
    part's own axes, which do not always match the URDF's (the vertical moment can land on y, the roll and
    pitch moments on each other's axes). The physics settles it: a flat quad turns hardest about the vertical,
    and easier about the axis its rotors spread further along (that axis has the smaller moment)."""
    small, mid, big = sorted(float(i) for i in inertia)
    spread = np.max(np.abs([r.xyz[:2] for r in rotors]), axis=0)
    roll, pitch = (small, mid) if spread[0] >= spread[1] else (mid, small)
    out = np.array([roll, pitch, big])
    if not np.allclose(out, inertia):
        print("Lacewing: the CAD's moments of inertia put on the axes the rotor layout calls for", flush=True)
    return out


def airframe(cad: Path, body_box: tuple[np.ndarray, np.ndarray], mass: float = MASS_KG) -> Quad:
    """The Lacewing's Quad from the URDF; body_box: the body mesh's (min, max) corners in the body frame."""
    urdf = read_urdf(next((cad / "urdf").glob("*.urdf")))
    R = _rot(*CAD_TO_BODY)
    _, _, motors = frame_layout(prop_spins(cad))
    rotors, prop_mass = [], []
    for link, (channel, ccw) in motors.items():
        j = urdf["joints"][link]
        mesh = PROP_MESHES[link]
        rotors.append(Rotor(f"rotor_{channel}", tuple(R @ j["xyz"]), _rpy(R @ _rot(*j["rpy"])), mesh, channel, ccw))
        prop_mass.append(urdf["links"][link]["mass"])
    body = urdf["links"]["base_link"]
    body_com, body_inertia, swapped = body_inertial(body)
    if swapped:
        print("Lacewing: the CAD's body inertia is in Y-up axes (sw_urdf_exporter); taken as Z-up", flush=True)
    pm = float(np.mean(prop_mass))
    body_mass = mass - len(rotors) * pm
    com_cad = R @ body_com
    centre = np.array([*np.mean([r.xyz for r in rotors], axis=0)[:2], com_cad[2]])
    com = (body["mass"] * com_cad + (body_mass - body["mass"]) * centre) / body_mass
    inertia = principal_moments(np.diag(R @ body_inertia @ R.T) * (body_mass / body["mass"]), rotors)
    lo, hi = body_box
    return Quad(
        mass=body_mass,
        com=tuple(float(c) for c in com),
        inertia=tuple(float(i) for i in inertia),
        size=tuple(float(v) for v in hi - lo),
        max_thrust_n=MAX_THRUST_N,
        rotors=tuple(sorted(rotors, key=lambda r: r.channel)),
        prop_mass=pm,
        body_mesh_rpy=CAD_TO_BODY,
        body_rgb=body["rgba"][:3] if body["rgba"] else (0.8, 0.4, 0.3),
        prop_rgba=urdf["links"]["Front_Right"]["rgba"] or (0.15, 0.15, 0.15, 1.0),
    )


# glTF (SolidWorks: Y up) -> rowpilot's body frame: the CAD's front is the glTF's +z, its left +x
GLTF_TO_BODY = np.array([[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
# glTF part names (SolidWorks component names, as the designer named them) of the sensors
GLTF_PARTS = {"camera": "ov9281", "flow": "pmw3901", "rangefinder": "tof_laser_range_sensor", "tof": "vl53l8"}


def _quat_R(q) -> np.ndarray:
    x, y, z, w = q
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )


def gltf_parts(gltf: Path) -> dict[str, tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]]:
    """Every named part of a SolidWorks glTF export: name -> (R, t, bbox min, bbox max), the part's pose in the
    glTF frame and its mesh's bounding box in its own frame (from the accessors' min/max, so the Draco-
    compressed meshes need no decoding)."""
    g = json.loads(gltf.read_text())
    nodes, parts = g["nodes"], {}

    def walk(i: int, R: np.ndarray, t: np.ndarray) -> None:
        n = nodes[i]
        if "matrix" in n:
            M = np.array(n["matrix"]).reshape(4, 4).T
            Rl, tl = M[:3, :3], M[:3, 3]
        else:
            Rl = _quat_R(n.get("rotation", (0, 0, 0, 1))) @ np.diag(n.get("scale", (1, 1, 1)))
            tl = np.array(n.get("translation", (0, 0, 0)), float)
        Rw, tw = R @ Rl, R @ tl + t
        if "mesh" in n:
            acc = [g["accessors"][p["attributes"]["POSITION"]] for p in g["meshes"][n["mesh"]]["primitives"]]
            lo = np.min([a["min"] for a in acc], axis=0)
            hi = np.max([a["max"] for a in acc], axis=0)
            parts[n.get("name", f"node{i}")] = (Rw, tw, lo, hi)
        for c in n.get("children", []):
            walk(c, Rw, tw)

    for root in g["scenes"][g.get("scene", 0)]["nodes"]:
        walk(root, np.eye(3), np.zeros(3))
    return parts


def gltf_sensors(cad: Path) -> dict:
    """Where the Lacewing's sensors are, from the design's glTF export beside the URDF (<cad>/gltf/*.gltf):
    the two OV9281s (the lens fronts' centre, baseline, and their tilt below horizontal), the optical-flow
    sensor and the rangefinder (the centres of their parts), in the body frame. A camera looks along its
    part's lopsided axis (the lens stands out on one side of the board). Empty without a glTF."""
    files = sorted((cad / "gltf").glob("*.gltf")) if (cad / "gltf").is_dir() else []
    if not files:
        return {}
    parts = gltf_parts(files[0])

    def find(key: str) -> list:
        return [v for name, v in sorted(parts.items()) if GLTF_PARTS[key] in name.lower()]

    out: dict = {}
    cams = find("camera")
    if len(cams) == 2:
        lenses, axes = [], []
        for R, t, lo, hi in cams:
            k = int(np.argmax(np.abs(lo + hi)))  # the lens axis: the part reaches much further one way
            sign = np.sign((lo + hi)[k])
            front = (lo + hi) / 2
            front[k] = hi[k] if sign > 0 else lo[k]
            axis = np.zeros(3)
            axis[k] = sign
            lenses.append(GLTF_TO_BODY @ (R @ front + t))
            axes.append(GLTF_TO_BODY @ (R @ axis))
        (a, b), d = lenses, np.mean(axes, axis=0)
        mid = (a + b) / 2
        out["stereo"] = {
            "x": float(mid[0]),
            "z": float(mid[2]),
            "baseline": float(np.linalg.norm(a - b)),
            "tilt_deg": float(np.degrees(np.arctan2(-d[2], np.hypot(d[0], d[1])))),
            "y_offset": float(mid[1]),
        }
    for key in ("flow", "rangefinder"):
        found = find(key)
        if found:
            R, t, lo, hi = found[0]
            c = GLTF_TO_BODY @ (R @ ((lo + hi) / 2) + t)
            out[key] = {"x": float(c[0]), "y": float(c[1]), "z": float(c[2])}
    tofs = tof_poses(
        [v for name, v in sorted(parts.items()) if GLTF_PARTS["tof"] in name.lower() and "mount" not in name.lower()],
        [v for name, v in sorted(parts.items()) if GLTF_PARTS["tof"] in name.lower() and "mount" in name.lower()],
    )
    if tofs:
        out["tofs"] = tofs
    return out


def tof_poses(boards: list, mounts: list) -> list[dict]:
    """The VL53L8 multizone time-of-flight sensors, as the design has them: each looks out of its board's
    face (the board's thinnest axis), on the side away from its mount, from the middle of that face. As
    {name, x, y, z, roll, pitch, yaw} in the body frame (FLU), the sensor's axis along +x of that pose;
    named tof_left / tof_right by the side of the drone they are on."""
    out = []
    for R, t, lo, hi in boards:
        Rb = GLTF_TO_BODY @ R
        c = GLTF_TO_BODY @ (R @ ((lo + hi) / 2) + t)
        k = int(np.argmin(hi - lo))  # the board's normal
        n = Rb[:, k] / np.linalg.norm(Rb[:, k])
        if mounts:  # the face away from the nearest mount
            m = min(
                (GLTF_TO_BODY @ (Rm @ ((ml + mh) / 2) + tm) for Rm, tm, ml, mh in mounts),
                key=lambda p: float(np.linalg.norm(p - c)),
            )
            n = n if float(n @ (c - m)) >= 0 else -n
        face = c + n * float(hi[k] - lo[k]) / 2
        a = Rb[:, (k + 1) % 3]
        a = a - (a @ n) * n
        a /= np.linalg.norm(a)
        S = np.column_stack([n, a, np.cross(n, a)])  # the sensor's frame: x along its axis
        pitch = math.asin(max(-1.0, min(1.0, -S[2, 0])))
        out.append({
            "name": "tof_left" if c[1] > 0 else "tof_right",
            "x": float(face[0]), "y": float(face[1]), "z": float(face[2]),
            "roll": math.atan2(S[2, 1], S[2, 2]), "pitch": pitch, "yaw": math.atan2(S[1, 0], S[0, 0]),
        })  # fmt: skip
    return sorted(out, key=lambda d: d["name"])


def sensor_file(cad: Path) -> dict:
    """Where the Lacewing's sensors are: from its glTF export (gltf_sensors), with <cad>/sensors.json, if there
    is one, overriding it (measured by hand, or from its designer); both private like the CAD. Empty if there
    is neither."""
    out = gltf_sensors(cad)
    f = cad / "sensors.json"
    if f.is_file():
        out.update(json.loads(f.read_text()))
    return out


def sensor_rig(cad: Path, body_box: tuple[np.ndarray, np.ndarray]) -> SensorRig:
    """The Lacewing's two OV9281s where its design puts them (sensor_file: the pair's centre, baseline and
    tilt); no side camera, no camera IMU. The cameras are part of the body mesh, so nothing is drawn for
    them. Their resolution, field of view and frame rate are the OV9281's (OV9281Stereo). Without the
    positions: at the front of the body on the centre line, halfway up, 30 deg down (a guess, said so)."""
    st = sensor_file(cad).get("stereo")
    if st:
        if abs(st.get("y_offset", 0.0)) > 0.002:
            print(f"Lacewing: the cameras are {st['y_offset'] * 1000:.0f} mm off the centre line: taken as centred")
        cam = OV9281Stereo(mount_x=st["x"], mount_z=st["z"], tilt_deg=st["tilt_deg"], baseline=st["baseline"])
    else:
        print("Lacewing: no glTF or sensors.json beside the CAD: guessing where the stereo camera is", flush=True)
        lo, hi = body_box
        cam = OV9281Stereo(mount_x=float(hi[0]) - 0.0125, mount_z=float((lo[2] + hi[2]) / 2), tilt_deg=30.0)
    tofs = tuple(
        VL53L8(t["name"], (t["x"], t["y"], t["z"], t.get("roll", 0.0), t.get("pitch", 0.0), t.get("yaw", 0.0)))
        for t in sensor_file(cad).get("tofs", [])
    )
    return SensorRig(stereo=cam, picam=None, camera_imu=False, tofs=tofs)


def sensors_parm(cad: Path, feet: float = 0.0) -> str:
    """ArduPilot parameters taken from the CAD: the motor layout its props spin in (FRAME_TYPE) and where the
    optical-flow sensor and the downward rangefinder sit (body FRD). Written into the build folder, not the
    repository (lacewing.parm has the rest), and loaded after lacewing.parm."""
    frame_type, name, _ = frame_layout(prop_spins(cad))
    lines = ["# generated by rowpilot.lacewing from the Lacewing's CAD (private)", f"FRAME_TYPE {frame_type}  # {name}"]
    pos = sensor_file(cad)
    flow, rng = pos.get("flow"), pos.get("rangefinder") or pos.get("flow")
    if not flow:
        lines.append("# no sensor positions beside the CAD: optical flow and rangefinder at the centre of the body")
    for names, p in ((("FLOW_POS", "SIM_FLOW_POS"), flow), (("RNGFND1_POS",), rng)):
        if p:
            frd = (p["x"], -p["y"], -p["z"])  # FLU -> FRD
            lines += [f"{n}_{a} {v:.4f}" for n in names for a, v in zip("XYZ", frd, strict=True)]
    if rng:  # what the rangefinder reads when landed: its height above the body's bottom, plus the feet
        lines.append(f"RNGFND1_GNDCLEAR {max(1, round(100 * (rng['z'] + feet)))}")
    return "\n".join(lines) + "\n"


# ---- generating the Gazebo files -------------------------------------------------------------------


def _model_config(folder: Path, name: str, description: str) -> None:
    (folder / "model.config").write_text(
        f'<?xml version="1.0"?>\n<model>\n  <name>{name}</name>\n  <version>1.0</version>\n'
        f'  <sdf version="1.9">model.sdf</sdf>\n  <description>{description}</description>\n</model>\n'
    )


def install(gz_dir: Path, cad: Path | None = None) -> Path:
    """Generate the Lacewing's Gazebo models from its CAD into gz_dir/models; returns airframe.json.
    The meshes are the CAD's as they are (the body exactly as designed), copied once and kept until it changes."""
    cad = find_cad(cad)
    models = gz_dir / "models"
    folder, meshes = models / MODEL, models / MODEL / "meshes"
    sources = [cad / "meshes" / src for src in MESHES] + list((cad / "urdf").glob("*"))
    newest = max(f.stat().st_mtime for f in sources)
    if not all((meshes / dst).is_file() and (meshes / dst).stat().st_mtime > newest for dst in MESHES.values()):
        meshes.mkdir(parents=True, exist_ok=True)
        for src, dst in MESHES.items():
            shutil.copyfile(cad / "meshes" / src, meshes / dst)
    pts = read_stl(meshes / "body.stl").reshape(-1, 3) @ _rot(*CAD_TO_BODY).T
    box = (pts.min(axis=0), pts.max(axis=0))
    quad, rig = airframe(cad, box), sensor_rig(cad, box)
    quad = replace(quad, feet=float(sensor_file(cad).get("feet_m", FEET_M)))
    pos = sensor_file(cad)
    rng = pos.get("rangefinder") or pos.get("flow")  # the rangefinder optical flow needs, looking down
    if rng:
        quad = replace(quad, rangefinder_xyz=(rng["x"], rng["y"], rng["z"]))
    (folder / "model.sdf").write_text(quad_sdf(quad, MODEL))
    _model_config(folder, MODEL, f"Lacewing airframe, designed by {DESIGNER} (not public).")
    sensors = models / SENSOR_MODEL
    sensors.mkdir(parents=True, exist_ok=True)
    note = f"ArduPilot SITL, Lacewing (designed by {DESIGNER}; not public)."
    (sensors / "model.sdf").write_text(
        rig_model_sdf(SENSOR_MODEL, f"model://{MODEL}", "base_link", rig, note, 0.005, sensor_visual=False)
    )
    # its own cameras' intrinsics and baseline, and the flight controller's IMU at the centre of mass;
    # OpenVINS tracks on the 1280x800 images halved, as it would on the Cubie A7Z
    imu = fc_imu_spec(SENSOR_MODEL, quad.com)
    write_openvins_config(gz_dir / "openvins_lacewing", rig.stereo, imu, SENSOR_MODEL, downsample=True)
    (gz_dir / "lacewing_sensors.parm").write_text(sensors_parm(cad, quad.feet))
    # where the drone sees itself, for the stereo matching (rowpilot.stereo_depth): its body and props
    tris = [read_stl(meshes / "body.stl") @ _rot(*CAD_TO_BODY).T]
    for r in quad.rotors:
        tris.append(read_stl(meshes / r.mesh) @ _rot(*r.mesh_rpy).T + np.array(r.xyz))
    from .stereo_depth import write_self_mask

    write_self_mask(gz_dir / "self_mask_lacewing.png", np.concatenate(tris), rig.stereo)
    _model_config(
        sensors,
        SENSOR_MODEL,
        f"Lacewing (designed by {DESIGNER}; not public) with two Arducam OV9281 global-shutter mono cameras "
        f"(front, tilted {rig.stereo.tilt_deg:.0f} deg down; depth by stereo matching) and a Holybro PMW3901 "
        "optical-flow sensor with a Waveshare TOF Mini rangefinder (underside).",
    )
    info = folder / "airframe.json"
    info.write_text(
        json.dumps({"quad": asdict(quad), "rig": asdict(rig), "home_z": float(quad.feet - box[0][2])}, indent=1)
    )
    return info


def _airframe_json(gz_dir: Path | None) -> tuple[Path, dict]:
    info = (gz_dir or REPO / "build" / "gz") / "models" / MODEL / "airframe.json"
    if not info.is_file():
        raise CadMissing(f"{info} not generated: run ardupilot/install.sh with the CAD in place")
    return info, json.loads(info.read_text())


def _tuples(v):
    return tuple(_tuples(x) for x in v) if isinstance(v, list) else v


def lacewing_quad(gz_dir: Path | None = None) -> Quad:
    """The Lacewing's airframe (mass, rotors, meshes' poses), from the files install() generated; its meshes
    are in <gz_dir>/models/lacewing/meshes. Isaac Sim builds the drone from it (isaac/warehouse_isaac.py)."""
    _, data = _airframe_json(gz_dir)
    q = {k: _tuples(v) for k, v in data["quad"].items() if k != "rotors"}
    rotors = tuple(Rotor(**{k: _tuples(v) for k, v in r.items()}) for r in data["quad"]["rotors"])
    return Quad(**q, rotors=rotors)


def lacewing_vehicle(gz_dir: Path | None = None) -> Vehicle:
    """The Lacewing as the scripts fly it, from the files install() generated."""
    info, data = _airframe_json(gz_dir)
    cam = data["rig"].get("stereo")
    if cam is None or "left_name" not in cam:
        raise CadMissing(f"{info} is from an older rowpilot: run ardupilot/install.sh again")
    cam = OV9281Stereo(**{k: tuple(v) if isinstance(v, list) else v for k, v in cam.items()})
    tofs = tuple(VL53L8(**{**t, "pose": tuple(t["pose"])}) for t in data["rig"].get("tofs", []))
    rig = SensorRig(stereo=cam, picam=None, camera_imu=False, tofs=tofs)
    com = tuple(data["quad"]["com"])
    return Vehicle(SENSOR_MODEL, rig, data["home_z"], "lacewing.parm", com, "cubie_a7z")


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("gz_dir", type=Path, help="where ardupilot/install.sh writes the Gazebo files (build/gz)")
    ap.add_argument("--cad", type=Path, help="the CAD folder (default: $LACEWING_CAD, else private/lacewing)")
    ap.add_argument("--require", action="store_true", help="fail without the CAD (default: say so and skip)")
    a = ap.parse_args(argv)
    try:
        print(f"Lacewing: {install(a.gz_dir, a.cad)}")
    except CadMissing as e:
        print(f"Lacewing skipped: {e}")
        return 1 if a.require else 0
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
