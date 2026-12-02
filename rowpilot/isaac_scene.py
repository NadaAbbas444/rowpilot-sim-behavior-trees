"""The Gazebo warehouse world, read back as plain shapes for Isaac Sim (no Isaac Sim needed here).

Isaac Sim does not load SDF worlds. Rather than describe the warehouse a second time, this reads
the world rowpilot already generates (gazebo_world.py, written by ardupilot/install.sh), so both
simulators fly the same warehouse: every static model's visuals and collisions with their world
poses, colours and textures (the floor's, the stock's). isaac/warehouse_isaac.py turns them into USD.

Only what gazebo_world.py writes is understood: static models with one link, box / cylinder / plane /
mesh geometry, <ambient>/<diffuse> colours and a PBR albedo map. <include>d models (the drone) are
skipped: Isaac Sim builds the drone itself from airframe.py.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from .sensors import _rot


@dataclass
class Shape:
    model: str
    name: str
    kind: str  # box | cylinder | plane | mesh
    T: np.ndarray  # 4x4 pose in the world (map frame)
    size: tuple[float, float, float] = (1.0, 1.0, 1.0)  # box size; plane: (x, y, 0)
    radius: float = 0.0  # cylinder (along its local z)
    length: float = 0.0
    uri: str = ""  # mesh
    scale: tuple[float, float, float] = (1.0, 1.0, 1.0)
    rgb: tuple[float, float, float] = (0.7, 0.7, 0.7)
    texture: str = ""  # albedo map URI
    visual: bool = True  # False: a collision shape


@dataclass
class World:
    name: str
    shapes: list[Shape] = field(default_factory=list)
    sun_direction: tuple[float, float, float] = (-0.5, 0.1, -0.9)
    includes: list[tuple[str, np.ndarray]] = field(default_factory=list)  # (uri, pose)

    def visuals(self) -> list[Shape]:
        return [s for s in self.shapes if s.visual]

    def colliders(self) -> list[Shape]:
        return [s for s in self.shapes if not s.visual]


def pose_matrix(text: str | None) -> np.ndarray:
    """SDF <pose> (x y z roll pitch yaw, radians) -> 4x4."""
    T = np.eye(4)
    if text:
        v = [float(x) for x in text.split()]
        T[:3, :3] = _rot(*v[3:6])
        T[:3, 3] = v[:3]
    return T


def _floats(text: str | None, n: int, default: float = 0.0) -> tuple[float, ...]:
    v = [float(x) for x in text.split()] if text else []
    return tuple((v + [default] * n)[:n])


def _colour(el: ET.Element | None) -> tuple[tuple[float, float, float], str]:
    if el is None:
        return (0.7, 0.7, 0.7), ""
    tex = el.findtext("pbr/metal/albedo_map", "") or ""
    for tag in ("diffuse", "ambient"):
        t = el.findtext(tag)
        if t:
            return _floats(t, 3), tex  # type: ignore[return-value]
    return (1.0, 1.0, 1.0), tex


def _shape(model: str, el: ET.Element, T_model: np.ndarray, visual: bool) -> Shape | None:
    geo = el.find("geometry")
    if geo is None or len(geo) == 0:
        return None
    g = geo[0]
    T = T_model @ pose_matrix(el.findtext("pose"))
    rgb, tex = _colour(el.find("material")) if visual else ((0.0, 0.0, 0.0), "")
    s = Shape(model, el.get("name", ""), g.tag, T, rgb=rgb, texture=tex, visual=visual)
    if g.tag == "box":
        s.size = _floats(g.findtext("size"), 3, 1.0)  # type: ignore[assignment]
    elif g.tag == "cylinder":
        s.radius, s.length = float(g.findtext("radius", "0.5")), float(g.findtext("length", "1"))
    elif g.tag == "plane":
        sx, sy = _floats(g.findtext("size"), 2, 100.0)
        s.size = (sx, sy, 0.0)
    elif g.tag == "mesh":
        s.uri = g.findtext("uri", "")
        s.scale = _floats(g.findtext("scale"), 3, 1.0)  # type: ignore[assignment]
    else:
        return None
    return s


def read_world(sdf_text: str) -> World:
    root = ET.fromstring(sdf_text)
    w = root.find("world")
    if w is None:
        raise ValueError("no <world> in the SDF")
    world = World(w.get("name", "world"))
    for light in w.findall("light"):
        if light.get("type") == "directional" and light.findtext("direction"):
            world.sun_direction = _floats(light.findtext("direction"), 3)  # type: ignore[assignment]
    for inc in w.findall("include"):
        world.includes.append((inc.findtext("uri", ""), pose_matrix(inc.findtext("pose"))))
    for m in w.findall("model"):
        name = m.get("name", "")
        T_model = pose_matrix(m.findtext("pose"))
        for link in m.findall("link"):
            T_link = T_model @ pose_matrix(link.findtext("pose"))
            for tag, visual in (("visual", True), ("collision", False)):
                for el in link.findall(tag):
                    s = _shape(name, el, T_link, visual)
                    if s is not None:
                        world.shapes.append(s)
    return world


def resolve_uri(uri: str, model_paths: list[Path]) -> Path | None:
    """model://<model>/<path> -> a file in one of the model folders (GZ_SIM_RESOURCE_PATH)."""
    if uri.startswith("file://"):
        return Path(uri[7:])
    if not uri.startswith("model://"):
        p = Path(uri)
        return p if p.exists() else None
    rel = uri[len("model://") :]
    for d in model_paths:
        if (d / rel).exists():
            return d / rel
    return None


def mat_to_usd(T: np.ndarray) -> list[list[float]]:
    """USD stores transforms for row vectors (p' = p M): the transpose of ours, row by row."""
    return [[float(x) for x in row] for row in np.asarray(T, float).T]


# A USD camera looks along its -z with +y up; rowpilot cameras look along +x of an FLU link.
CAM_LINK_TO_USD = np.array([[0.0, 0.0, -1.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])  # columns: usd x, y, z in link


def camera_matrix(pose: tuple[float, float, float, float, float, float]) -> np.ndarray:
    """4x4 of a USD camera in the body frame, for a rowpilot Camera.pose (body FLU)."""
    T = np.eye(4)
    T[:3, :3] = _rot(*pose[3:]) @ CAM_LINK_TO_USD
    T[:3, 3] = pose[:3]
    return T


def camera_apertures(width: int, height: int, hfov_deg: float, focal_mm: float = 1.93) -> tuple[float, float]:
    """USD horizontal and vertical aperture (mm) for a pinhole with this field of view and square pixels."""
    h = 2.0 * focal_mm * np.tan(np.radians(hfov_deg) / 2)
    return float(h), float(h * height / width)


# ---- Isaac Sim's look: NVIDIA MDL materials for the warehouse ---------------------------------
# Gazebo's world has plain colours. In Isaac Sim each part gets a physically based material from the
# MDL library that ships with it (OmniPBR, OmniGlass): what it is made of, not only its colour.


@dataclass(frozen=True)
class Look:
    module: str  # MDL module and material: "OmniPBR" or "OmniGlass"
    name: str  # one USD material per name
    inputs: tuple  # ((input name, value), ...): float, bool, (r, g, b), or a texture path (str)

    def get(self, key: str, default=None):
        return dict(self.inputs).get(key, default)


def _close(rgb, ref, tol: float = 0.02) -> bool:
    return all(abs(a - b) <= tol for a, b in zip(rgb, ref, strict=True))


def look_for(s: Shape, floor_normal: str = "") -> Look:
    """The material a warehouse shape gets in Isaac Sim, from its model and colour in the generated world
    (gazebo_world.py: racks and their stock, guide lines, floor, walls)."""
    m, rgb = s.model, tuple(round(float(c), 3) for c in s.rgb)
    if s.texture and m != "floor":  # printed stock: cardboard, or plastic for the totes
        name = s.texture.replace("\\", "/").rsplit("/", 1)[-1].removesuffix(".png")
        rough = 0.45 if name.startswith("tote") else 0.88
        return Look(
            "OmniPBR", f"stock_{name}", (("diffuse_texture", s.texture), ("reflection_roughness_constant", rough))
        )
    if s.texture:  # the concrete floor
        inputs = [("diffuse_texture", s.texture), ("reflection_roughness_constant", 0.6), ("diffuse_tint", (0.85,) * 3)]
        if floor_normal:
            inputs += [("normalmap_texture", floor_normal), ("bump_factor", 0.5)]
        return Look("OmniPBR", "floor_concrete", tuple(inputs))
    if m.startswith("guide_line_"):  # floor paint
        return Look("OmniPBR", "floor_paint", (("diffuse_color_constant", rgb), ("reflection_roughness_constant", 0.4)))
    if m.startswith("rack_"):
        from .gazebo_world import BACK_RGB, BEAM_RGB, DECK_RGB, TOTE_RGBS, UPRIGHT_RGB

        if _close(rgb, UPRIGHT_RGB) or _close(rgb, BEAM_RGB) or _close(rgb, BACK_RGB):  # powder-coated steel
            return Look(
                "OmniPBR",
                f"painted_steel_{rgb[0]:.2f}",
                (("diffuse_color_constant", rgb), ("metallic_constant", 0.3), ("reflection_roughness_constant", 0.45)),
            )
        if _close(rgb, DECK_RGB):  # galvanised shelf decks
            return Look(
                "OmniPBR",
                "galvanised_steel",
                (
                    ("diffuse_color_constant", (0.66, 0.67, 0.69)),
                    ("metallic_constant", 0.85),
                    ("reflection_roughness_constant", 0.42),
                ),
            )
        if any(_close(rgb, c) for c in TOTE_RGBS):  # plastic totes
            return Look(
                "OmniPBR",
                f"plastic_{'_'.join(f'{c:.2f}' for c in rgb)}",
                (("diffuse_color_constant", rgb), ("reflection_roughness_constant", 0.4)),
            )
        return Look(  # cardboard
            "OmniPBR",
            f"cardboard_{'_'.join(f'{c:.2f}' for c in rgb)}",
            (("diffuse_color_constant", rgb), ("reflection_roughness_constant", 0.9)),
        )
    if m == "walls":
        from .gazebo_world import CONCRETE_RGB

        if _close(rgb, CONCRETE_RGB):  # the concrete base
            return Look(
                "OmniPBR",
                "concrete",
                (("diffuse_color_constant", (0.58, 0.57, 0.55)), ("reflection_roughness_constant", 0.95)),
            )
        return Look(  # cladding, ribs, columns, kerb paint
            "OmniPBR",
            f"wall_metal_{'_'.join(f'{c:.2f}' for c in rgb)}",
            (("diffuse_color_constant", rgb), ("metallic_constant", 0.5), ("reflection_roughness_constant", 0.5)),
        )
    if m == "ground_plane":
        return Look(
            "OmniPBR",
            "concrete",
            (("diffuse_color_constant", (0.58, 0.57, 0.55)), ("reflection_roughness_constant", 0.95)),
        )
    return Look(
        "OmniPBR",
        f"plain_{'_'.join(f'{c:.2f}' for c in rgb)}",
        (("diffuse_color_constant", rgb), ("reflection_roughness_constant", 0.7)),
    )
