"""Generate a Gazebo (Harmonic) warehouse world from the same layout the Python simulator uses.

The world frame is the map frame (ENU: x along the racks, y across them), so a pose in Gazebo is a
pose in the mission's map frame.

Each shelf rack is one model: an invisible collision box (so a drone that drifts into the rack hits it),
and as visuals its steel frame (uprights, beams, shelf decks) with cartons and plastic totes of random
sizes and colours on the shelves, a few slots left empty: what the depth camera centres the drone on and
what the visual odometry tracks. Walls of concrete and ribbed metal cladding with steel columns close the
warehouse, under a roof that casts no shadow (Gazebo's sun still lights the aisles). With overhang light
or heavy, things stick out of the shelves into the aisles: cartons pushed out over the beam, straps
hanging down to 1.85 m (rowpilot/overhang.py). With closed aisles (the default) the end wall stands at the
end of the racks, so every aisle is a dead end; open aisles lead to a cross-aisle at the far end.

PX4 needs its own world plugins (physics, sensors, IMU, magnetometer, ...). Rather than copy them,
pass PX4's `Tools/simulation/gz/worlds/default.sdf` as the template: everything is inserted into it.
"""

from __future__ import annotations

import re
from pathlib import Path

import numpy as np

from .layout import WarehouseLayout
from .warehouse_assets import CARTON_VARIANTS, TOTE_VARIANTS

ASSETS = "model://warehouse_assets/meshes"
BAY_M = 1.9  # rack bay length (between uprights)
SHELF_PITCH_M = 0.6  # height between shelf levels; the first deck 0.1 m above the floor
UPRIGHT_RGB = (0.13, 0.30, 0.62)  # pallet-rack blue
BEAM_RGB = (0.93, 0.45, 0.10)  # beam orange
DECK_RGB = (0.62, 0.63, 0.64)  # galvanised shelf deck
BACK_RGB = (0.42, 0.43, 0.45)  # the mesh back panel
CARTON_RGBS = ((0.70, 0.53, 0.33), (0.63, 0.46, 0.28), (0.76, 0.62, 0.42), (0.55, 0.40, 0.25))
TOTE_RGBS = ((0.15, 0.35, 0.70), (0.80, 0.15, 0.12), (0.95, 0.75, 0.10), (0.30, 0.32, 0.35), (0.20, 0.55, 0.30))
GUIDE_LINE_WIDTH_M = 0.05  # the AGV's guide line, painted down the middle of every aisle (rowpilot/agv.py)
GUIDE_LINE_RGB = (0.95, 0.75, 0.08)


def _static(name: str, body: str, pose=(0, 0, 0, 0, 0, 0)) -> str:
    p = " ".join(f"{v:.4f}" for v in pose)
    return f'\n    <model name="{name}">\n      <static>true</static>\n      <pose>{p}</pose>\n{body}    </model>'


def _box_link(size, colour=None, collision=True, visual=True) -> str:
    s = " ".join(f"{v:.4f}" for v in size)
    geo = f"<geometry><box><size>{s}</size></box></geometry>"
    out = '      <link name="link">\n'
    if collision:
        out += f'        <collision name="collision">{geo}</collision>\n'
    if visual:
        r, g, b = colour
        out += (
            f'        <visual name="visual">{geo}<material><ambient>{r} {g} {b} 1</ambient>'
            f"<diffuse>{r} {g} {b} 1</diffuse></material></visual>\n"
        )
    return out + "      </link>\n"


def shelf_levels(layout: WarehouseLayout) -> list[float]:
    """Heights of the shelf decks (m): every SHELF_PITCH_M from 0.1 m, the top one below the rack's top."""
    return [float(z) for z in np.arange(0.1, layout.rack_height - 0.05, SHELF_PITCH_M)]


def _vbox(name: str, size, xyz, rgb, texture: str = "") -> str:
    """A box visual: plain colour, or a texture (warehouse_assets) on every face, which then carries the colour."""
    s = " ".join(f"{v:.3f}" for v in size)
    p = " ".join(f"{v:.3f}" for v in xyz)
    r, g, b = rgb
    if texture:
        mat = (
            f"<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><pbr><metal><albedo_map>{ASSETS}/"
            f"{texture}</albedo_map><roughness>0.85</roughness><metalness>0.0</metalness></metal></pbr></material>"
        )
    else:
        c = f"{r:.2f} {g:.2f} {b:.2f} 1"
        mat = f"<material><ambient>{c}</ambient><diffuse>{c}</diffuse></material>"
    return (
        f'        <visual name="{name}"><pose>{p} 0 0 0</pose><geometry><box><size>{s}</size></box></geometry>'
        f"{mat}</visual>\n"
    )


def rack_visuals(layout: WarehouseLayout, rng: np.random.Generator, textured: bool = False) -> str:
    """One rack's frame and stock, in the rack's frame (x from 0 to row_length, y across, z up). textured: the
    stock printed (warehouse_assets: tape, labels, barcodes), else plain colours."""
    L, w, H = layout.row_length, layout.rack_depth, layout.rack_height
    n_bays = max(1, round(L / BAY_M))
    bay = L / n_bays
    levels = shelf_levels(layout)
    out = ""
    for b in range(n_bays + 1):  # uprights at both faces
        for s in (-1, 1):
            out += _vbox(f"upright_{b}_{s}", (0.07, 0.07, H), (b * bay, s * (w / 2 - 0.035), H / 2), UPRIGHT_RGB)
    # a mesh back panel down the middle: the stock has something behind it, and the cameras do not see through
    # empty slots into the next aisle (an open rack reads as a ragged face with far points behind it)
    out += _vbox("back_panel", (L, 0.01, H - 0.1), (L / 2, 0, (H - 0.1) / 2 + 0.05), BACK_RGB)
    for k, z in enumerate(levels):
        out += _vbox(f"deck_{k}", (L, w, 0.03), (L / 2, 0, z), DECK_RGB)
        for s in (-1, 1):  # a beam under each deck, at both faces
            out += _vbox(f"beam_{k}_{s}", (L, 0.05, 0.10), (L / 2, s * (w / 2 - 0.025), z - 0.065), BEAM_RGB)
    n = 0
    for k, z in enumerate(levels[:-1]):  # stock on every shelf but the top one
        room = levels[k + 1] - z - 0.1  # under the beam of the shelf above
        for b in range(n_bays):
            x = b * bay + 0.06
            while True:
                width = float(rng.uniform(0.25, 0.6))
                if x + width > (b + 1) * bay - 0.06:
                    break
                if rng.random() > 0.05:  # a few slots empty
                    tote = rng.random() < 0.3
                    # well stocked: what the cameras see of the rack is mostly the stock's fronts, as in a real
                    # warehouse (much back panel showing makes the lane perception take it for the rack face)
                    h = float(rng.uniform(0.7, 1.0)) * room if not tote else min(0.35, room)
                    depth = float(rng.uniform(0.88, 0.97)) * w
                    y = float(rng.uniform(-1, 1)) * (w - depth) / 2
                    rgbs = TOTE_RGBS if tote else CARTON_RGBS
                    c = int(rng.integers(0, len(rgbs)))
                    v = int(rng.integers(0, TOTE_VARIANTS if tote else CARTON_VARIANTS))
                    tex = f"{'tote' if tote else 'carton'}_{c}_{v}.png" if textured else ""
                    out += _vbox(f"item_{n}", (width, depth, h), (x + width / 2, y, z + 0.015 + h / 2), rgbs[c], tex)
                    n += 1
                x += width + float(rng.uniform(0.02, 0.08))
    return out


def racks(layout: WarehouseLayout, seed: int = 0, textured: bool = False) -> str:
    """One model per shelf rack: a collision box, and the rack's frame and stock as visuals."""
    h, L, w = layout.rack_height, layout.row_length, layout.rack_depth
    rng = np.random.default_rng(seed)
    out = []
    for k, c in enumerate(layout.rack_centers_y()):
        geo = f"<geometry><box><size>{L:.4f} {w:.4f} {h:.4f}</size></box></geometry>"
        body = '      <link name="link">\n'
        body += f'        <collision name="collision"><pose>{L / 2:.4f} 0 {h / 2:.4f} 0 0 0</pose>{geo}</collision>\n'
        body += rack_visuals(layout, rng, textured)
        body += _overhang_visuals(layout, k, textured)
        body += "      </link>\n"
        out.append(_static(f"rack_{k}", body, (0, c, 0, 0, 0, 0)))
    return "".join(out)


def _overhang_visuals(layout: WarehouseLayout, row: int, textured: bool = False) -> str:
    """Rack `row`'s things sticking out into the aisles (rowpilot/overhang.py), in the rack's frame. Visuals
    only: a drone brushing one does not crash. "top": a carton pushed out over the beam, reaching o.reach into
    the aisle and down to o.z_low; "droop": a strap hanging from the shelf down to o.z_low."""
    from .overhang import overhangs

    out = ""
    for i, o in enumerate(ov for ov in overhangs(layout) if ov.row == row):
        y = o.side * layout.rack_depth / 2
        name = f"overhang_{'l' if o.side > 0 else 'r'}_{i}"
        tex = ""
        if o.kind == "top":
            c = i % len(CARTON_RGBS)
            size, rgb = (0.45, o.reach, o.drop), CARTON_RGBS[c]
            tex = f"carton_{c}_{i % CARTON_VARIANTS}.png" if textured else ""
            yc = y + o.side * o.reach / 2
        else:
            size, rgb = (0.05, 0.01, o.drop), (0.12, 0.12, 0.13)
            yc = y + o.side * o.reach
        out += _vbox(name, size, (o.x, yc, (o.z_top + o.z_low) / 2), rgb, tex)
    return out


def infrastructure(layout: WarehouseLayout, textured_floor: bool) -> str:
    L, out = layout.row_length, []
    # The AGV's guide line in every aisle: painted on the floor, from the aisle's start to its end (visual only).
    for i in range(layout.n_lanes):
        line = _vbox("visual", (L, GUIDE_LINE_WIDTH_M, 0.003), (L / 2, 0, 0.0035), GUIDE_LINE_RGB)
        out.append(
            _static(
                f"guide_line_{i}",
                f'      <link name="link">\n{line}      </link>\n',
                (0, layout.lane_center_y(i), 0, 0, 0, 0),
            )
        )
    x0, x1 = layout.home[0] - 2.0, layout.far_x  # closed lanes end at the far wall
    y0, y1 = -layout.pitch - 1.0, layout.n_lanes * layout.pitch + 1.0
    out.append(floor(x0, x1, y0, y1, textured_floor))
    out.append(walls(x0, x1, y0, y1))
    out.append(roof(x0, x1, y0, y1))
    return "".join(out)


def floor(x0: float, x1: float, y0: float, y1: float, textured: bool) -> str:
    """Floor covering the warehouse, slightly above PX4's ground plane to avoid z-fighting.

    Textured, it is tiled with the ground-cover texture (one texture per FLOOR_TILE_M tile, turned by
    multiples of 90 deg so the pattern does not repeat in lines). Not metallic: SDF's default metalness
    (0.5) renders it dark and low in contrast, with few features for the visual odometry."""
    from .warehouse_assets import FLOOR_TILE_M

    if not textured:
        geo = f"<geometry><box><size>{x1 - x0:.3f} {y1 - y0:.3f} 0.002</size></box></geometry>"
        vis = f'        <visual name="visual">{geo}<material><diffuse>0.6 0.6 0.6 1</diffuse></material></visual>\n'
        pose = ((x0 + x1) / 2, (y0 + y1) / 2, 0.001, 0, 0, 0)
        return _static("floor", f'      <link name="link">\n{vis}      </link>\n', pose)
    mat = (
        f"<material><diffuse>1 1 1 1</diffuse><pbr><metal><albedo_map>{ASSETS}/floor.png</albedo_map>"
        "<roughness>0.9</roughness><metalness>0.0</metalness></metal></pbr></material>"
    )
    body = '      <link name="link">\n'
    nx, ny = int(np.ceil((x1 - x0) / FLOOR_TILE_M)), int(np.ceil((y1 - y0) / FLOOR_TILE_M))
    for i in range(nx):
        for j in range(ny):
            cx, cy = x0 + (i + 0.5) * FLOOR_TILE_M, y0 + (j + 0.5) * FLOOR_TILE_M
            yaw = ((i * 3 + j * 5) % 4) * np.pi / 2
            geo = f"<geometry><box><size>{FLOOR_TILE_M} {FLOOR_TILE_M} 0.002</size></box></geometry>"
            pose = f"<pose>{cx:.3f} {cy:.3f} 0 0 0 {yaw:.4f}</pose>"
            body += f'        <visual name="tile_{i}_{j}">{pose}{geo}{mat}</visual>\n'
    return _static("floor", body + "      </link>\n", (0, 0, 0.001, 0, 0, 0))


WALL_HEIGHT_M = 6.0
WALL_POST_SPACING_M = 6.0  # steel columns
PANEL_WIDTH_M = (0.7, 1.3)  # cladding sheets: uneven widths, so the wall does not repeat (see walls)
SIGN_RGBS = ((0.05, 0.55, 0.25), (0.80, 0.12, 0.10), (0.10, 0.30, 0.65), (0.95, 0.80, 0.10), (0.95, 0.95, 0.93))
CONCRETE_RGB = (0.55, 0.55, 0.53)
CLADDING_RGB = (0.78, 0.80, 0.82)


def walls(x0: float, x1: float, y0: float, y1: float, seed: int = 0) -> str:
    """Warehouse walls round the floor: a concrete base, metal cladding above it, steel columns, a painted kerb,
    and signs and fire points on them. In the cross-aisles, where the drone turns, they are what the cameras
    see. Nothing on them repeats evenly (sheets of uneven widths and shades, kerb stripes of uneven lengths, signs
    scattered): stereo matching on a regular pattern (ribs every 0.5 m) matches the neighbouring rib and sees a
    wall several metres away as something half a metre ahead."""
    rng = np.random.default_rng(seed + 7)
    body = '      <link name="link">\n'
    n = 0

    def box(size, pose, colour, collide=False):
        nonlocal body, n
        n += 1
        s = " ".join(f"{v:.3f}" for v in size)
        p = " ".join(f"{v:.3f}" for v in pose)
        geo = f"<geometry><box><size>{s}</size></box></geometry>"
        r, g, b = colour
        mat = f"<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material>"
        if collide:
            body += f'        <collision name="c{n}"><pose>{p}</pose>{geo}</collision>\n'
        body += f'        <visual name="v{n}"><pose>{p}</pose>{geo}{mat}</visual>\n'

    H = WALL_HEIGHT_M
    sides = (  # (start, end) along the wall, the fixed coordinate, along x or y, and which way is inside
        ((x0, x1), y0, "x", 1),
        ((x0, x1), y1, "x", -1),
        ((y0, y1), x0, "y", 1),
        ((y0, y1), x1, "y", -1),
    )
    for (a0, a1), c, axis, inward in sides:
        length, mid = a1 - a0, (a0 + a1) / 2

        def at(u, z, off=0.0, _axis=axis, _c=c, _in=inward):
            return (u, _c + _in * off, z) if _axis == "x" else (_c + _in * off, u, z)

        def sized(along, across, height, _axis=axis):
            return (along, across, height) if _axis == "x" else (across, along, height)

        box(sized(length, 0.2, 1.2), (*at(mid, 0.6), 0, 0, 0), CONCRETE_RGB, collide=True)  # concrete base
        box(sized(length, 0.04, H - 1.2), (*at(mid, 1.2 + (H - 1.2) / 2), 0, 0, 0), CLADDING_RGB, collide=True)
        u = a0
        while u < a1:  # cladding sheets, each its own shade, a dark joint between them
            w = min(float(rng.uniform(*PANEL_WIDTH_M)), a1 - u)
            shade = tuple(float(np.clip(v + rng.uniform(-0.07, 0.05), 0, 1)) for v in CLADDING_RGB)
            box(sized(w - 0.03, 0.01, H - 1.2), (*at(u + w / 2, 1.2 + (H - 1.2) / 2, 0.025), 0, 0, 0), shade)
            u += w
        u, i = a0, 0
        while u < a1:  # a painted kerb, yellow and black stripes of uneven lengths
            w = min(float(rng.uniform(0.25, 0.6)), a1 - u)
            box(sized(w, 0.22, 0.12), (*at(u + w / 2, 0.06), 0, 0, 0), (0.95, 0.78, 0.1) if i % 2 else (0.1, 0.1, 0.1))
            u, i = u + w, i + 1
        for _ in range(max(2, int(length / 3))):  # signs and fire points
            w, h = float(rng.uniform(0.3, 1.2)), float(rng.uniform(0.25, 0.8))
            u, z = float(rng.uniform(a0 + 0.5, a1 - 0.5)), float(rng.uniform(1.3, 3.6))
            rgb = SIGN_RGBS[int(rng.integers(0, len(SIGN_RGBS)))]
            box(sized(w, 0.02, h), (*at(u, z, 0.04), 0, 0, 0), rgb)
            if rng.random() < 0.6:  # a printed panel on it, in another colour
                ink = SIGN_RGBS[int(rng.integers(0, len(SIGN_RGBS)))]
                box(sized(w * 0.6, 0.02, h * 0.35), (*at(u + w * 0.1, z - h * 0.15, 0.05), 0, 0, 0), ink)
        for u in np.arange(a0, a1 + 1e-6, WALL_POST_SPACING_M):
            box(sized(0.3, 0.3, H), (*at(u, H / 2), 0, 0, 0), (0.25, 0.27, 0.30))
    return _static("walls", body + "      </link>\n")


def roof(x0: float, x1: float, y0: float, y1: float) -> str:
    """The roof, with a light under each aisle line; it casts no shadow, so the sun still lights the warehouse
    as ceiling lights would. A model of its own: Isaac Sim lights the warehouse its own way (no roof)."""
    s = f"{x1 - x0:.3f} {y1 - y0:.3f} 0.1"
    body = (
        '      <link name="link">\n'
        f'        <visual name="roof"><cast_shadows>false</cast_shadows><geometry><box><size>{s}</size></box>'
        "</geometry><material><ambient>0.5 0.5 0.52 1</ambient><diffuse>0.6 0.6 0.62 1</diffuse></material></visual>\n"
        "      </link>\n"
    )
    return _static("roof", body, ((x0 + x1) / 2, (y0 + y1) / 2, WALL_HEIGHT_M + 0.05, 0, 0, 0))


INDOOR_AMBIENT = 0.85


def indoor_light(sdf_head: str) -> str:
    """Light as under a warehouse roof: brighter ambient light, and the sun (Gazebo's only light) without
    shadows, as diffuse ceiling lights give; the racks would otherwise shade the aisles."""
    sdf_head = re.sub(
        r"(<scene>.*?<ambient>)[^<]*(</ambient>)",
        rf"\g<1>{INDOOR_AMBIENT} {INDOOR_AMBIENT} {INDOOR_AMBIENT}\g<2>",
        sdf_head,
        count=1,
        flags=re.S,
    )
    return re.sub(
        r'(<light type="directional" name="sun">\s*<cast_shadows>)true(</cast_shadows>)', r"\g<1>false\g<2>", sdf_head
    )


def make_world(
    layout: WarehouseLayout,
    template_sdf: str,
    world_name: str = "warehouse",
    textured: bool = False,
    seed: int = 0,
    vehicle: str | list | None = None,
    vehicle_z: float = 0.2,
) -> str:
    """Insert the warehouse into a world SDF and rename the world. With vehicle (a model URI, e.g.
    model://rp_lacewing for ArduPilot), the drone is placed at home; PX4 spawns its own instead. A list of
    (uri, x, y), (uri, x, y, z) or (uri, x, y, z, yaw) places several (a fleet: rowpilot.fleet; an AGV
    stands at z 0)."""
    sdf, n = re.subn(r'<world name="[^"]*">', f'<world name="{world_name}">', template_sdf, count=1)
    if n != 1 or "</world>" not in sdf:
        raise ValueError("template is not a single-world SDF file")
    head, tail = sdf.rsplit("</world>", 1)
    head = indoor_light(head)
    content = racks(layout, seed, textured) + infrastructure(layout, textured_floor=textured)
    vehicles = [(vehicle, *layout.home)] if isinstance(vehicle, str) else (vehicle or [])
    for uri, hx, hy, *zyaw in vehicles:
        hz = zyaw[0] if zyaw else vehicle_z
        yaw = zyaw[1] if len(zyaw) > 1 else 0.0
        name = uri.rsplit("/", 1)[-1]
        content += (
            f"\n    <include>\n      <uri>{uri}</uri>\n      <name>{name}</name>\n"
            f"      <pose>{hx:.3f} {hy:.3f} {hz:.3f} 0 0 {yaw:.4f}</pose>\n    </include>"
        )
    return f"{head}{content}\n  </world>{tail}"


def spawn_pose(layout: WarehouseLayout, z: float = 0.25) -> str:
    """Value for PX4_GZ_MODEL_POSE: the drone starts at home, facing along the rows."""
    hx, hy = layout.home
    return f"{hx},{hy},{z},0,0,0"


def write_world(
    layout: WarehouseLayout,
    template_path: Path,
    out_path: Path,
    world_name: str = "warehouse",
    assets_dir: Path | None = None,
    seed: int = 0,
    vehicle: str | list | None = None,
    vehicle_z: float = 0.2,
) -> Path:
    """Write the world. With assets_dir (a Gazebo model folder, e.g. build/gz/models/warehouse_assets), the
    floor and stock textures are generated there and used; without, plain colours."""
    if assets_dir is not None:
        from .warehouse_assets import write_assets

        write_assets(assets_dir, seed=seed)
    sdf = template_path.read_text(encoding="utf-8-sig")
    out_path.write_text(make_world(layout, sdf, world_name, assets_dir is not None, seed, vehicle, vehicle_z))
    return out_path
