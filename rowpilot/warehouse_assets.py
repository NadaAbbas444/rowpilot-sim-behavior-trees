"""Procedural textures for the warehouse: the concrete floor and the stock on the shelves.

Everything is generated from a seed, so worlds are reproducible and there are no third-party asset licences
to worry about. The textures are what the cameras track: the visual odometry follows corners, and the
Lacewing's depth comes from matching its two images, which needs texture on every surface it sees. So the
floor is concrete with aggregate, cracks, tyre marks and stains at sizes from millimetres to half a metre,
and every carton has its tape, a shipping label with a barcode and printing; the plastic totes their ribs
and a label card.

    <model dir>/meshes/floor.png          one FLOOR_TILE_M x FLOOR_TILE_M floor tile
    <model dir>/meshes/carton_<k>_<v>.png   CARTON_VARIANTS per cardboard shade k (gazebo_world.CARTON_RGBS)
    <model dir>/meshes/tote_<k>_<v>.png     TOTE_VARIANTS per tote colour k (gazebo_world.TOTE_RGBS)
Several variants of each, so neighbouring boxes of one colour do not look the same (repeated patterns
mislead stereo matching).
"""

from __future__ import annotations

from pathlib import Path

import numpy as np

FLOOR_TILE_M = 4.0  # the floor texture covers one 4 m x 4 m tile; the world tiles the floor with it
STOCK_PX = 256  # stock textures: one face of a box (Gazebo and Isaac Sim stretch it over every face)
MODEL = "warehouse_assets"
CARTON_VARIANTS, TOTE_VARIANTS = 3, 2


def floor_texture(path: Path, size_px: int = 2048, seed: int = 0) -> Path:
    """Polished concrete for one FLOOR_TILE_M tile (2 mm per pixel): mottled, with aggregate specks, hairline
    cracks, saw-cut joints along the tile edges, dark tyre marks and stains. Sharp-edged marks from 1 cm to
    0.5 m, so there is something to track close up and at 3-5 m, once mipmapping has blurred the specks."""
    from PIL import Image, ImageDraw, ImageFilter

    rng = np.random.default_rng(seed)
    n = size_px
    px_per_m = n / FLOOR_TILE_M
    base = 160 + 14 * np.kron(rng.normal(0, 1, (n // 64, n // 64)), np.ones((64, 64)))  # trowel mottling
    img = Image.fromarray(np.clip(base, 0, 255).astype(np.uint8)).filter(ImageFilter.GaussianBlur(24))
    draw = ImageDraw.Draw(img)
    for _ in range(40):  # stains: oil and water, 10-50 cm
        r = px_per_m * float(rng.uniform(0.05, 0.25))
        x, y = rng.uniform(0, n, 2)
        draw.ellipse([x - r, y - r * rng.uniform(0.4, 1.0), x + r, y + r], fill=int(rng.uniform(95, 135)))
    for _ in range(14):  # tyre marks: dark arcs from pallet trucks
        x, y = rng.uniform(0, n, 2)
        r = px_per_m * float(rng.uniform(0.5, 2.0))
        a0 = float(rng.uniform(0, 360))
        draw.arc([x - r, y - r, x + r, y + r], a0, a0 + float(rng.uniform(20, 70)), fill=70, width=int(px_per_m * 0.06))
    for _ in range(25):  # hairline cracks: random walks
        p = rng.uniform(0, n, 2)
        pts = [tuple(p)]
        heading = rng.uniform(0, 2 * np.pi)
        for _ in range(int(rng.integers(5, 15))):
            heading += rng.normal(0, 0.5)
            p = p + px_per_m * 0.05 * np.array([np.cos(heading), np.sin(heading)])
            pts.append(tuple(p))
        draw.line(pts, fill=60, width=2)
    for _ in range(3500):  # aggregate specks, 1-3 cm, light and dark
        r = px_per_m * float(rng.uniform(0.005, 0.015))
        x, y = rng.uniform(0, n, 2)
        draw.ellipse([x - r, y - r, x + r, y + r], fill=int(rng.choice([55, 85, 210, 235])))
    joint = max(2, int(px_per_m * 0.006))  # saw-cut joints: the tile edges
    draw.rectangle([0, 0, n - 1, joint], fill=50)
    draw.rectangle([0, 0, joint, n - 1], fill=50)
    out = np.clip(np.asarray(img, float) + rng.normal(0, 6, (n, n)), 0, 255).astype(np.uint8)
    rgb = np.stack([out, out, (out * 0.97).astype(np.uint8)], axis=-1)
    Image.fromarray(rgb).save(path)
    return path


def _barcode(draw, x: int, y: int, w: int, h: int, rng) -> None:
    u = 0
    while u < w:
        bw = int(rng.integers(1, 4))
        if rng.random() < 0.55:
            draw.rectangle([x + u, y, x + u + bw - 1, y + h], fill=(15, 15, 15))
        u += bw


def _label(draw, x: int, y: int, w: int, h: int, rng) -> None:
    """A white shipping label: lines of 'text' and a barcode."""
    draw.rectangle([x, y, x + w, y + h], fill=(242, 242, 238), outline=(150, 150, 150))
    ty = y + 5
    while ty < y + h * 0.55:
        draw.rectangle([x + 6, ty, x + 6 + int(rng.uniform(0.3, 0.85) * (w - 12)), ty + 3], fill=(40, 40, 40))
        ty += 8
    _barcode(draw, x + 6, int(y + h * 0.6), w - 12, int(h * 0.3), rng)


def carton_texture(rgb, seed: int, size: int = STOCK_PX) -> np.ndarray:
    """A face of a cardboard carton: fibres, the tape across it, a shipping label, printed marks."""
    from PIL import Image, ImageDraw

    rng = np.random.default_rng(seed)
    base = np.array(rgb, float) * 255
    fib = rng.normal(0, 7, (size, size)) + 6 * np.sin(np.arange(size) * 2 * np.pi / 5)[None, :]  # corrugation
    img = np.clip(base[None, None, :] + fib[..., None], 0, 255).astype(np.uint8)
    im = Image.fromarray(img)
    d = ImageDraw.Draw(im)
    tape = tuple(int(c) for c in np.clip(base * 1.12 + 10, 0, 255))  # brown tape, a little glossier
    t = int(size * 0.07)
    d.rectangle([0, size // 2 - t, size, size // 2 + t], fill=tape)
    lw, lh = int(size * rng.uniform(0.3, 0.42)), int(size * rng.uniform(0.2, 0.3))
    lx, ly = int(rng.uniform(0.05, 0.9) * (size - lw)), int(rng.uniform(0.58, 0.95) * (size - lh))
    _label(d, lx, ly, lw, lh, rng)
    for _ in range(int(rng.integers(2, 5))):  # printed marks: arrows, logos, handling symbols
        x, y = int(rng.uniform(0.05, 0.75) * size), int(rng.uniform(0.05, 0.3) * size)
        s = int(rng.uniform(0.06, 0.14) * size)
        ink = (35, 30, 28) if rng.random() < 0.7 else (150, 30, 25)
        if rng.random() < 0.5:
            d.polygon([(x, y + s), (x + s // 2, y), (x + s, y + s)], outline=ink, width=3)
        else:
            d.rectangle([x, y, x + int(1.6 * s), y + s // 2], fill=ink)
    return np.asarray(im)


def tote_texture(rgb, seed: int, size: int = STOCK_PX) -> np.ndarray:
    """A face of a plastic tote: moulded ribs, a darker rim and a label card."""
    from PIL import Image, ImageDraw

    rng = np.random.default_rng(seed)
    base = np.array(rgb, float) * 255
    img = np.clip(base[None, None, :] + rng.normal(0, 3, (size, size, 1)), 0, 255).astype(np.uint8)
    im = Image.fromarray(img)
    d = ImageDraw.Draw(im)
    dark = tuple(int(c) for c in base * 0.65)
    d.rectangle([0, 0, size, int(size * 0.12)], fill=dark)  # the rim
    for x in range(int(size * 0.1), size, int(size * 0.12)):  # ribs
        d.rectangle([x, int(size * 0.15), x + 4, size], fill=dark)
    _label(d, int(size * 0.3), int(size * 0.35), int(size * 0.4), int(size * 0.22), rng)
    return np.asarray(im)


def stock_textures(seed: int = 0) -> dict[str, np.ndarray]:
    """{file name: RGB image} for every carton shade and tote colour (gazebo_world's palettes)."""
    from .gazebo_world import CARTON_RGBS, TOTE_RGBS

    out = {
        f"carton_{k}_{v}.png": carton_texture(c, seed * 1000 + 10 * k + v)
        for k, c in enumerate(CARTON_RGBS)
        for v in range(CARTON_VARIANTS)
    }
    out |= {
        f"tote_{k}_{v}.png": tote_texture(c, seed * 1000 + 500 + 10 * k + v)
        for k, c in enumerate(TOTE_RGBS)
        for v in range(TOTE_VARIANTS)
    }
    return out


def normal_map(height: np.ndarray, strength: float = 2.0) -> np.ndarray:
    """Tangent-space normal map (RGB uint8) from a height map (0..1), as renderers read them."""
    gy, gx = np.gradient(height.astype(float))
    n = np.stack([-gx * strength, gy * strength, np.ones_like(gx)], -1)
    n /= np.linalg.norm(n, axis=-1, keepdims=True)
    return ((n * 0.5 + 0.5) * 255 + 0.5).astype(np.uint8)


def write_isaac_textures(out: Path, floor_png: Path) -> dict[str, Path]:
    """The extra textures Isaac Sim's look uses (a normal map for the floor); returns their paths by name."""
    from PIL import Image

    out.mkdir(parents=True, exist_ok=True)
    files = {}
    if floor_png.exists():
        lum = np.asarray(Image.open(floor_png).convert("L"), float) / 255.0
        files["floor_normal"] = out / "floor_normal.png"
        Image.fromarray(normal_map(lum, 4.0), "RGB").save(files["floor_normal"])
    return files


def write_assets(model_dir: Path, seed: int = 0) -> list[str]:
    """Write the Gazebo model folder with the floor and stock textures; returns the stock textures' names."""
    from PIL import Image

    meshes = model_dir / "meshes"
    meshes.mkdir(parents=True, exist_ok=True)
    floor_texture(meshes / "floor.png", seed=seed)
    stock = stock_textures(seed)
    for name, img in stock.items():
        Image.fromarray(img).save(meshes / name)
    (model_dir / "model.config").write_text(
        f'<?xml version="1.0"?>\n<model>\n  <name>{MODEL}</name>\n  <version>1.0</version>\n'
        '  <sdf version="1.9">model.sdf</sdf>\n  <description>Procedural floor and stock textures for the'
        " rowpilot warehouse (referenced by the world).</description>\n</model>\n"
    )
    (model_dir / "model.sdf").write_text(
        f'<?xml version="1.0"?>\n<sdf version="1.9">\n  <model name="{MODEL}"><static>true</static>'
        '<link name="link"/></model>\n</sdf>\n'
    )
    return sorted(stock)
