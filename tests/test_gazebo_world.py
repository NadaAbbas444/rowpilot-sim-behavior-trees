import xml.etree.ElementTree as ET

import numpy as np
import pytest

from rowpilot.gazebo_world import make_world, shelf_levels, spawn_pose
from rowpilot.layout import WarehouseLayout
from rowpilot.warehouse_assets import CARTON_VARIANTS, write_assets

TEMPLATE = """<?xml version="1.0" encoding="UTF-8"?>
<sdf version="1.9">
  <world name="default">
    <physics type="ode"><max_step_size>0.004</max_step_size></physics>
    <model name="ground_plane"><static>true</static></model>
  </world>
</sdf>
"""
LAY = WarehouseLayout(n_lanes=4)


def models(world, prefix):
    return [m for m in world.findall("model") if m.get("name").startswith(prefix)]


@pytest.mark.parametrize("textured", [False, True])
def test_racks_match_the_layout(textured):
    world = ET.fromstring(make_world(LAY, TEMPLATE, textured=textured)).find("world")
    assert world.get("name") == "warehouse"
    assert world.find("physics") is not None  # PX4's physics and plugins are kept
    racks = models(world, "rack_")
    assert len(racks) == LAY.n_lanes + 1
    for m, cy in zip(racks, LAY.rack_centers_y(), strict=True):
        assert float(m.find("pose").text.split()[1]) == pytest.approx(cy, abs=1e-3)
        size = list(map(float, m.find("link/collision/geometry/box/size").text.split()))
        assert size == pytest.approx([LAY.row_length, LAY.rack_depth, LAY.rack_height], abs=1e-3)
        names = [v.get("name") for v in m.findall("link/visual")]
        assert sum(n.startswith("deck_") for n in names) == len(shelf_levels(LAY))
        assert sum(n.startswith("item_") for n in names) > 20  # stock on the shelves
        assert not any(v.find("geometry/mesh") is not None for v in m.findall("link/visual"))


def test_a_guide_line_in_every_aisle_and_the_stock_stays_in_its_rack():
    world = ET.fromstring(make_world(LAY, TEMPLATE)).find("world")
    lines = models(world, "guide_line_")
    assert len(lines) == LAY.n_lanes and all(m.find("link/collision") is None for m in lines)  # paint
    for rack in models(world, "rack_"):
        for v in rack.findall("link/visual"):
            x, y, z = map(float, v.find("pose").text.split()[:3])
            sx, sy, sz = map(float, v.find("geometry/box/size").text.split())
            assert -0.05 <= x - sx / 2 and x + sx / 2 <= LAY.row_length + 0.05
            assert abs(y) + sy / 2 <= LAY.rack_depth / 2 + 1e-3
            assert z + sz / 2 <= LAY.rack_height + 1e-3


def test_the_warehouse_has_walls_and_a_shadowless_roof():
    world = ET.fromstring(make_world(LAY, TEMPLATE)).find("world")
    (walls,) = models(world, "walls")
    assert walls.findall("link/collision")
    (roof,) = models(world, "roof")
    assert roof.find("link/visual/cast_shadows").text == "false" and roof.find("link/collision") is None


LIT = TEMPLATE.replace(
    '<world name="default">',
    '<world name="default"><scene><ambient>0.6 0.6 0.6</ambient></scene>'
    '<light type="directional" name="sun"><cast_shadows>true</cast_shadows></light>',
)


def test_textured_stock_and_indoor_light():
    world = ET.fromstring(make_world(LAY, LIT, textured=True)).find("world")
    maps = [v.text for v in world.iter("albedo_map")]
    assert any(m.endswith("floor.png") for m in maps)
    stock = {m.rsplit("/", 1)[1] for m in maps if "carton" in m or "tote" in m}
    assert len(stock) > 10 and any(f"_{CARTON_VARIANTS - 1}.png" in m for m in stock)  # every variant used
    assert world.find("scene/ambient").text == "0.85 0.85 0.85"
    assert world.find("light/cast_shadows").text == "false"  # no sun shadows under the roof


def test_write_assets(tmp_path):
    from PIL import Image

    names = write_assets(tmp_path / "warehouse_assets")
    meshes = tmp_path / "warehouse_assets" / "meshes"
    assert (meshes / "floor.png").stat().st_size > 100_000
    assert names and all((meshes / n).is_file() for n in names)
    world = ET.fromstring(make_world(LAY, TEMPLATE, textured=True)).find("world")
    used = {v.text.rsplit("/", 1)[1] for v in world.iter("albedo_map")} - {"floor.png"}
    assert used <= set(names)  # every texture the world names is written
    img = Image.open(meshes / names[0])
    pixels = np.asarray(img.convert("RGB")).reshape(-1, 3)
    assert img.size == (256, 256) and len(np.unique(pixels, axis=0)) > 100  # printed, not a flat colour


def test_rejects_non_world_template():
    with pytest.raises(ValueError):
        make_world(WarehouseLayout(), "<sdf/>")


def test_spawn_pose_is_home():
    assert spawn_pose(WarehouseLayout()) == "-2.5,0.0,0.25,0,0,0"
