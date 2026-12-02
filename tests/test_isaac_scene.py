import math
from pathlib import Path

import numpy as np

from rowpilot.gazebo_world import make_world
from rowpilot.isaac_scene import (
    camera_apertures,
    camera_matrix,
    look_for,
    mat_to_usd,
    pose_matrix,
    read_world,
    resolve_uri,
)
from rowpilot.layout import WarehouseLayout
from rowpilot.sensors import D435i

TEMPLATE = (Path(__file__).parent.parent / "ardupilot" / "world_template.sdf").read_text()


def test_reads_the_generated_warehouse_back():
    layout = WarehouseLayout(n_lanes=3)
    w = read_world(make_world(layout, TEMPLATE, vehicle="model://rp_lacewing"))
    assert w.name == "warehouse"
    ((uri, T),) = w.includes  # the drone is Isaac's to build, at the pose the world gives it
    assert uri == "model://rp_lacewing" and np.allclose(T[:2, 3], layout.home)
    rows = [s for s in w.colliders() if s.model.startswith("rack_")]
    assert len(rows) == layout.n_lanes + 1
    for s, cy in zip(sorted(rows, key=lambda s: s.T[1, 3]), layout.rack_centers_y(), strict=True):
        assert s.kind == "box"
        assert np.allclose(s.T[:3, 3], [layout.row_length / 2, cy, layout.rack_height / 2])
        assert np.allclose(s.size, [layout.row_length, layout.rack_depth, layout.rack_height], atol=1e-4)
    lines = [s for s in w.visuals() if s.model.startswith("guide_line_")]
    assert len(lines) == layout.n_lanes and lines[0].kind == "box"
    assert np.allclose(lines[0].T[:3, 3], [layout.row_length / 2, layout.lane_center_y(0), 0.0035], atol=1e-3)
    assert any(s.model == "ground_plane" and s.kind == "plane" for s in w.colliders())
    assert w.sun_direction == (-0.5, 0.1, -0.9)


def test_textured_world_has_printed_stock_and_a_floor_texture():
    w = read_world(make_world(WarehouseLayout(n_lanes=1), TEMPLATE, textured=True))
    assert not [s for s in w.visuals() if s.kind == "mesh"]  # racks and stock: boxes
    assert sum(s.model.startswith("rack_") and s.texture.endswith(".png") for s in w.visuals()) > 50
    assert any(s.texture.endswith("floor.png") for s in w.visuals())


def test_every_warehouse_part_gets_an_isaac_material():
    w = read_world(make_world(WarehouseLayout(n_lanes=2), TEMPLATE, textured=True))
    looks = {s.model.split("_")[0]: look_for(s, "floor_normal.png") for s in w.visuals() if s.kind != "mesh"}
    assert looks["guide"].name == "floor_paint"
    assert looks["floor"].name == "floor_concrete" and looks["floor"].get("normalmap_texture") == "floor_normal.png"
    racks = {look_for(s).name.split("_")[0] for s in w.visuals() if s.model.startswith("rack_")}
    assert racks == {"painted", "galvanised", "stock"}  # printed cartons and totes: "stock"
    plain = read_world(make_world(WarehouseLayout(n_lanes=2), TEMPLATE))
    racks = {look_for(s).name.split("_")[0] for s in plain.visuals() if s.model.startswith("rack_")}
    assert racks == {"painted", "galvanised", "plastic", "cardboard"}
    walls = {look_for(s).name for s in w.visuals() if s.model == "walls"}
    assert "concrete" in walls and any(n.startswith("wall_metal") for n in walls)


def test_pose_and_usd_matrix_conventions():
    T = pose_matrix("1 2 3 0 0 1.5707963")
    assert np.allclose(T[:3, :3] @ [1, 0, 0], [0, 1, 0], atol=1e-6)
    M = np.array(mat_to_usd(T))
    assert np.allclose(np.array([1, 0, 0, 1]) @ M, [1, 3, 3, 1], atol=1e-6)  # row vector times USD matrix


def test_usd_camera_looks_along_the_tilted_optical_axis():
    cam = D435i(tilt_deg=15.0).ir("left")
    T = camera_matrix(cam.pose)
    look = T[:3, :3] @ [0, 0, -1]
    up = T[:3, :3] @ [0, 1, 0]
    assert np.allclose(look, [math.cos(cam.pose[4]), 0, -math.sin(cam.pose[4])], atol=1e-9)
    assert up[2] > 0.9
    assert np.allclose(T[:3, 3], cam.pose[:3])
    h, v = camera_apertures(640, 480, 87.0, focal_mm=1.0)
    assert math.isclose(2 * math.degrees(math.atan(h / 2)), 87.0) and math.isclose(v / h, 0.75)


def test_model_uris_resolve_against_the_resource_folders(tmp_path):
    (tmp_path / "warehouse_assets" / "meshes").mkdir(parents=True)
    f = tmp_path / "warehouse_assets" / "meshes" / "floor.png"
    f.write_bytes(b"")
    assert resolve_uri("model://warehouse_assets/meshes/floor.png", [tmp_path / "x", tmp_path]) == f
    assert resolve_uri("model://nothing/here", [tmp_path]) is None
