"""Things sticking out of the shelves (rowpilot/overhang.py): the same ones in every simulator."""

import math
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from rowpilot.gazebo_world import make_world
from rowpilot.layout import WarehouseLayout
from rowpilot.overhang import overhangs
from rowpilot.scenario import ScenarioError, from_dict
from rowpilot.sim import SimVehicle
from tests.test_gazebo_world import TEMPLATE

LIGHT = WarehouseLayout(n_lanes=3, overhang="light")
HEAVY = WarehouseLayout(n_lanes=3, overhang="heavy")


def test_none_by_default_and_more_when_heavy():
    assert overhangs(WarehouseLayout()) == []
    light, heavy = overhangs(LIGHT), overhangs(HEAVY)
    assert 0 < len(light) < len(heavy)
    assert overhangs(LIGHT) == light  # seeded by the layout: every simulator gets the same ones
    with pytest.raises(ValueError):
        WarehouseLayout(overhang="lots")


def test_things_stick_into_lanes_only_and_none_below_1_85_m():
    ov = overhangs(HEAVY)
    assert all(0 <= o.lane < HEAVY.n_lanes for o in ov)  # never from the outer faces, into the walls
    assert all(0 < o.x < HEAVY.row_length and 0.2 <= o.reach <= 0.6 for o in ov)
    assert all(o.z_low < o.z_top <= HEAVY.rack_height for o in ov)
    tops, droops = [o for o in ov if o.kind == "top"], [o for o in ov if o.kind == "droop"]
    assert tops and droops
    assert min(o.z_low for o in tops) > 1.85  # above a drone at 1.5 m
    assert all(1.85 <= o.z_low <= 2.0 for o in droops)  # lower, but never below 1.85 m


def test_nothing_in_the_world_hangs_below_1_85_m():
    world = ET.fromstring(make_world(HEAVY, TEMPLATE, textured=True)).find("world")
    for m in world.findall("model"):
        for v in m.findall("link/visual"):
            if v.get("name").startswith("overhang_"):
                z = float(v.find("pose").text.split()[2])
                h = float(v.find("geometry/box/size").text.split()[2])
                assert z - h / 2 >= 1.85 - 1e-3


def test_world_draws_them_on_the_aisle_side_of_each_rack():
    for textured in (False, True):
        world = ET.fromstring(make_world(HEAVY, TEMPLATE, textured=textured)).find("world")
        vis = [
            v
            for m in world.findall("model")
            if m.get("name").startswith("rack_")
            for v in m.findall("link/visual")
            if v.get("name").startswith("overhang_")
        ]
        assert len(vis) == len(overhangs(HEAVY))
        assert all(v.find("geometry/box") is not None for v in vis)  # cartons and straps
    # nothing sticks out without the setting
    assert "overhang_" not in make_world(WarehouseLayout(n_lanes=3), TEMPLATE, textured=True)


def test_python_sim_sees_hanging_things_only_flying_at_their_height():
    droop = next(o for o in overhangs(HEAVY) if o.kind == "droop")
    face = HEAVY.rack_centers_y()[droop.row] + droop.side * HEAVY.rack_depth / 2
    y = face + droop.side * droop.reach / 2  # a ray along the lane, halfway between the face and the tip
    x0, ahead = droop.x - 1.5, np.array([0.0])
    sim, clear = SimVehicle(HEAVY), SimVehicle(WarehouseLayout(n_lanes=3))
    sim.z = clear.z = droop.z_low + 0.2
    assert sim._overhang_hits(x0, y, ahead)[0] == pytest.approx(1.5, abs=1e-6)
    assert math.isinf(clear._overhang_hits(x0, y, ahead)[0])
    sim.z = droop.z_low - 0.5  # below its tip
    assert math.isinf(sim._overhang_hits(x0, y, ahead)[0])
    sim.z = droop.z_low - 0.25  # the mission's obstacle check looks 0.3 m above the drone, as in Gazebo
    assert math.isinf(sim._overhang_hits(x0, y, ahead)[0])
    assert sim._overhang_hits(x0, y, ahead, above=0.3)[0] == pytest.approx(1.5, abs=1e-6)
    sim.z = droop.z_low + 0.2  # past it along the lane, nothing (unless another one hangs there)
    others = [o for o in overhangs(HEAVY) if o is not droop and o.row == droop.row and o.side == droop.side]
    if not any(droop.x < o.x < droop.x + 3 for o in others):
        assert math.isinf(sim._overhang_hits(droop.x + 0.1, y, ahead)[0])


def test_scenario_warehouse_overhang():
    sc = from_dict({"warehouse": {"lanes": 2, "overhang": "light"}})
    assert sc.layout.overhang == "light"
    assert sc.warehouse_args()[-2:] == ["--overhang", "light"]
    assert sc.to_dict()["warehouse"]["overhang"] == "light"
    assert "--overhang" not in from_dict({}).warehouse_args()
    with pytest.raises(ScenarioError, match="overhang"):
        from_dict({"warehouse": {"overhang": "lots"}})


@pytest.mark.parametrize("seed", [0, 1, 2])
@pytest.mark.parametrize("overhang", ["light", "heavy"])
def test_at_1_5_m_the_drone_flies_under_them(seed, overhang):
    from rowpilot.runner import RunConfig, run_mission
    from rowpilot.sim import SimConfig

    lay = WarehouseLayout(n_lanes=3, row_length=15.0, overhang=overhang)
    r = run_mission(RunConfig(layout=lay, sim=SimConfig(seed=seed)))
    assert r.outcome == "completed" and r.lanes_completed == [0, 1, 2]
    assert r.obstacle_stops == 0  # nothing hangs within the obstacle check's 0.3 m above the drone
