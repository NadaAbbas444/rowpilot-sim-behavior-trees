import math
import re

import numpy as np
import pytest

from rowpilot.airframe import MAX_ROTOR_SPEED, quad_sdf, vehicle
from rowpilot.cad_import import read_stl, simplify, write_stl
from rowpilot.sensors import D435i
from tests.made_up_quad import QUAD


def test_quad_has_four_rotors_driven_by_ardupilot():
    sdf = quad_sdf(QUAD, "quad")
    assert sdf.count("gz::sim::systems::LiftDrag") == 8  # two blades per rotor
    assert sdf.count("ApplyJointForce") == 4
    channels = sorted(int(c) for c in re.findall(r'<control channel="(\d)">', sdf))
    assert channels == [0, 1, 2, 3]
    assert "<imuName>imu_link::imu_sensor</imuName>" in sdf
    assert "<uri>model://quad/meshes/body.stl</uri>" in sdf


def test_quad_x_motor_order_and_spin():
    """ArduCopter quad X: 1 front right CCW, 2 back left CCW, 3 front left CW, 4 back right CW."""
    by_channel = {r.channel: r for r in QUAD.rotors}
    expect = {0: (1, -1, True), 1: (-1, 1, True), 2: (1, 1, False), 3: (-1, -1, False)}
    for ch, (sx, sy, ccw) in expect.items():
        r = by_channel[ch]
        assert (math.copysign(1, r.xyz[0]), math.copysign(1, r.xyz[1]), r.ccw) == (sx, sy, ccw)


def test_rotor_thrust_and_hover():
    ff = QUAD
    v = MAX_ROTOR_SPEED * ff.blade_cp
    full = 2 * 0.5 * 1.2041 * v * v * ff.blade_area * ff.blade_cl
    assert full == pytest.approx(ff.max_thrust_n)
    assert ff.total_mass == pytest.approx(1.0)
    assert 0.3 * MAX_ROTOR_SPEED < ff.hover_speed() < 0.7 * MAX_ROTOR_SPEED


def test_iris_flies_with_its_stereo_camera():
    v = vehicle("iris")  # from robots/iris/robot.yaml: anyone can fly it (no private files)
    assert v.model == "rp_iris" and isinstance(v.rig.stereo, D435i)
    assert v.rig.stereo.tilt_deg == 15.0 and v.board == "pc"


def test_simplify_keeps_the_shape(tmp_path):
    # a finely tessellated 10 cm square plate (2 x 400 x 400 triangles)
    n, s = 400, 0.1
    g = np.linspace(0, s, n + 1)
    tris = []
    for i in range(n):
        for j in range(n):
            a, b, c, d = (g[i], g[j]), (g[i + 1], g[j]), (g[i + 1], g[j + 1]), (g[i], g[j + 1])
            tris += [[(*a, 0), (*b, 0), (*c, 0)], [(*a, 0), (*c, 0), (*d, 0)]]
    tris = np.array(tris)
    small = simplify(tris, 0.005)
    assert len(small) < len(tris) / 50
    lo, hi = small.reshape(-1, 3).min(0), small.reshape(-1, 3).max(0)
    assert np.allclose(lo[:2], 0, atol=0.003) and np.allclose(hi[:2], s, atol=0.003)
    write_stl(tmp_path / "plate.stl", small)
    assert np.allclose(read_stl(tmp_path / "plate.stl"), small, atol=1e-6)


def test_depth_view_colours_near_blue_far_red_and_missing_black():
    from rowpilot.depth_view import colourise

    d = np.array([[0.3, 6.0, np.inf, 0.0]], dtype=np.float32)
    rgb = colourise(d)
    assert rgb.shape == (1, 4, 3) and rgb.dtype == np.uint8
    assert rgb[0, 0, 2] == 255 and rgb[0, 0, 0] == 0  # near: blue
    assert rgb[0, 1, 0] == 255 and rgb[0, 1, 2] == 0  # far: red
    assert (rgb[0, 2:] == 0).all()  # no depth: black
