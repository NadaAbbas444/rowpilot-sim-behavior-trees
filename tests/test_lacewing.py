"""The Lacewing is generated from its CAD, which is not public: these tests use a made-up export with the same
layout (sw_urdf_exporter: front props at -y, Y-up body inertia), never the real one."""

import json
import math
import subprocess
from pathlib import Path

import numpy as np
import pytest

from rowpilot.cad_import import write_stl
from rowpilot.lacewing import CadMissing, find_cad, install, lacewing_vehicle
from rowpilot.sensors import OV9281Stereo

REPO = Path(__file__).resolve().parent.parent


def box_tris(lo, hi):
    (x0, y0, z0), (x1, y1, z1) = lo, hi
    c = np.array([[x, y, z] for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)])
    faces = [
        (0, 1, 3),
        (0, 3, 2),
        (4, 6, 7),
        (4, 7, 5),
        (0, 4, 5),
        (0, 5, 1),
        (2, 3, 7),
        (2, 7, 6),
        (0, 2, 6),
        (0, 6, 4),
        (1, 5, 7),
        (1, 7, 3),
    ]
    return c[np.array(faces)]


def fake_cad(folder: Path) -> Path:
    """A made-up quad in the exporter's layout: 0.3 x 0.2 m body (long along y), props at (+-0.08, +-0.12)."""
    (folder / "meshes").mkdir(parents=True)
    (folder / "urdf").mkdir()
    write_stl(folder / "meshes" / "base_link.STL", box_tris((-0.1, -0.15, 0.0), (0.1, 0.15, 0.05)))
    for name in ("Front_Right", "Front_Left", "Back_Right", "Back_Left"):
        write_stl(folder / "meshes" / f"{name}.STL", box_tris((-0.06, 0.0, -0.06), (0.06, 0.005, 0.06)))
    props = {  # link: (x, y, CCW)
        "Front_Right": (-0.08, -0.12, True),
        "Back_Left": (0.08, 0.12, True),
        "Front_Left": (0.08, -0.12, False),
        "Back_Right": (-0.08, 0.12, False),
    }
    links = joints = ""
    for name, (x, y, _) in props.items():
        links += (
            f'<link name="{name}"><inertial><origin xyz="0 0.004 0" rpy="0 0 0"/><mass value="0.005"/>'
            '<inertia ixx="2e-6" ixy="0" ixz="0" iyy="4e-6" iyz="0" izz="2e-6"/></inertial></link>\n'
        )
        joints += (
            f'<joint name="{name}_motor" type="continuous"><origin xyz="{x} {y} 0.03" rpy="1.5708 0 0"/>'
            f'<parent link="base_link"/><child link="{name}"/><axis xyz="0 1 0"/></joint>\n'
        )
    # body inertia as the exporter writes a Y-up part: the vertical moment lands in iyy
    (folder / "urdf" / "Fake.urdf").write_text(
        '<robot name="Fake"><link name="base_link"><inertial><origin xyz="0 0.002 0.02" rpy="0 0 0"/>'
        '<mass value="0.3"/><inertia ixx="0.0008" ixy="0" ixz="0" iyy="0.0013" iyz="0" izz="0.0005"/></inertial>'
        '<visual><material name=""><color rgba="0.9 0.3 0.2 1"/></material></visual></link>\n'
        + links
        + joints
        + "</robot>"
    )
    rows = ["Link Name,Part"] + [f"{n},HQProp_5inch_{'CCW' if ccw else 'CW'}-1" for n, (_, _, ccw) in props.items()]
    (folder / "urdf" / "Fake.csv").write_text("\n".join(rows) + "\n")
    return folder


@pytest.fixture
def lacewing(tmp_path):
    cad = fake_cad(tmp_path / "cad")
    info = install(tmp_path / "gz", cad)
    return tmp_path / "gz", json.loads(info.read_text())


def test_generates_the_models_from_the_cad(lacewing):
    gz, data = lacewing
    for f in (
        "lacewing/model.sdf",
        "rp_lacewing/model.sdf",
        "lacewing/meshes/body.stl",
        "lacewing/meshes/prop_front_left.stl",
    ):
        assert (gz / "models" / f).is_file()
    assert "Mohamed Keshk" in (gz / "models" / "rp_lacewing" / "model.config").read_text()
    assert data["quad"]["mass"] + 4 * data["quad"]["prop_mass"] == pytest.approx(1.0)


def test_cad_axes_turned_to_x_forward_and_quad_x_motor_order(lacewing):
    _, data = lacewing
    rotors = {r["channel"]: r for r in data["quad"]["rotors"]}
    expect = {0: (1, -1, True), 1: (-1, 1, True), 2: (1, 1, False), 3: (-1, -1, False)}  # front right CCW, ...
    for ch, (sx, sy, ccw) in expect.items():
        x, y, _ = rotors[ch]["xyz"]
        assert (math.copysign(1, x), math.copysign(1, y), rotors[ch]["ccw"]) == (sx, sy, ccw)
        assert abs(x) == pytest.approx(0.12) and abs(y) == pytest.approx(0.08)
    sx, sy, _ = data["quad"]["size"]
    assert sx == pytest.approx(0.3) and sy == pytest.approx(0.2)  # long along x now


def test_y_up_body_inertia_is_corrected(lacewing):
    _, data = lacewing
    ixx, iyy, izz = data["quad"]["inertia"]
    assert izz > max(ixx, iyy)  # a flat body: the vertical moment is the largest
    assert data["quad"]["com"][2] == pytest.approx(0.002, abs=1e-6)  # the swapped height, battery added at it


def test_without_a_sensor_file_the_stereo_camera_is_guessed_at_the_front(lacewing):
    gz, _ = lacewing
    v = lacewing_vehicle(gz)
    assert v.model == "rp_lacewing" and v.frame_parm == "lacewing.parm"
    assert v.rig.stereo.mount_x == pytest.approx(0.15 - 0.0125) and v.rig.stereo.tilt_deg == 30.0
    assert v.rig.picam is None and not v.rig.camera_imu  # no side camera, no camera IMU
    assert v.board == "cubie_a7z" and v.fc_imu_xyz == pytest.approx(lacewing[1]["quad"]["com"])


def test_sensors_from_the_private_sensor_file(tmp_path):
    cad = fake_cad(tmp_path / "cad")
    (cad / "sensors.json").write_text(
        json.dumps(
            {
                "stereo": {
                    "x": 0.08,
                    "z": 0.02,
                    "baseline": 0.06,
                    "tilt_deg": 30.0,
                    "width": 800,
                    "height": 600,
                    "hfov_deg": 90.0,
                    "rate_hz": 20.0,
                },
                "flow": {"x": -0.05, "y": 0.01, "z": 0.003},
            }
        )
    )
    gz = tmp_path / "gz"
    install(gz, cad)
    cam = lacewing_vehicle(gz).rig.stereo
    assert isinstance(cam, OV9281Stereo)
    assert (cam.mount_x, cam.mount_z, cam.baseline) == (0.08, 0.02, 0.06)  # where: from the file
    assert (cam.ir_size, cam.hfov_deg, cam.ir_rate) == ((1280, 800), 110.0, 30.0)  # what: the OV9281's spec
    sdf = (gz / "models" / "rp_lacewing" / "model.sdf").read_text()
    assert 'name="d435i"' not in sdf and 'name="picam"' not in sdf  # its cameras are in the body mesh
    assert 'name="left"' in sdf and 'name="right"' in sdf
    assert 'name="depth"' not in sdf and "d435i_imu" not in sdf and "infra1" not in sdf  # no depth, no camera IMU
    config = (gz / "models" / "rp_lacewing" / "model.config").read_text()
    assert "OV9281" in config and "PMW3901" in config and "RealSense" not in config and "Pi Camera" not in config
    parm = (gz / "lacewing_sensors.parm").read_text()
    assert "FLOW_POS_X -0.0500" in parm and "FLOW_POS_Y -0.0100" in parm and "RNGFND1_POS_Z -0.0030" in parm  # FRD
    imucam = (gz / "openvins_lacewing" / "kalibr_imucam_chain.yaml").read_text()
    assert "resolution: [1280, 800]" in imucam and "/rp_lacewing/left" in imucam  # its own cameras
    imu = (gz / "openvins_lacewing" / "kalibr_imu_chain.yaml").read_text()
    assert "/rp_lacewing/fc_imu" in imu  # the flight controller's IMU


def test_a_prop_spinning_the_wrong_way_is_refused(tmp_path):
    cad = fake_cad(tmp_path / "cad")
    csv = cad / "urdf" / "Fake.csv"
    csv.write_text(csv.read_text().replace("Front_Right,HQProp_5inch_CCW", "Front_Right,HQProp_5inch_CW"))
    with pytest.raises(ValueError, match="Front_Right"):
        install(tmp_path / "gz", cad)


def test_props_out_is_quad_x_reversed(tmp_path):
    cad = fake_cad(tmp_path / "cad")
    rows = ["Link Name,SW Components"] + [  # every prop the other way, named as a SolidWorks part
        f"{n},Gemfan Hurricane 51466 {d}-1"
        for n, d in (("Front_Right", "CW"), ("Back_Left", "CW"), ("Front_Left", "CCW"), ("Back_Right", "CCW"))
    ]
    (cad / "urdf" / "Fake.csv").write_text("\n".join(rows) + "\n")
    gz = tmp_path / "gz"
    info = json.loads(install(gz, cad).read_text())
    rotors = {r["channel"]: r for r in info["quad"]["rotors"]}
    # BetaFlightXReversed: motor 1 back right CCW, 2 front right CW, 3 back left CW, 4 front left CCW
    expect = {0: (-1, -1, True), 1: (1, -1, False), 2: (-1, 1, False), 3: (1, 1, True)}
    for ch, (sx, sy, ccw) in expect.items():
        x, y, _ = rotors[ch]["xyz"]
        assert (math.copysign(1, x), math.copysign(1, y), rotors[ch]["ccw"]) == (sx, sy, ccw)
    assert "FRAME_TYPE 18" in (gz / "lacewing_sensors.parm").read_text()


def test_quad_x_frame_type_is_written(lacewing):
    gz, _ = lacewing
    assert "FRAME_TYPE 1 " in (gz / "lacewing_sensors.parm").read_text()


def test_roll_and_pitch_moments_follow_the_rotor_layout(lacewing):
    _, data = lacewing
    ixx, iyy, izz = data["quad"]["inertia"]
    assert ixx < iyy < izz  # rotors spread further along x (0.12) than y (0.08): pitch is the harder axis


def _fake_gltf(folder: Path) -> None:
    """A SolidWorks-like glTF (Y up, front +z, left +x): two cameras whose lenses stand out along their -y,
    tilted 40 deg down; the flow sensor and the rangefinder underneath."""
    import math as m

    a = m.radians(-50.0)  # about x: the lens (-y) then points forward and 40 deg down
    q_cam = [m.sin(a / 2), 0.0, 0.0, m.cos(a / 2)]
    box = {
        "lens": ([-0.0125, -0.018, -0.012], [0.0125, 0.001, 0.012]),
        "chip": ([-0.007, -0.005, -0.003], [0.007, 0.005, 0.002]),
    }
    parts = [
        ("ov9281_110-1", [0.025, 0.02, 0.06], q_cam, "lens"),
        ("ov9281_110-2", [-0.025, 0.02, 0.06], q_cam, "lens"),
        ("holybro_pmw3901-1", [0.04, 0.004, 0.04], [0, 0, 0, 1], "chip"),
        ("tof_laser_range_sensor_mini-1", [-0.04, 0.005, 0.04], [0, 0, 0, 1], "chip"),
    ]
    acc, meshes, nodes = [], [], []
    for i, (name, t, q, kind) in enumerate(parts):
        lo, hi = box[kind]
        acc.append({"componentType": 5126, "count": 8, "type": "VEC3", "min": lo, "max": hi})
        meshes.append({"primitives": [{"attributes": {"POSITION": i}}]})
        nodes.append({"name": name, "mesh": i, "translation": t, "rotation": q})
    nodes.append({"name": "My Drone", "children": list(range(len(parts)))})
    g = {"scene": 0, "scenes": [{"nodes": [len(parts)]}], "nodes": nodes, "meshes": meshes, "accessors": acc}
    (folder / "gltf").mkdir()
    (folder / "gltf" / "Fake.gltf").write_text(json.dumps(g))


def test_sensor_positions_from_the_gltf(tmp_path):
    from rowpilot.lacewing import gltf_sensors

    cad = fake_cad(tmp_path / "cad")
    _fake_gltf(cad)
    s = gltf_sensors(cad)
    st = s["stereo"]
    assert st["baseline"] == pytest.approx(0.05) and st["tilt_deg"] == pytest.approx(40.0)
    assert st["y_offset"] == pytest.approx(0.0, abs=1e-9)
    # the lens front: 18 mm out along the tilted lens axis from the part's origin
    assert st["x"] == pytest.approx(0.06 + 0.018 * math.cos(math.radians(40)), abs=1e-6)
    assert st["z"] == pytest.approx(0.02 - 0.018 * math.sin(math.radians(40)), abs=1e-6)
    assert s["flow"] == pytest.approx({"x": 0.0395, "y": 0.04, "z": 0.004})  # left, underneath (box centre)
    assert s["rangefinder"] == pytest.approx({"x": 0.0395, "y": -0.04, "z": 0.005})  # right
    gz = tmp_path / "gz"
    install(gz, cad)
    cam = lacewing_vehicle(gz).rig.stereo
    assert cam.tilt_deg == pytest.approx(40.0)
    parm = (gz / "lacewing_sensors.parm").read_text()
    assert "FLOW_POS_Y -0.0400" in parm and "RNGFND1_POS_Y 0.0400" in parm  # FRD: left is -y


def test_without_the_cad_it_says_whom_to_ask(tmp_path, monkeypatch):
    monkeypatch.setenv("LACEWING_CAD", str(tmp_path / "nothing"))
    with pytest.raises(CadMissing, match="Mohamed Keshk"):
        find_cad()
    with pytest.raises(CadMissing):
        lacewing_vehicle(tmp_path / "gz")


@pytest.mark.skipif(not (REPO / ".git").exists(), reason="not a git checkout (e.g. the Docker image)")
def test_the_private_folder_is_never_committed():
    out = subprocess.run(["git", "check-ignore", "-q", "private/lacewing/urdf/x.urdf"], cwd=REPO)
    assert out.returncode == 0


def _gltf_with_tofs(folder: Path) -> None:
    """Two VL53L8 breakout boards (their thin axis glTF z, body x) on mounts behind them: the left one facing
    straight ahead, the right one turned 20 deg outward (right) about the vertical."""
    import math as m

    th = m.radians(-20.0)  # about the glTF y axis (body z): the board's normal turns to the right
    q_right = [0.0, m.sin(th / 2), 0.0, m.cos(th / 2)]
    board = ([0.0, 0.0, -0.002], [0.0114, 0.0195, 0.002])  # origin at a corner, centred in thickness
    mount = ([0.0, 0.0, -0.01], [0.0114, 0.0195, -0.002])  # behind the board
    parts = [
        ("VL53L8-2", [0.06, 0.05, 0.14], [0, 0, 0, 1], board),
        ("MirrorVL53L8 mount-3", [0.06, 0.05, 0.14], [0, 0, 0, 1], mount),
        ("VL53L8-1", [-0.07, 0.05, 0.14], q_right, board),
        ("VL53L8 mount-1", [-0.07, 0.05, 0.14], q_right, mount),
    ]
    acc, meshes, nodes = [], [], []
    for i, (name, t, q, (lo, hi)) in enumerate(parts):
        acc.append({"componentType": 5126, "count": 8, "type": "VEC3", "min": lo, "max": hi})
        meshes.append({"primitives": [{"attributes": {"POSITION": i}}]})
        nodes.append({"name": name, "mesh": i, "translation": t, "rotation": q})
    nodes.append({"name": "My Drone", "children": list(range(len(parts)))})
    g = {"scene": 0, "scenes": [{"nodes": [len(parts)]}], "nodes": nodes, "meshes": meshes, "accessors": acc}
    (folder / "gltf").mkdir()
    (folder / "gltf" / "Fake.gltf").write_text(json.dumps(g))


def test_time_of_flight_sensors_from_the_gltf(tmp_path):
    """Each VL53L8 looks out of its board's face, away from its mount, as the design has it."""
    from rowpilot.lacewing import gltf_sensors

    cad = fake_cad(tmp_path / "cad")
    _gltf_with_tofs(cad)
    left, right = gltf_sensors(cad)["tofs"]
    assert (left["name"], right["name"]) == ("tof_left", "tof_right")
    assert left["pitch"] == pytest.approx(0.0, abs=1e-9) and left["yaw"] == pytest.approx(0.0, abs=1e-9)
    assert right["yaw"] == pytest.approx(math.radians(-20.0)) and right["pitch"] == pytest.approx(0.0, abs=1e-9)
    # the face: the board's centre, half its thickness out along the normal (glTF z = body x)
    assert left["x"] == pytest.approx(0.142) and left["y"] == pytest.approx(0.06 + 0.0057)
    assert left["z"] == pytest.approx(0.05 + 0.00975)
    gz = tmp_path / "gz"
    install(gz, cad)
    tofs = lacewing_vehicle(gz).rig.tofs
    assert [t.name for t in tofs] == ["tof_left", "tof_right"] and tofs[0].pose[0] == pytest.approx(0.142)
    sdf = (gz / "models" / "rp_lacewing" / "model.sdf").read_text()
    assert '<sensor name="tof_left" type="gpu_lidar">' in sdf and "<topic>/rp_lacewing/tof_right</topic>" in sdf


def test_a_board_facing_away_from_its_mount(tmp_path):
    """With the mount on the other side, the same board looks the other way."""
    from rowpilot.lacewing import gltf_parts, tof_poses

    cad = fake_cad(tmp_path / "cad")
    _gltf_with_tofs(cad)
    parts = gltf_parts(cad / "gltf" / "Fake.gltf")
    R, t, lo, hi = parts["MirrorVL53L8 mount-3"]
    in_front = (R, t, lo + np.array([0, 0, 0.012]), hi + np.array([0, 0, 0.012]))
    (pose,) = tof_poses([parts["VL53L8-2"]], [in_front])
    assert abs(pose["yaw"]) == pytest.approx(math.pi)  # looking backwards
