"""Robot profiles: every drone the simulation flies comes from a robots/<name>/robot.yaml."""

import json
import subprocess
import sys
import textwrap
from pathlib import Path

import pytest

from rowpilot import robots
from rowpilot.airframe import vehicle
from rowpilot.sensors import D435i, OV9281Stereo

REPO = Path(__file__).resolve().parent.parent


def write(folder: Path, text: str) -> Path:
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "robot.yaml").write_text(textwrap.dedent(text))
    return folder


MINIMAL = """
    title: My drone
    model: rp_mine
    airframe: {uri: "model://my_airframe"}
    sensors:
      stereo: {type: stereo_pair, mount_x: 0.1, tilt_deg: 20, baseline: 0.06}
"""


def test_the_repositorys_drones_are_profiles():
    found = robots.profiles()
    assert set(found) == {"iris", "lacewing"}
    iris = found["iris"]
    assert iris.model == "rp_iris" and iris.board == "pc" and iris.simulators == ("gazebo",) and not iris.private
    assert isinstance(iris.rig.stereo, D435i) and iris.rig.stereo.tilt_deg == 15.0
    ap = Path("/ap")
    assert iris.param_files(Path("/gz"), ap) == [ap / "Tools/autotest/default_params/gazebo-iris.parm"]  # ArduPilot's
    lw = found["lacewing"]
    assert lw.private and lw.rig is None and set(lw.hooks) == {"check", "install", "vehicle"}
    assert lw.simulators == ("gazebo", "isaac")
    assert lw.param_files(Path("/gz"))[1] == Path("/gz/lacewing_sensors.parm")  # generated from its CAD


def test_nothing_private_in_the_lacewing_profile():
    """Its shape and sensor positions come from the CAD on the user's machine, never from the repository."""
    text = (REPO / "robots" / "lacewing" / "robot.yaml").read_text()
    assert "sensors:" not in text and "mount_x" not in text and "pose" not in text


def test_the_lacewing_is_offered_only_with_its_cad(monkeypatch, tmp_path):
    monkeypatch.setenv("LACEWING_CAD", str(tmp_path / "nowhere"))
    lw = robots.profile("lacewing")
    assert "not public" in lw.unavailable()
    assert robots.profile("iris").unavailable() is None
    gz = tmp_path / "gz"
    with pytest.raises(FileNotFoundError):
        robots.install(gz, require="lacewing")
    assert robots.install(gz) == ["iris"]  # the Lacewing skipped
    assert robots.default_drone() == "iris"  # the drone anyone can fly


def test_the_default_drone_is_the_lacewing_where_its_cad_is(monkeypatch):
    monkeypatch.setattr(robots.Profile, "unavailable", lambda self: None)
    assert robots.default_drone() == "lacewing"
    assert {d["name"]: d["default"] for d in robots.describe()} == {"iris": False, "lacewing": True}


def test_installing_the_iris_writes_its_model_and_openvins(tmp_path):
    robots.profile("iris").install(tmp_path)
    sdf = (tmp_path / "models" / "rp_iris" / "model.sdf").read_text()
    assert "<uri>model://iris_with_ardupilot</uri>" in sdf and 'name="infra1"' in sdf and 'name="depth"' in sdf
    imucam = (tmp_path / "openvins_iris" / "kalibr_imucam_chain.yaml").read_text()
    assert "/rp_iris/infra1" in imucam


def test_a_drone_from_elsewhere(monkeypatch, tmp_path):
    """A profile on ROWPILOT_ROBOTS: its own airframe, sensors and localization, no code."""
    write(
        tmp_path / "mine",
        MINIMAL
        + """
    board: cubie_a7z
    params: [mine.parm, "{ardupilot}/Tools/autotest/default_params/gazebo-iris.parm"]
    localization:
      command: ./my_vio --out "$ROWPILOT_ODOMETRY_TOPIC"
    """,
    )
    monkeypatch.setenv("ROWPILOT_ROBOTS", str(tmp_path))
    p = robots.profile("mine")
    assert p.folder == (tmp_path / "mine").resolve()
    assert isinstance(p.rig.stereo, OV9281Stereo) and p.rig.stereo.baseline == 0.06
    assert p.rig.picam is None and not p.rig.camera_imu
    env = p.shell_env(tmp_path / "gz", Path("/ap"))
    assert env["MODEL"] == "rp_mine" and env["PROFILE_BOARD"] == "cubie_a7z"
    assert env["FRAME_PARM"] == f"{p.folder}/mine.parm,/ap/Tools/autotest/default_params/gazebo-iris.parm"
    assert env["LOCALIZATION"] == "command" and "my_vio" in env["LOCALIZATION_CMD"]
    assert env["CAMS"] == "left right" and env["STEREO_MATCHING"] == "1"
    v = vehicle("mine")  # what the mission's ArduPilot link uses
    assert v.model == "rp_mine" and v.rig == p.rig
    assert robots.by_model("rp_mine").name == "mine"
    gz = tmp_path / "gz"
    p.install(gz)
    sdf = (gz / "models" / "rp_mine" / "model.sdf").read_text()
    assert "<uri>model://my_airframe</uri>" in sdf and 'name="left"' in sdf and 'name="right"' in sdf
    assert not (gz / "openvins_mine").exists()  # its own localization: no OpenVINS configuration


def test_own_model_folders_are_copied_and_openvins_configured(monkeypatch, tmp_path):
    folder = write(tmp_path / "mine", MINIMAL)
    (folder / "models" / "my_airframe" / "meshes").mkdir(parents=True)
    (folder / "models" / "my_airframe" / "model.sdf").write_text("<sdf/>")
    text = (folder / "robot.yaml").read_text()
    text = text.replace('"model://my_airframe"}', '"model://my_airframe", models: models}')
    (folder / "robot.yaml").write_text(text)
    monkeypatch.setenv("ROWPILOT_ROBOTS", str(folder))  # a profile folder itself works too
    gz = tmp_path / "gz"
    robots.profile("mine").install(gz)
    assert (gz / "models" / "my_airframe" / "model.sdf").read_text() == "<sdf/>"
    assert (gz / "openvins_mine" / "estimator_config.yaml").is_file()


def test_the_iris_stands_on_ardupilot_gazebos_airframe():
    p = robots.profile("iris")  # also the example to copy for a drone of your own (docs/robots.md)
    assert p.airframe["base_link"] == "iris_with_standoffs::base_link" and p.home_z == pytest.approx(0.195)


@pytest.mark.parametrize(
    "text, says",
    [
        ("title: x\nmodel: m\nairframe: {uri: u}\n", "sensors is missing"),
        (MINIMAL.replace("stereo_pair", "kinect"), "stereo type must be one of"),
        (MINIMAL.replace("tilt_deg", "tilt"), "has no tilt"),
        (MINIMAL + "    board: jetson\n", "board must be"),
        (MINIMAL + "    simulators: [webots]\n", "simulators can be"),
        (MINIMAL + "    colour: red\n", "unknown keys colour"),
        (MINIMAL.replace('airframe: {uri: "model://my_airframe"}', ""), "airframe.uri is missing"),
        (MINIMAL + "    localization: {estimator: command}\n", "localization is openvins"),
        (MINIMAL + "    name: agv\n", "not agv"),
    ],
)
def test_a_wrong_profile_says_what_is_wrong(tmp_path, text, says):
    with pytest.raises(robots.ProfileError, match=says):
        robots.load(write(tmp_path / "bad", text))


def test_two_drones_with_one_name(monkeypatch, tmp_path):
    write(tmp_path / "a" / "iris", MINIMAL)
    monkeypatch.setenv("ROWPILOT_ROBOTS", str(tmp_path / "a"))
    with pytest.raises(robots.ProfileError, match="two robots named iris"):
        robots.profiles()


def test_the_command_line(monkeypatch, tmp_path):
    def run(*args: str) -> subprocess.CompletedProcess:
        return subprocess.run([sys.executable, "-m", "rowpilot.robots", *args], capture_output=True, text=True)

    out = run("env", "iris", "--gz", str(tmp_path)).stdout
    env = dict(line.split("=", 1) for line in out.splitlines())
    assert env["MODEL"] == "rp_iris" and env["CAMS"] == "'infra1 infra2'"
    bad = run("env", "nosuch")
    assert bad.returncode == 2 and "no robot 'nosuch'" in bad.stderr
    assert "iris" in run("list").stdout
    assert run("default").stdout.strip() in ("iris", "lacewing")
    res = run("install", str(tmp_path / "gz"), "--require", "iris")
    assert res.returncode == 0 and "iris" in json.loads(res.stdout.splitlines()[-1])["installed"]
