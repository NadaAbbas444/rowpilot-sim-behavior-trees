"""Several drones in one warehouse (rowpilot.fleet)."""

import dataclasses
import math
import re
from pathlib import Path

import pytest

from rowpilot import robots
from rowpilot.board import member_cpus
from rowpilot.fleet import members, run_fleet, split_lanes
from rowpilot.gazebo_world import make_world
from rowpilot.layout import WarehouseLayout
from rowpilot.mission import MissionContext, build_tree
from rowpilot.runner import RunConfig
from rowpilot.sim import SimVehicle

LAY = WarehouseLayout(n_lanes=4, row_length=12.0)


def test_lanes_are_shared_round_robin():
    assert split_lanes(6, 3) == [(0, 3), (1, 4), (2, 5)]
    assert split_lanes(2, 3) == [(0,), (1,), ()]  # more drones than lanes: one waits at home


def test_a_fleet_of_one_is_the_single_drone():
    (m,) = members(LAY, ["iris"])
    assert (m.name, m.model("rp_iris"), m.home, m.lanes) == ("iris", "rp_iris", LAY.home, (0, 1, 2, 3))
    assert (m.mavlink_url, m.fdm_port, m.odometry_topic) == ("tcp:127.0.0.1:5760", 9002, "/rowpilot/vio/odometry")


def test_each_member_has_its_own_ports_topics_and_spot():
    a, b = members(LAY, ["iris", "lacewing"])
    assert (a.name, b.name) == ("iris_0", "lacewing_1")
    assert (a.model("rp_iris"), b.model("rp_lacewing")) == ("rp_iris_0", "rp_lacewing_1")
    assert (b.mavlink_url, b.fc_imu_url, b.fdm_port) == ("tcp:127.0.0.1:5770", "tcp:127.0.0.1:5772", 9012)
    assert b.odometry_topic == "/rowpilot/lacewing_1/vio/odometry"
    assert b.home == (a.home[0], LAY.lane_center_y(1))  # in front of its first lane
    with pytest.raises(ValueError, match="do not fit"):
        members(WarehouseLayout(n_lanes=1), ["iris"] * 4)


def test_a_member_flies_only_its_lanes_from_its_own_spot():
    m = members(LAY, ["drone"] * 2)[1]
    ctx = MissionContext(SimVehicle(LAY, home=m.home), LAY, home=m.home, lanes=list(m.lanes))
    names = [n.name for n in build_tree(ctx).iterate()]
    assert "Lane 2" in names and "Lane 4" in names and "Lane 1" not in names and "Lane 3" not in names
    route = LAY.planned_route(list(m.lanes), m.home)
    assert route[0] == route[-1] == m.home


@pytest.mark.parametrize("n", [2, 4])
def test_a_fleet_sweeps_every_lane_without_collisions(n):
    r = run_fleet(RunConfig(layout=LAY), n)
    assert r.outcome == "completed" and r.collisions == 0
    assert sorted(lane for m in r.members for lane in m.lanes_completed) == [0, 1, 2, 3]
    assert r.min_separation_m > 0.47  # never closer than two drones' bodies plus the crash margin
    assert {e["robot"] for e in r.events} == {f"drone_{k}" for k in range(n)}


def test_the_drones_see_each_other():
    """A drone hovering in another's lane stops it, as any obstacle would."""
    a, b = (SimVehicle(LAY), SimVehicle(LAY))
    a.others, b.others = [b], [a]
    a.x, a.y, a.z = 3.0, 0.0, 1.5
    b.x, b.y, b.z = 4.0, 0.0, 1.5
    near = a.obstacle_scan()
    ahead = near[(near[:, 0] > 0) & (abs(near[:, 1]) < 0.3)]
    assert ahead[:, 0].min() == pytest.approx(1.0 - 0.22, abs=0.06)  # the other drone's body


def test_fleet_members_have_their_own_gazebo_files(tmp_path):
    gz = tmp_path / "gz"
    robots.profile("iris").install(gz)
    # the Iris's airframe, as ardupilot_gazebo has it (its models folder: AG_MODELS)
    ag = tmp_path / "ag"
    frame0 = ag / "iris_with_ardupilot"
    (frame0 / "meshes").mkdir(parents=True)
    (frame0 / "meshes" / "iris.dae").write_text("<COLLADA/>")
    (frame0 / "model.sdf").write_text(
        '<sdf><model name="iris_with_ardupilot"><plugin><fdm_port_in>9002</fdm_port_in></plugin></model></sdf>'
    )
    a, b = members(LAY, ["iris", "iris"])
    assert robots.install_member(gz, a, [ag]) == "rp_iris_0"
    assert robots.install_member(gz, b, [ag]) == "rp_iris_1"
    sdf = (gz / "models" / "rp_iris_1" / "model.sdf").read_text()
    assert '<model name="rp_iris_1">' in sdf and "<uri>model://iris_with_ardupilot_1</uri>" in sdf
    assert "<topic>/rp_iris_1/infra1</topic>" in sdf and "/rp_iris/" not in sdf
    frame = (gz / "models" / "iris_with_ardupilot_1" / "model.sdf").read_text()
    assert "<fdm_port_in>9012</fdm_port_in>" in frame and '<model name="iris_with_ardupilot_1">' in frame
    assert (gz / "models" / "iris_with_ardupilot_1" / "meshes" / "iris.dae").is_file()
    imucam = (gz / "openvins_iris_1" / "kalibr_imucam_chain.yaml").read_text()
    assert "/rp_iris_1/infra1" in imucam and "/rp_iris/" not in imucam
    env = robots.member_env(b, gz)
    assert env["MODEL"] == "rp_iris_1" and env["MAVLINK_URL"] == "tcp:127.0.0.1:5770"
    assert env["OV_CONFIG"].endswith("openvins_iris_1/estimator_config.yaml") and env["LANES"] == "1,3"


def test_the_world_holds_the_whole_fleet():
    template = '<sdf version="1.9"><world name="default"></world></sdf>'
    sdf = make_world(LAY, template, vehicle=[("model://rp_iris_0", -2.5, 0.0), ("model://rp_iris_1", -2.5, 1.0)])
    assert re.findall(r"<name>(rp_iris_\d)</name>", sdf) == ["rp_iris_0", "rp_iris_1"]
    assert "<pose>-2.500 1.000 0.200 0 0 0.0000</pose>" in sdf


def test_each_member_gets_its_own_cores(tmp_path):
    for cpu in range(8):
        d = tmp_path / f"cpu{cpu}"
        (d / "topology").mkdir(parents=True)
        (d / "cpufreq").mkdir()
        (d / "topology/physical_package_id").write_text("0")
        (d / "topology/core_id").write_text(str(cpu))
        (d / "cpufreq/cpuinfo_max_freq").write_text("5000000")
    a, b = member_cpus(2, 0, 2, tmp_path), member_cpus(2, 1, 2, tmp_path)
    assert len(a) == len(b) == 2 and not set(a) & set(b)
    assert len(member_cpus(4, 2, 3, tmp_path)) == 4  # not enough cores: shared, never fewer


def test_the_fleet_command_line(tmp_path):
    import subprocess
    import sys

    out = subprocess.run(
        [sys.executable, "-m", "rowpilot.fleet", "iris", "iris", "--lanes", "4"], capture_output=True, text=True
    ).stdout
    assert "iris_1" in out and "tcp:127.0.0.1:5770" in out and "lanes 2, 4" in out
    assert Path(robots.REPO / "scripts" / "run_ardupilot_sim.sh").is_file()


# ---- drones and AGVs together; the fleet's traffic rules ------------------------------------------
@pytest.mark.parametrize(
    "robots",
    [
        ["lacewing", "agv", "iris"],
        ["agv", "agv"],
        ["agv", "iris"],
        ["iris"] * 3,
        ["iris", "agv", "agv"],
    ],
)
@pytest.mark.parametrize("seed", [0, 1])
def test_a_mixed_fleet_shares_the_warehouse(robots, seed):
    """Any mix: each robot its kind's mission tree and its share of the lanes, none crashes or gets stuck."""
    from rowpilot.sim import SimConfig

    r = run_fleet(RunConfig(layout=LAY, sim=SimConfig(seed=seed)), robots=robots)
    assert r.outcome == "completed" and r.collisions == 0, [m.outcome for m in r.members]
    assert sorted(lane for m in r.members for lane in m.lanes_completed) == [0, 1, 2, 3]
    AGVs = [m for m, k in zip(r.members, robots, strict=True) if k == "agv"]
    assert all(any(e["node"] == "Dock" for e in m.events) for m in AGVs)  # the AGV's own tree


def test_agvs_park_off_their_driving_line_and_drones_fly_out_of_its_way():
    from rowpilot.agv import AgvConfig, cross_aisle_x

    team = members(LAY, ["agv", "iris", "agv"])
    line = cross_aisle_x(LAY, AgvConfig())
    assert all(m.home[0] < line - 0.75 for m in team)  # an AGV's whole length behind the line
    ys = [m.home[1] for m in team]
    assert ys[1] - ys[0] >= 1.2 and ys[2] - ys[1] >= 1.2


def test_a_robot_leaving_its_lane_waits_while_a_peer_is_at_the_mouth():
    from rowpilot.control import Command
    from rowpilot.mission import Peer, mouth_guard

    ctx = MissionContext(SimVehicle(LAY), LAY, home=(LAY.home[0], 2.0), lanes=[1])
    ctx.pre_tick()
    ctx.s = dataclasses.replace(ctx.s, x=0.0, y=LAY.lane_center_y(1), z=1.5, yaw=math.pi)  # at the row start, going out
    ctx.peer_list = [Peer("other", -1.5, LAY.lane_center_y(1) + 1.0, 1.5, 0.22)]
    held = mouth_guard(ctx, Command(vx=0.5), LAY.lane_entry(0)[0])
    assert abs(held.vx) < 1e-9 and ctx.waiting_for == "other"
    ctx.peer_list = [Peer("other", -1.5, LAY.lane_center_y(1) + 1.0, 1.5, 0.22, parked=True)]
    assert mouth_guard(ctx, Command(vx=0.5), LAY.lane_entry(0)[0]).vx == 0.5  # parked: not in the way
    ctx.peer_list = [Peer("other", -1.5, LAY.lane_center_y(1) + 1.0, 0.0, 0.22)]
    assert mouth_guard(ctx, Command(vx=0.5), LAY.lane_entry(0)[0]).vx == 0.5  # on the floor: flown over


def test_a_peer_ahead_counts_like_an_obstacle():
    from rowpilot.mission import Peer, peer_clearance

    ctx = MissionContext(SimVehicle(LAY), LAY)
    ctx.pre_tick()
    ctx.s = dataclasses.replace(ctx.s, x=-1.5, y=0.0, z=1.5, yaw=math.pi / 2)  # along the cross-aisle, +y
    ctx.peer_list = [Peer("ahead", -1.5, 2.0, 1.5, 0.22), Peer("beside", -0.5, 1.0, 1.5, 0.22)]
    assert peer_clearance(ctx, 0.3) == pytest.approx(2.0 - 0.22)


def test_two_agvs_side_by_side_take_turns_to_turn():
    """Neither waits for the other for good: at their docks, the lower name leaves first."""
    from rowpilot.agv import AgvSim, fleet_rules
    from rowpilot.control import Command
    from rowpilot.mission import Peer

    def ctx_of(name, other, moving=False):
        ctx = MissionContext(AgvSim(LAY), LAY, home=(LAY.home[0], 0.0), lanes=[0])
        ctx.pre_tick()
        ctx.name = name
        ctx.peer_list = [Peer(other, ctx.s.x, ctx.s.y + 1.5, 0.0, 0.45, "agv", moving=moving)]
        return ctx

    turn = Command(yaw_rate=0.5)
    assert fleet_rules(ctx_of("agv_1", "agv_2"), turn).yaw_rate == 0.5  # leaves its dock first
    assert fleet_rules(ctx_of("agv_2", "agv_1"), turn).yaw_rate == 0.0  # waits at its dock
    assert fleet_rules(ctx_of("agv_1", "agv_2", moving=True), turn).yaw_rate == 0.0  # it moves: wait


def test_fleet_listing_takes_spots_and_lanes_from_a_scenario(tmp_path, capsys):
    """MISSION=none prints the members: with a scenario, its own spots and lanes, not the defaults."""
    from rowpilot.fleet import main

    sc = tmp_path / "sc.yaml"
    sc.write_text(
        "warehouse: {lanes: 3}\n"
        "robots:\n"
        "  - {robot: iris, home: [-2.5, 2.0], lanes: [2, 3]}\n"
        "  - {robot: agv, home: [-3.5, 0.0], lanes: [1]}\n"
    )
    assert main(["iris", "agv", "--scenario", str(sc)]) == 0
    out = capsys.readouterr().out.splitlines()
    assert "home (-2.5, 2.0)" in out[0] and "lanes 2, 3" in out[0]
    assert "home (-3.5, 0.0)" in out[1] and "lanes 1" in out[1]
