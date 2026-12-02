"""Scenario files (rowpilot.scenario): one YAML for the warehouse, mission and robots, used everywhere."""

from pathlib import Path

import pytest

from rowpilot.scenario import ScenarioError, load, loads

EXAMPLE = Path(__file__).parents[1] / "examples" / "scenarios" / "drone_and_agv.yaml"


def test_the_example_loads_with_its_spots_and_lanes():
    sc = load(EXAMPLE)
    a, b = sc.members()
    assert (a.name, a.home, a.lanes) == ("iris_0", (-2.5, 4.0), (2, 3, 4, 5))
    assert (b.name, b.home, b.lanes) == ("agv_1", (-3.5, 0.0), (0, 1))
    assert sc.mission.altitude == 1.5 and sc.sim.wind_sigma == 0.3


def test_it_round_trips():
    sc = load(EXAMPLE)
    again = loads(sc.to_yaml())
    assert [(r.robot, r.home, r.lanes, r.tree) for r in again.robots] == [
        (r.robot, r.home, r.lanes, r.tree) for r in sc.robots
    ]
    assert again.layout == sc.layout and again.mission == sc.mission


def test_defaults_without_spots_or_lanes():
    sc = loads("robots: [iris, lacewing]\nwarehouse: {lanes: 4}")
    a, b = sc.members()
    assert a.lanes == (0, 2) and b.lanes == (1, 3)  # round-robin
    assert loads("{}").members()[0].home == sc.layout.home  # nothing given: one drone (the default) at home


@pytest.mark.parametrize(
    "text, says",
    [
        ("robots: [{robot: iris, home: [5, 0]}]", "not in the cross-aisle"),
        ("robots: [{robot: iris, home: [-2.5, 40]}]", "outside the warehouse"),
        ("robots: [{robot: iris, lanes: [9]}]", "lane 9 is not in this warehouse"),
        ("robots: [{robot: iris, home: [-2.5, 0]}, {robot: agv, home: [-3.0, 0.5]}]", "apart"),
        ("mission: {altitud: 2}", "no setting 'altitud'"),
        ("warehouse: {lane: 2}", "no setting 'lane'"),
        ("robots: [{robot: iris, colour: red}]", "no setting 'colour'"),
        ("robot: iris", "no section 'robot'"),
        ("robots: [{robot: iris, home: [a, 1]}]", "expected a number"),
    ],
)
def test_mistakes_say_what_and_where(text, says):
    with pytest.raises(ScenarioError, match=says):
        loads(text)


def test_the_python_simulator_runs_a_scenario(tmp_path):
    import json

    from rowpilot.cli import main

    assert main(["run", "--scenario", str(EXAMPLE), "--quiet", "--out", str(tmp_path)]) == 0
    s = json.loads((tmp_path / "summary.json").read_text())
    assert s["outcome"] == "completed"
    assert [m["lanes_completed"] for m in s["members"]] == [[2, 3, 4, 5], [0, 1]]


def test_the_run_script_gets_its_variables(capsys):
    from rowpilot.scenario import main

    assert main(["env", str(EXAMPLE)]) == 0
    out = capsys.readouterr().out
    assert "FLEET='iris agv'" in out and "WAREHOUSE_ARGS='--lanes 6" in out
