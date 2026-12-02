# Scenarios: a whole setup in one file

A scenario file (YAML) holds everything a run needs: the warehouse, the mission's parameters, the Python
simulator's settings, and the robots, each with its take-off spot (or dock), its lanes and its tree. Keep one
per experiment, change it, send it to someone: it runs the same in the editor, the Python simulator and Gazebo.

```yaml
warehouse:
  lanes: 6
mission:
  altitude: 1.5
  sweep_speed: 0.8
python_sim:
  seed: 0
  wind: 0.3
robots:
  - robot: iris
    home: [-2.5, 4.0]
    lanes: [3, 4, 5, 6]
  - robot: agv
    home: [-3.5, 0.0]
    lanes: [1, 2]
```

That one is [examples/scenarios/drone_and_agv.yaml](../examples/scenarios/drone_and_agv.yaml).

## Running one

| where | how |
|---|---|
| check it | `python -m rowpilot.scenario check FILE`: each robot, where it starts, its lanes; or what is wrong and where |
| the editor | *Run settings → Load scenario…*; **Save scenario** writes the current settings as one |
| the Python simulator | `python -m rowpilot run --scenario FILE --out runs/x` |
| Gazebo + ArduPilot + OpenVINS | `SCENARIO=FILE ./scripts/run_ardupilot_sim.sh` |

Everything that places or plans the robots reads the spots and lanes from it (`rowpilot/fleet.py`,
`members`): the editor's map, the Python simulator, the Gazebo world and each robot's mission. Change a spot
and the map, the world and the mission all move together.

## What it takes

| section | keys | |
|---|---|---|
| `warehouse` | `lanes`, `row_length`, `path_width`, `open_ends`, `overhang` (`none`, `light`, `heavy`: stock sticking out into the lanes up high), and any other field of `WarehouseLayout` (`rowpilot/layout.py`): `rack_depth`, `rack_height`, `cross_aisle`, `end_clearance` … | defaults: 6 dead-end lanes between 13.3 m racks |
| `mission` | any field of `MissionParams` (`rowpilot/mission.py`): `altitude`, `sweep_speed`, `transit_speed`, `reserve_battery_pct`, `obstacle_stop_m` … | |
| `python_sim` | `seed`, `wind` (gusts, m/s), `battery` (start, %), `vo_dropouts` (`[[start, seconds], …]`), `max_time_s`, and any field of `SimConfig` (`rowpilot/sim.py`) | the Python simulator only; Gazebo has its own physics |
| `robots` | a list, one entry per robot: `robot`, and optionally `home`, `lanes`, `tree` | default: one drone (the Lacewing where its CAD is, else the Iris) |

Each robot:

| key | | default |
|---|---|---|
| `robot` | a drone profile (`python -m rowpilot.robots list`: `lacewing`, `iris`, your own, [robots.md](robots.md)), or `agv` | |
| `home` | its take-off spot (an AGV: its dock), `[x, y]` in metres | [fleets.md](fleets.md#what-each-robot-gets) |
| `lanes` | the lanes it sweeps, numbered from 1 | round-robin between the robots |
| `tree` | its own tree, flown as drawn: a tree saved in the editor (its name) or a `.json` file (relative to the scenario) | its kind's shared tree, with its lanes |

**Coordinates** (the default warehouse): x runs along the racks, which start at x = 0. The cross-aisle in front
of them is x < 0, and the wall behind it is at x = −4.5. y runs across: lane k's centre line is at
y = 2.0 × (k − 1). The usual home is (−2.5, 0), and the AGVs' driving line runs along x = −2.25.

**Checks.** A spot must be in the cross-aisle, clear of the wall and the racks (an AGV, 1.5 m long, needs
0.8 m), and inside the warehouse across. Robots must start at least 0.6 m apart (1.2 m from an AGV). Lanes
must be in the warehouse. A mistake is reported with what is wrong and where, e.g.
`robots: iris at (5, 0): not in the cross-aisle (between x = -4.20 and -0.30, in front of the racks)`.

**Your own task allocation.** `lanes:` per robot is a split of your own. To compute one instead, write the
scenario from your code (`rowpilot.scenario.Scenario`, `.to_yaml()`), or replace `split_lanes` in
`rowpilot/fleet.py`, which every part uses for the default split.

## In the editor

*Run settings → Robots*: each row has **start x, y** and **lanes** fields under it (empty: the default). The
map shows the spots and colours each lane by the robot that sweeps it. A spot that does not fit is reported
under the rows. **Save scenario** and **Load scenario…** write and read the whole Run settings as a scenario
file. In the editor a robot's `tree` is a saved tree's name. A `.json` path is left out when loading, with a
warning: save that tree in the editor first.
