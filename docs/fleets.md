# Fleets: several robots in one warehouse

The simulation can run several robots at once in the same warehouse, for multi-robot work: sharing the
lanes, keeping apart, coordinating. A fleet can mix them freely: two of the same (a Lacewing and a
Lacewing), different drones (a Lacewing and an Iris, or your own: each drone is a robot profile,
[robots.md](robots.md)), drones and warehouse AGVs together, or AGVs only. Each robot flies (or drives) a
behaviour tree of its own or a shared one, and you can also run the robots from your own multi-robot code.

## What each robot gets

`rowpilot/fleet.py` makes member *k* of a fleet of *n*:

| | member *k* | a fleet of one (the single robot, as before) |
|---|---|---|
| name | `<profile>_<k>`, e.g. `lacewing_1`, `agv_2` | `lacewing` |
| take-off spot (an AGV: its dock) | drones only: in front of lane *k*, its first lane; with AGVs: everyone on a line 1 m further back, out of the AGVs' way (below) | home |
| lanes | round-robin: *k*, *k*+*n*, *k*+2*n* … | all |
| tree | the canvas tree (robots of its kind) or its kind's mission tree, with its lanes; or a tree of its own, flown as drawn | the tree |
| Gazebo model, sensor topics | `rp_lacewing_1`, `/rp_lacewing_1/left` …; `rp_agv_2` | `rp_lacewing` |
| ArduPilot SITL (drones) | instance *k* (`-I k`): MAVLink TCP 5760 + 10*k*, physics port 9002 + 10*k* | 5760, 9002 |
| flight controller's IMU (drones, for the localization) | MAVLink TCP 5762 + 10*k* | 5762 |
| localization | its own OpenVINS (or your command), on `/rowpilot/lacewing_1/vio/odometry` | `/rowpilot/vio/odometry` |
| onboard computer (emulated, drones) | its own share of the PC's fastest cores | |
| results | `<out>/lacewing_1/` | `<out>/` |

`python -m rowpilot.fleet lacewing agv iris --lanes 6` lists the members and their endpoints.

To give robots spots and lanes of their own, or keep a whole setup in one file: a scenario file
([scenarios.md](scenarios.md)).

## How they keep out of each other's way

The robots share where they are, as real ones would over the radio: each one's own position estimate
(`MissionContext.peers`, `rowpilot.mission.Peer`; in Gazebo the topic `/rowpilot/fleet/poses`, below).
On top of that sit a few traffic rules:

- **One-way lines in the cross-aisle.** Drones fly out to their lanes along the line in front of the racks,
  and home along the line of the take-off spots, 1 m further back. Drones going out and drones coming home
  never meet head on: they follow each other or cross.
- **A robot in the way counts as an obstacle.** The near-range check
  ([how-it-works.md](how-it-works.md#near-range-obstacle-check)) slows a drone and holds it short of
  anything its sensors see ahead. Other robots it also knows of from the radio: it stops 0.4 m further
  short of them, in a corridor 0.4 m wider, because they move.
- **Wait at the lane mouth.** A robot leaving a lane waits inside it, at the start of the racks, while
  another one is at the lane's mouth, or, when it is going home, where it will join the home line. Its
  sensors look ahead, not to the side, where the other comes from.
- **AGVs** share one driving line along the cross-aisle, **one at a time**, like a single-track railway. An
  AGV about to go onto it (backing out of a lane, or leaving its dock) waits while another AGV is on it, or
  one with a lower name waits to go onto it too. On the line and off it, an AGV stops short of other robots
  on the floor, ahead or behind, the way it is going. It turns on the spot only while no other robot is
  moving on the floor within 2.5 m, because its ends swing out.
- **Docks.** With AGVs in the fleet, every robot's spot is on a line 1 m behind the usual home: an AGV's
  dock 20 cm clear of an AGV on the driving line and 25 cm clear of the wall, 1.5 m from the next. An AGV
  drives straight out of its dock, and comes back by turning on the driving line in front of it, then backing
  straight in, so it never turns near the wall or the other docks. Drones fly over the AGVs.
- **Priority** between robots that would otherwise wait for each other is by name (`agv_1` before `agv_2`).
  A robot gives way where it is out of the others' way: in its lane, or at its dock.
- A drone that stays blocked for 15 s gives up and flies home ("path blocked"), as for any obstacle.

These rules are `rowpilot/mission.py` (`peer_clearance`, `mouth_guard`, `peer_guard`, `home_route`,
`entry_route`), `rowpilot/agv.py` (`fleet_rules`) and `rowpilot/fleet.py` (`homes`). They are a baseline:
your own multi-robot logic (lane assignment, reservations, priorities) can read `ctx.peer_list` the same
way, or replace them.

In the Python simulator, 156 runs (2026-12-02: 4 and 6 lanes, two rack lengths, six seeds; two drones, a drone
and an AGV, two and three AGVs, a drone with two AGVs, two drones with an AGV, six drones): no collision between
robots, 153 completed. In two, an AGV met a line start misaligned and made a safety stop; in one, a drone stayed
blocked by another robot for 15 s and flew home (see the limits below).

## In the editor

*Run settings → Robots*: **+ Add a robot**, then in each row its robot (a drone profile, or the warehouse
AGV) and its tree:

- *the tree on the canvas*, for robots of the canvas tree's kind (*Robot*, above), or *its mission tree*,
  for the other kind: shared by lanes. Each robot leaves out the `Lane k` subtrees of the others' lanes, and
  flies to its next lane from the last one it flew;
- *saved: a tree's name*: its own tree (Save one first), flown as drawn, with every lane in it.

The map shows every robot in its colour, its take-off spot and the lanes it sweeps. The log tags every line
with its robot. **following** in the status bar picks the robot whose numbers the status bar shows and
whose node states the canvas shows. If that robot flies another tree than the one on the canvas, the status
bar says so and offers **show it**. [editor.md](editor.md) has the details.

## The Python simulator

```bash
python -m rowpilot run --fleet 3 --out runs/fleet            # three drones, six lanes
python -m rowpilot run --fleet 2 --lanes 4 --obstacle 5:L2
```

Every robot is simulated, each with its own tree, and each sees the others (and is hit by them).
`summary.json` has each member's result, how close two flying drones came (`min_separation_m`, centre to
centre), and collisions; `path.png` draws every robot's path; events carry the robot's name (`robot`). In
Python, with any mix:

```python
from rowpilot.fleet import run_fleet
from rowpilot.runner import RunConfig

result = run_fleet(RunConfig(), robots=["lacewing", "agv", "iris"])
# tree_factory=f (every robot) or [f0, f1, f2] (one each) to run your own trees: each gets its robot's context
# (its lanes, its peers); on_tick=... sees every robot's ticks (False stops the run)
```

## Gazebo + ArduPilot + localization

```bash
FLEET="iris iris" ./scripts/run_ardupilot_sim.sh                # two Irises
FLEET="lacewing agv" WAREHOUSE_ARGS="--lanes 3" ./scripts/run_ardupilot_sim.sh
FLEET="lacewing iris agv" ./scripts/run_ardupilot_sim.sh
```

`FLEET` names a drone profile or `agv` per robot (unset: `VEHICLE`, a fleet of one). The script generates
each member's models and puts them all in the world. It starts one ArduCopter SITL per drone, each robot's
localization (a drone's on its own cores), and one mission process per robot (`rowpilot ardupilot` or
`rowpilot agv-gazebo`, with `--fleet` and `--member`). `TREE_<k>=<graph.json>` gives member *k* a tree of its
own. Each mission's output is in its member's folder, and the lines it prints are tagged with its name.

**The fleet's radio.** Every mission process publishes where its robot is on `/rowpilot/fleet/poses`
(gz-transport, `gz.msgs.StringMsg`, JSON) every tick, and reads the others' (`rowpilot/fleet_radio.py`):

```json
{"name": "lacewing_0", "kind": "drone", "x": -1.5, "y": 2.1, "z": 1.5, "radius": 0.22, "parked": false, "t": 41.2}
```

Gazebo, `FLEET="lacewing agv"`, three lanes (2026-12-02, twice): both robots completed their lanes every time.
The Lacewing swept lanes 1 and 3 at 1.4 and 1.9 cm RMS (worst 0.06–0.08 m), with no obstacle stop; the AGV
swept lane 2 and backed into its dock.

### Your own multi-robot code

```bash
FLEET="lacewing iris agv" MISSION=none ./scripts/run_ardupilot_sim.sh
```

`MISSION=none` starts everything except rowpilot's missions and prints each robot's endpoints. Then run
the robots from your own code:

- **Drones:** MAVLink on each one's port (GUIDED velocity or position targets; arm and take off as
  `rowpilot/ardupilot.py` does). Before arming, a drone needs its localization's pose sent to ArduPilot as
  external navigation: `ArduPilotVehicle.send_vio` in `rowpilot/ardupilot.py`, with `rowpilot/vio_link.py`,
  does that, and you can reuse `ArduPilotVehicle` as each drone's driver.
- **AGVs:** body velocities on `/model/rp_agv_<k>/cmd_vel` (`gz.msgs.Twist`). `AgvGazebo` in
  `rowpilot/agv_gazebo.py` is the driver with the guide-line rules.
- **Everyone:** pose estimates on their odometry topics; cameras and depth on their sensor topics; ground
  truth on `/world/warehouse/pose/info`; positions on the fleet's radio, if your code publishes them.

## Limits

- Isaac Sim flies one drone, and PX4 one drone.
- The traffic rules are a baseline, not coordination: the lanes are split up front, a robot does not
  replan round another, and there is no priority between two that block each other for good (both give
  up after 15 s). A drone sees another one only ahead, with its sensors or over the radio.
- An AGV in a fleet drives further along the cross-aisle between its lanes (it skips the others'), and its
  wheel odometry is out by up to some 7 cm after a 4 m drive. Twice in the 156 runs above, an AGV met a line
  start misaligned and stopped. A real AGV would want a marker at each line start
  ([how-it-works.md](how-it-works.md#17-the-warehouse-agv)).
- In Gazebo the AGV has no collision shapes (a rule keeps it on its guide line, `agv_gazebo.py`), so it
  would drive through another robot; the traffic rules are what keeps them apart.
- Each drone's emulated onboard computer gets its own cores while the PC has enough. Beyond that the
  members share cores, and the localization runs slower than on the real boards.
- Gazebo renders every robot's cameras: each robot costs about as much as the first.
