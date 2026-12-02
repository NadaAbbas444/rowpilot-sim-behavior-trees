# How rowpilot works

This document explains the whole system: what runs where, how the pieces talk to each other, how the
behaviour tree flies the mission, and what every node does. The [README](../README.md) is the short
version; how to set up and run everything is in [setup.md](setup.md), every command and option in
[reference.md](reference.md), and the behaviour tree editor in [editor.md](editor.md).

Contents
1. [The big picture](#1-the-big-picture)
2. [Is this ROS? Processes, topics and messages](#2-is-this-ros-processes-topics-and-messages)
3. [The drones and their frames](#3-the-drones-and-their-frames)
4. [The warehouse and the mission](#4-the-warehouse-and-the-mission)
5. [The behaviour tree](#5-the-behaviour-tree)
6. [Every node, one by one](#6-every-node-one-by-one)
7. [What happens when things go wrong](#7-what-happens-when-things-go-wrong)
8. [Lane perception](#8-lane-perception)
9. [Control](#9-control)
10. [Localization: from cameras to the flight controller](#10-localization-from-cameras-to-the-flight-controller)
11. [Talking to ArduPilot](#11-talking-to-arducopter)
12. [The simulators](#12-the-simulators)
13. [What each run saves, and where](#13-what-each-run-saves-and-where)
14. [What the cameras see](#14-what-the-cameras-see)
15. [Parameters you may want to change](#15-parameters-you-may-want-to-change)
16. [Adding a node to the tree](#16-adding-a-node-to-the-tree)
17. [The warehouse AGV](#17-the-warehouse-agv)

---

## 1. The big picture

The drone flies the aisles ("lanes") between the shelf racks of a warehouse, with no GPS and no compass.
It knows where it is from **visual-inertial odometry** (OpenVINS on its stereo camera's images and the
flight controller's IMU), keeps itself in the middle of each lane from the **depth image** (the racks are
two walls),
and a **behaviour tree** decides what to do next: take off, fly into each lane and back out, return,
land, and react to a low battery or lost tracking.

```mermaid
flowchart LR
    subgraph Sensors["stereo camera"]
        IR["image pair, 30 Hz"]
        DEPTH["depth (rendered, or<br/>matched from the pair)"]
    end
    IMU["flight controller's IMU<br/>200 Hz"]
    IR --> VIO["OpenVINS<br/>(vio_bridge)"]
    IMU --> VIO
    VIO -- "pose + velocity" --> LINK["vio_link<br/>(OpenVINS frame -> warehouse frame)"]
    LINK -- "MAVLink ODOMETRY" --> EKF["ArduCopter EKF3<br/>(ExternalNav)"]
    EKF -- "position, yaw, armed, battery" --> BT["behaviour tree<br/>(rowpilot.mission)"]
    DEPTH --> PER["lane perception<br/>(offset, heading)"]
    PER --> BT
    BT -- "velocity targets (GUIDED),<br/>arm / take-off / LAND" --> FC["ArduCopter<br/>attitude + motor control"]
    FC --> MOT["motors"]
    PICAM["side camera<br/>(optional)"] -. "stock images" .-> STORE["saved for stock counting"]
```

Who decides what:
- **The behaviour tree** (Python, on the onboard computer) decides *where to go*: it sends body-frame velocity
  targets ("1 m/s forward, 0.1 m/s left, turn 0.2 rad/s") ten times a second.
- **ArduCopter** (on the flight controller) decides *how to fly there*: attitude, thrust, motors. It
  also fuses OpenVINS into its own position estimate (EKF3), takes off, and lands.
- **OpenVINS** says *where the drone is* (drifts slowly). **Lane perception** says *where the lane
  centre is* (does not drift, but only exists inside a lane). The tree combines both.

## 2. Is this ROS? Processes, topics and messages

**No, rowpilot does not use ROS** (neither ROS 1 nor ROS 2). Nothing in it needs a ROS install:

| What ROS would give | What rowpilot uses instead |
|---|---|
| Nodes | Separate processes: Gazebo, `vio_bridge` (C++, OpenVINS as a library), `fc_imu` (the flight controller's IMU for OpenVINS), `stereo_depth` (the Lacewing), `rowpilot` (the tree), ArduCopter; the editor's server, if it started the run |
| Topics | **gz-transport**: Gazebo's own publish/subscribe (same idea: named topics, typed messages, many subscribers) |
| Messages | **gz.msgs** (protobuf): `Image`, `IMU`, `Odometry`, `Pose_V`, `Clock` |
| Talking to the flight controller (MAVROS) | **MAVLink** directly, with pymavlink |
| rosbag | each run's `trace.json`, `events.jsonl` and ArduPilot's `.BIN` log |

Why: OpenVINS runs as a library inside `vio_bridge`, ArduPilot speaks MAVLink, and the behaviour tree
is plain Python, so ROS would only add a large dependency on the onboard computer. On a real drone the same
processes would run, with the camera driver in place of the Gazebo cameras.

### Looking at topics

Gazebo's command line shows what is on the topics while a simulation runs:

```bash
export GZ_IP=127.0.0.1
gz topic -l                                  # all topics
gz topic -i -t /rp_lacewing/depth            # who publishes / subscribes, and the message type
gz topic -e -t /rowpilot/vio/odometry -n 1   # print one message
gz topic -f -t /rp_lacewing/left             # rate (Hz)
```

| Topic | Message | From → to | What it is |
|---|---|---|---|
| `/rp_iris/infra1`, `/infra2` | Image (L8) | Gazebo → vio_bridge | the Iris's stereo camera (D435i-like infrared pair), 30 Hz |
| `/rp_<drone>/fc_imu` | IMU | fc_imu → vio_bridge | the flight controller's IMU (ArduPilot's HIGHRES_IMU over MAVLink), 200 Hz, FLU, simulation time |
| `/rowpilot/vio/odometry` | Odometry | vio_bridge → rowpilot | OpenVINS pose and velocity of its IMU (the flight controller's) |
| `/rp_iris/depth` | Image (R_FLOAT32) | Gazebo → rowpilot | the Iris's rendered depth, 15 Hz, for lane perception |
| `/rp_lacewing/left`, `/right` | Image (L8) | Gazebo → vio_bridge, stereo_depth | the Lacewing's two OV9281s, 1280×800, 30 Hz |
| `/rp_lacewing/depth` | Image (R_FLOAT32) | stereo_depth → rowpilot | depth from stereo matching, 640×400, up to 10 Hz, its own body masked out |
| `/rp_agv/d435i_imu`, `/model/rp_agv/pose` | IMU, Pose_V | Gazebo → imu_synth | the AGV's D435i IMU and its link poses (1 kHz) |
| `/rp_agv/d435i_imu_kin` | IMU | imu_synth → vio_bridge | the AGV's IMU with a physics-based accelerometer (simulation only, see §10) |
| `/rp_agv/picam` | Image (RGB) | Gazebo → (saved) | the AGV's side camera (Pi Camera Module 3), stock images |
| `/world/warehouse/clock` | Clock | Gazebo → rowpilot | simulation time: the tree ticks on it |
| `/world/warehouse/pose/info` | Pose_V | Gazebo → rowpilot | ground truth, **only for scoring** |
| MAVLink tcp:5760 | ODOMETRY, SET_POSITION_TARGET_LOCAL_NED, COMMAND_LONG / HEARTBEAT, LOCAL_POSITION_NED, ATTITUDE, SYS_STATUS | rowpilot ⇄ ArduCopter | see §11 |
| JSON UDP 9002 | motor PWM / IMU, pose (lock-step) | ArduCopter ⇄ Gazebo plugin | the simulated motors and IMU |

## 3. The drones and their frames

Two drones fly, both quad X with an ArduCopter flight controller, each a robot profile ([robots.md](robots.md)):
- **The Lacewing** (designed by Mohamed Keshk; its CAD is not public): two Arducam OV9281 global-shutter
  cameras at the front, 30° down (OpenVINS, and depth by stereo matching), two VL53L8 multizone
  time-of-flight sensors at the front corners, a PMW3901 optical-flow sensor and a rangefinder underneath, a
  Radxa Cubie A7Z onboard computer. Its simulation model is built from its CAD on the user's machine
  (`rowpilot/lacewing.py`; what comes from the CAD and what is estimated is listed there).
- **The Iris** (ardupilot_gazebo's model): a D435i-like stereo camera with rendered depth at the front, 15°
  down. Public, so it flies on any computer; also the example profile for a drone of your own.

Frames (all right-handed):
- **Map M** = the warehouse, ENU: origin at the start of lane 1, **x along the racks**, y across them
  (left when facing +x), z up. Gazebo's world frame is the same, so a Gazebo pose is a map pose.
- **Body B**: FLU (x forward, y left, z up), origin at the bottom centre of the drone's body.
- **IMU frame I**: the flight controller's IMU, at the airframe's centre of mass, level.
- **OpenVINS global frame G**: gravity-aligned, origin and heading where OpenVINS started.
- **ArduPilot local frame**: NED with the map's origin: north = map y, east = map x, down = −z.
  `yaw_NED = 90° − yaw_map`.

## 4. The warehouse and the mission

`rowpilot/layout.py`: 6 lanes, racks 13.3 m long, lanes 1.6 m wide between the rack faces, racks 0.4 m
deep and 2.6 m tall (so lane centres are 2 m apart), a 1.5 m cross-aisle before the racks, home 1 m further
back. The racks are shelving with stock on every shelf, a mesh back panel down the middle, and an AGV guide
line painted down every lane (`rowpilot/gazebo_world.py`).

**The lanes are dead ends** by default: the far end is closed by the end wall, there is no entry from the
back. For every lane the drone:

1. crosses the cross-aisle to the lane entry and turns to face down the lane,
2. creeps in until the depth camera sees both rack faces and it is centred (**Align**),
3. flies down the lane on the perceived centre line (**Sweep in**), braking to stop 1 m before the
   end wall,
4. turns round on the spot (**TurnAround**: 180°, about 6 s; the lane is 1.6 m wide, the drone 0.38 m long),
5. flies back out on the centre line (**Sweep out**), a side camera (if it has one) now seeing the other rack,
6. leaves the racks into the cross-aisle (**Exit**), back at the lane entry.

![One lane, step by step](bt/lane.png)

### How the drone knows where the next lane is

From the **warehouse map**, not by searching for it. The layout (`WarehouseLayout` in
`rowpilot/layout.py`) knows where every lane is: lane centres are one *pitch* apart (lane width + rack
depth = 1.6 m + 0.4 m = 2 m), lane 1 runs along y = 0 starting at x = 0. Lane *k*'s **entry** is
in the cross-aisle, 1.5 m before the racks, on the lane's centre line:

    entry(k) = (x = −cross_aisle, y = (k − 1) × pitch)      e.g. lane 3: (−1.5 m, 4.0 m)

(`WarehouseLayout.lane_entry`; with open lanes, odd lanes are entered from the far end instead.)

1. **GoToEntry** (`GoToLaneEntry`) flies there on the visual odometry position (in Gazebo: ArduPilot's
   EKF3, fed by OpenVINS), first back out through the previous lane's exit, then across the cross-aisle,
   and turns to face down the lane. Visual odometry drifts by a few centimetres, so the drone arrives
   *roughly* in front of the lane.
2. **Align** (`AlignToLane`) then uses the **depth camera**: it creeps forward until it sees both rack
   faces, and steers until it is centred and straight (within 8 cm and 4° over a second). This is what
   puts the drone accurately into the lane, whatever the odometry error.
3. While sweeping, the known lane centre corrects the odometry's sideways drift (lane-centric
   localization, §9), so the next lane's entry is found from a corrected position.

So the map gives *where to go* and the camera gives *exactly where the lane is*. Nothing searches for
lane openings: for a real warehouse, measure the lane width, rack depth, rack length, cross-aisle and home
position and put them into the layout (or the editor's Run settings). Detecting the openings with the depth
camera while crossing the cross-aisle would make the map less critical; it is not done yet.

Then the next lane, and finally home and land. With `--open-ends` (`WarehouseLayout(closed_end=False)`)
the lanes are open at both ends and swept serpentine instead (in one end, out the other).

## 5. The behaviour tree

### What a behaviour tree is

A behaviour tree is a way to write a robot's decision-making as a tree of small, reusable nodes.
Ten times a second the tree is **ticked**: the root is asked "what is your status?", it asks its
children, and so on down. Every node answers one of:

- **SUCCESS**: I am done (or: my condition is true),
- **FAILURE**: I cannot do it (or: my condition is false),
- **RUNNING**: I am working on it, ask me again next tick.

Leaves do the work: **conditions** check something and answer SUCCESS/FAILURE at once; **actions**
send commands and usually answer RUNNING until they finish. Inner nodes combine children:

- **Sequence** (→): ticks its children in order; stops at the first one that is not SUCCESS and
  returns that. It succeeds when all children succeed. "Do A, then B, then C."
- **Selector** / Fallback (?): ticks its children in order; stops at the first one that is not
  FAILURE. It fails when all fail. "Try A; if that fails, try B."
- **Decorator**: changes one child's answer (here: `SuccessIsFailure`).

rowpilot uses [py_trees](https://py-trees.readthedocs.io/). All composites are built with
`memory=False`: they **start from their first child on every tick**. That is what makes the safety
checks run every tick, in front of whatever the mission is doing.

Why a tree and not a state machine: adding a check or a failsafe is adding a node, not rewiring
transitions between states; the priorities are visible in the shape of the tree; and each node can
be tested on its own.

### The rowpilot tree

![The behaviour tree](bt/tree.png)

`python -m rowpilot tree` prints it; `python -m rowpilot tree --json` exports nodes and edges.

```
Root (Sequence)
├── SafetyGuard (Selector)
│   ├── AllHealthy (Sequence)
│   │   ├── NotAborted
│   │   ├── BatteryAboveReserve
│   │   ├── VOHealthy
│   │   └── PathClear
│   └── Failsafe (SuccessIsFailure)
│       └── FailsafeChoice (Selector)
│           ├── VOGlitch (Sequence): VOLostBriefly → Hover
│           ├── EmergencyLand (Sequence): MustLandNow → LandHere
│           ├── Blocked (Sequence): PathBlockedBriefly → HoldForObstacle
│           └── ReturnAndLand (Sequence): Airborne → Failsafe: ReturnHome → Failsafe: Land
└── Mission (Sequence)
    ├── Preflight
    ├── Takeoff
    ├── Lane 1 (Sequence): GoToEntry → Align → Sweep in → TurnAround → Sweep out → Exit
    ├── Lane 2 ... Lane 6 (the same)
    ├── ReturnHome
    └── Land
```

```mermaid
flowchart TD
    Root["→ Root"] --> Guard["? SafetyGuard"]
    Root --> Mission["→ Mission"]
    Guard --> Healthy["→ AllHealthy"]
    Healthy --> NA(["NotAborted"])
    Healthy --> BAT(["BatteryAboveReserve"])
    Healthy --> VOH(["VOHealthy"])
    Healthy --> PC(["PathClear"])
    Guard --> FS["Failsafe<br/>(SuccessIsFailure)"]
    FS --> FC["? FailsafeChoice"]
    FC --> G["→ VOGlitch"]
    G --> G1(["VOLostBriefly"])
    G --> G2["Hover"]
    FC --> E["→ EmergencyLand"]
    E --> E1(["MustLandNow"])
    E --> E2["LandHere"]
    FC --> B["→ Blocked"]
    B --> B1(["PathBlockedBriefly"])
    B --> B2["HoldForObstacle"]
    FC --> R["→ ReturnAndLand"]
    R --> R1(["Airborne"])
    R --> R2["Failsafe: ReturnHome"]
    R --> R3["Failsafe: Land"]
    Mission --> PF["Preflight"]
    Mission --> TO["Takeoff"]
    Mission --> L1["→ Lane 1"]
    L1 --> L1a["GoToEntry"] & L1b["Align"] & L1c["Sweep in"] & L1d["TurnAround"] & L1e["Sweep out"] & L1f["Exit"]
    Mission --> LN["→ Lane 2..6"]
    Mission --> RH["ReturnHome"]
    Mission --> LD["Land"]
```

(Rounded boxes are conditions, square boxes are actions; → is a Sequence, ? a Selector.)

### How a tick flows

![One tick of the tree](bt/tick.png)

Every tick (`MissionContext.pre_tick`, then `root.tick_once()`):

1. **Read the sensors once** (`pre_tick`): the vehicle state (position, yaw, battery, armed, VO
   healthy) and one depth image turned into a lane estimate. Every node in this tick sees the same
   snapshot.
2. **Root ticks SafetyGuard first.** If `AllHealthy` succeeds (not aborted, battery above the
   reserve, VO tracking), the guard succeeds and Root moves on to the Mission.
3. **Root ticks the Mission.** The Sequence skips the steps that are already done (each remembers
   it, see below) and ticks the current one, which sends one velocity command and answers RUNNING.
4. If a health check fails, **AllHealthy fails, so the guard tries Failsafe**: it picks the first
   applicable reaction (a short VO glitch → hover; battery critical or VO lost for long → land here;
   anything else → fly home and land). While the failsafe is RUNNING, Root stops there and the
   mission is **not ticked**: the failsafe is in control. When the failsafe *finishes* (landed), the
   decorator turns its SUCCESS into FAILURE, the guard fails, Root fails, and the run ends.
5. After a VO glitch (VO back within 3 s), `AllHealthy` succeeds again on the next tick, the guard
   succeeds, and the mission continues **where it was**.

### Re-entrant nodes: the one design rule

Because the guard can interrupt the mission at any tick, and `memory=False` restarts Sequences from
the first child, every mission step is a `Once` node: it records its own name in `ctx.done` when it
succeeds and from then on answers SUCCESS at once without doing anything. So after an interruption
the Mission Sequence quickly passes the finished steps and resumes the unfinished one. Steps keep
their progress too: a `GoTo` that was interrupted keeps its remaining waypoints and does not re-plan
from the start; a `SweepLane` keeps its statistics.

**Keep this rule when adding nodes**: a mission step must be safe to tick again after being
interrupted, and must not redo work it finished.

## 6. Every node, one by one

### Conditions (answer at once)

| Node | SUCCESS when | Used for |
|---|---|---|
| `NotAborted` | no abort reason has been set | once something has failed for good, stay in the failsafe |
| `BatteryAboveReserve` | battery > `reserve_battery_pct` (25 %) | below it: stop the mission and fly home |
| `VOHealthy` | the visual odometry is tracking | not tracking: the failsafe decides |
| `VOLostBriefly` | VO not tracking, for less than `vo_glitch_timeout_s` (3 s) | hover through short glitches |
| `MustLandNow` | battery ≤ `critical_battery_pct` (12 %) or VO lost ≥ 3 s (sets the abort reason) | land where you are |
| `PathClear` | nothing closer than `obstacle_stop_m` (0.5 m) straight ahead; once stopped, until it is 0.7 m away or gone ([near-range obstacle check](#near-range-obstacle-check)) | something in the way: the failsafe decides |
| `PathBlockedBriefly` | stopped for something ahead, for less than `obstacle_wait_s` (15 s); longer sets the abort reason "path blocked" | wait for a worker to walk on; give up on a lane blocked for good |
| `Airborne` | not on the ground | only fly home if flying |

### Actions

| Node | What it does | SUCCESS | FAILURE |
|---|---|---|---|
| `Preflight` | checks battery ≥ `min_start_battery_pct` (40 %) and VO tracking, then arms (ArduCopter: GUIDED, arm, take-off command) | armed | battery low, VO not tracking, or arming refused (aborts) |
| `Takeoff` | climbs to `altitude` (1.5 m) | within 0.1 m of it | – |
| `GoTo` (GoToEntry, Exit, TurnAround, ReturnHome) | flies through map waypoints on the VO position, following the straight line between them (cross-track correction); long legs turn to face the way first; optional final yaw | last waypoint reached (15 cm) and final yaw within 4° | – |
| `AlignToLane` | creeps forward at 0.15 m/s until both rack faces are seen, then centres with the lane follower | over the last 1 s: mean offset < 8 cm, mean heading < 4°, worst frame < 20 cm | not aligned within `align_timeout_s` (20 s) |
| `SweepLane` (Sweep in / Sweep out) | flies along the lane at `sweep_speed` (0.8 m/s) on the perceived centre line; slows down when off-centre; Sweep in brakes towards the turning point (speed = 0.5 × distance left); if the faces drop out it holds the lane on VO | reached its end (turning point, or the row start) | faces lost for `lane_lost_timeout_s` (5 s) away from the ends |
| `Hover` | holds position (zero velocity) | – (RUNNING until the guard stops ticking it) | – |
| `Land` / `MissionLand` | hands landing to the flight controller (ArduCopter LAND mode descends, detects touchdown, disarms) | landed and disarmed | – |

`FailsafeReturnHome` is `ReturnHome` that first records "battery low" as the abort reason.
`home_route` never cuts through a rack: from inside the racks it flies out along the lane axis to the
near cross-aisle, then across to home. (In a dead-end lane that is the only way out anyway.)

### The mission context

`MissionContext` (`rowpilot/mission.py`) is what nodes share: the vehicle, the layout, the parameters,
the per-tick snapshot `s`, the filtered lane estimate `lane`, the `done` set, the abort reason, the
lanes completed, and the **lane-centric localization** correction `y_bias`: inside a lane, pointing
along it, the lane centre's map y is known exactly, so the perceived offset says where the drone truly
is across the lane; the VO's y is nudged towards that (5 % per tick), which cancels VO's slow sideways
drift over a long mission.

## 7. What happens when things go wrong

| Situation | What the tree does | Tested by |
|---|---|---|
| VO drops out for under 3 s | `VOGlitch`: hover; when VO is back, the mission resumes at the same step, same waypoints | `test_short_vo_dropout_hovers_then_resumes`, `test_frequent_vo_glitches_resume_without_replanning` |
| VO lost for 3 s or more | `EmergencyLand`: land where it is (no position to fly home on) | `test_long_vo_dropout_lands_in_place` |
| Battery below 25 % | `ReturnAndLand`: fly home along the lane, land | `test_low_battery_returns_home_and_lands` |
| Battery below 12 % | `EmergencyLand` | |
| A step fails (cannot align, lane lost, arming refused) | the step sets the abort reason, `NotAborted` fails → `ReturnAndLand` (or nothing, if still on the ground) | |
| Battery below 40 % before take-off | `Preflight` fails, never takes off | `test_refuses_to_start_on_low_battery` |
| Something in the way (a worker, a pallet truck left in the lane) | slows down as it nears it, stops 0.5 m short (`Blocked`: hold); when it moves on, the mission resumes at the same step | `test_something_that_moves_on_is_waited_for` |
| ... still there after 15 s | aborts ("path blocked"): `ReturnAndLand` flies home, back out the way it came | `test_something_in_the_lane_for_good_stops_the_drone_then_it_flies_home` |
| ArduCopter disarms in flight (its own crash check) | the run ends as "crashed" | (Gazebo runs) |

### Near-range obstacle check

The mission had no obstacle handling before: the lanes were assumed clear. Now every tick
`MissionContext` measures `front_clearance`, how far the nearest thing is straight ahead, within the
drone's width (±0.3 m) and about its height (±0.3 m). It takes that from every depth sensor the drone has
(`Vehicle.obstacle_scan()`): the stereo depth and, on the Lacewing, the two VL53L8 time-of-flight
sensors, which see from 2 cm, where the stereo depth sees nothing (under ~25 cm). A vehicle without
`obstacle_scan` uses its lane scan.

- **Slowing down.** Every forward velocity the mission sends (`MissionContext.send`) is capped at
  `(clearance − 0.5 m) / 2.5 s`, at least 0.1 m/s: the flight controller answers about 0.5 s late and
  then with a 0.3 s lag, so the drone must start braking well before. At 0.8 m/s the cap starts to bite
  2.5 m out. In the Python simulator, over 10 seeds, the drone stops 7 cm or more short of the 0.25 m it
  needs at 0.8 m/s, and 4 cm or more short at 1.2 m/s.
- **Stopping.** Closer than `obstacle_stop_m` (0.5 m from the drone's centre, ~0.3 m from its nose)
  while flying forward, `PathClear` fails and `Blocked` holds position. If a gust or the obstacle
  pushes it closer, the drone backs off gently, at most 0.3 m (it cannot see behind). It stays stopped until
  the obstacle is 0.7 m away or gone. Turning on the spot close to a rack (the dead-end turn, 1 m from the
  end wall) does not count: only flying towards something does.
- **Giving up.** Blocked for more than `obstacle_wait_s` (15 s): "path blocked", and the drone flies home
  back out the way it came.

Try it in the Python simulator:

```bash
python -m rowpilot run --lanes 1 --obstacle 6:L1:0.2:0:24   # a worker in lane 1, gone after 24 s: waits, carries on
python -m rowpilot run --lanes 1 --obstacle 6:L1            # there for good: stops, gives up, flies home
```

A normal mission is about 5 s slower over six lanes, from the cap easing the drone towards each end wall.

Stereo depth makes small patches of false near matches where the images have little texture, so ahead of
the drone a surface counts only if enough points agree on it (`ardupilot.supported`): 150 depth points
(every second pixel; a 3 cm pole at 1.5 m gives several hundred) or 2 time-of-flight zones. The Lacewing
also sees part of its own frame at the top of its images, and matching there gave false points half a metre
ahead, so its own body is masked out of the stereo depth (§10). Gazebo, warehouse (2026-12-02): the Iris
swept 2 lanes twice with no stops, 1.3–2.7 cm RMS; the Lacewing, with the mask, its 2 lanes of 3 in a fleet with
the AGV with no stops, 1.4 / 1.9 cm RMS, 0.06–0.08 m worst.

In a fleet, other robots count too, from what they say of where they are (the fleet's radio): the drone stops
0.4 m further short of them, in a corridor 0.4 m wider, because they move. A few traffic rules (one-way lines in
the cross-aisle, waiting at lane mouths) keep them from meeting where the sensors cannot see: [fleets.md](fleets.md#how-they-keep-out-of-each-others-way).

## 8. Lane perception

`rowpilot/sensors.py` (`depth_to_lane_scan`) and `rowpilot/perception.py`.

1. **Depth image → points.** Every second pixel of the depth image becomes a 3D point, moved from the
   camera into the body frame (mount position and tilt), then levelled with the drone's roll and pitch.
2. **Keep the rack band.** Only points 0.6–2.4 m above the floor stay: the floor, what stands on it and
   the roof are not lane walls.
3. **Collapse to a scan.** Per direction (96 bins across the field of view), the nearest point: a
   horizontal "lidar" scan of the lane walls, in the body frame.
4. **Drop surfaces that face the drone** (rack ends, uprights, the end wall): along the scan, a lane wall
   moves mostly forward, a facing surface mostly sideways.
5. **Fit the two rack faces.** The scan is split into left and right of the lane direction; each side
   gets a robust line fit (RANSAC, nearest well-supported line wins), then both faces are fitted
   together with one shared slope (they are parallel), using the back half of the points (stock fronts
   line up, what sticks out does not).
6. **Sanity checks.** Faces must be one lane width apart (±25 cm) and not steeper than 35°. If anything
   is doubtful the answer is "don't know" (`valid=False`), never a guess.
7. **Output:** `lateral_offset` (m, positive = the lane centre is to the left) and `heading_error`
   (rad, positive = the lane runs to the left of the nose). `LaneFilter` smooths the heading (0.5 s),
   passes the offset straight through, and restarts after a gap of more than 1 s.

Where the drone has near-range sensors (the Lacewing's two VL53L8s), their points join the stereo depth's
(`ArduPilotVehicle.depth_scan`): a second source that still sees where the camera images have little texture
and stereo matching finds nothing. They are aimed as the Lacewing's design has them, which decides how much
of the racks they see; what they add in a Gazebo run is in its summary (`tof_frames_in_lane_scan`).

## 9. Control

`rowpilot/control.py`. All commands are body-frame velocities plus a yaw rate.

- **Lane follower** (Align, Sweep): PD on the lateral offset (`k_lat` 0.6, `kd_lat` 0.2, at most
  0.8 m/s sideways), P on the heading error (`k_yaw` 0.8, at most 0.8 rad/s), forward speed reduced
  when off-centre or misaligned (down to 20 %).
- **Waypoint following** (GoTo): speed proportional to the distance left along the line (`k_pos` 0.8,
  at most `transit_speed` 1.0 m/s), cross-track correction back onto the line (`k_cross` 0.9), turn on
  the spot first when more than 30° off on a long leg.
- **Altitude hold** in every command: vertical speed = 1.2 × height error, at most 0.8 m/s.

The gains are deliberately soft: ArduCopter follows GUIDED velocity targets with about 0.5 s dead
time and a 0.3 s lag (measured), and stiffer gains made the drone swing across the lane.

## 10. Localization: from cameras to the flight controller

1. **OpenVINS** (`vio_bridge/`, C++, OpenVINS as a library, no ROS) takes the stereo camera's two images
   (30 Hz) and **the flight controller's IMU** (200 Hz) and estimates the IMU's pose and velocity in its
   own global frame G. It publishes `/rowpilot/vio/odometry`. Neither drone uses a camera IMU:
   `rowpilot/fc_imu.py` asks ArduPilot for `HIGHRES_IMU` at 200 Hz on
   its second MAVLink port (SITL's TCP 5762; on the drone a 921600-baud serial link), turns it from FRD
   to FLU and stamps it in simulation time. ArduPilot stamps its samples with its boot time; the offset
   is constant (lock-step) and taken as the smallest difference to the simulation clock over the first
   2 s, as TIMESYNC would on the drone. The IMU sits at the airframe's centre of mass, level
   (`quad_sdf`'s `imu_link`). Config: `rowpilot/openvins_config.py` (generated from the same sensor
   description as the drone model; on the real drone put your Kalibr camera–IMU calibration in).
2. **vio_link** (`rowpilot/vio_link.py`) turns that into the body pose in the warehouse frame. The
   drone starts at the known home spot, so the fixed transform from G to the map is computed once from
   the first estimate: `T_M_G = T_M_B(home) · T_B_I · inv(T_G_I(first))`.
3. **To ArduPilot**: every estimate is sent as MAVLink `ODOMETRY` (frame LOCAL_FRD, child BODY_FRD).
   EKF3 is configured to take position, velocity, height and yaw from it (`EK3_SRC1_* = 6`,
   ExternalNav) and nothing from GPS or the compass (`ardupilot/gps_denied.parm`).
4. **Back to the tree**: `state()` reads EKF3's estimate (LOCAL_POSITION_NED, ATTITUDE), so the tree
   and the flight controller agree on where the drone is.

**The Lacewing** goes the same way with two Arducam OV9281 global-shutter mono cameras at its two lens
openings (front face, 30° down): 1280×800 at 30 fps (the sensor does 60), the
lens's 110° horizontal field of view (130° diagonal), simulated as ideal pinholes (`sensors.OV9281Stereo`).
OpenVINS tracks on the images halved (`downsample_cameras`), with its own config (`openvins_lacewing/` in
the build folder). The OV9281s give no depth: `rowpilot/stereo_depth.py` computes it from the pair
(OpenCV's semi-global block matching at 640×400, kept from 0.3 m) and publishes it where a depth camera
would, so the lane perception is the same. Matches at the far end of its search range are dropped: where it
finds nothing better (low texture at the top of the image) the matcher settles on its largest disparities, a
false surface at 0.25–0.27 m, so only depths from 0.3 m are kept. The drone also sees its own frame at the top
of its images: matching there gave points half a metre ahead, which narrowed the lane and looked like
obstacles. Its install projects its body (from the CAD) into the cameras and writes a **self mask**
(`self_mask_lacewing.png`): where the left camera sees the body, and every pixel whose match in the right image
could be on it; the matcher drops those pixels. On a recorded flight, the lane perception was valid in 99 % of
frames inside the lanes with the mask, 76 % without. Stereo matching also needs surfaces that do not repeat
evenly: a wall of identical ribs every 0.5 m was matched one rib off and seen half a metre ahead, which is why
the warehouse's walls have panels of uneven widths and signs on them. At the front corners, two ST VL53L8 multizone time-of-flight sensors (8×8 zones, 45°, 2 cm to
4 m; simulated as lidars with a ray per zone) are placed and aimed from the design's glTF, as its boards are.
Their points join the stereo depth for the lanes and the [near-range obstacle check](#near-range-obstacle-check). EKF3 also gets a Holybro PMW3901 optical-flow sensor and a
Waveshare TOF Laser Range Sensor Mini looking down (the PMW3901 measures flow only; `robots/lacewing/lacewing.parm`: `FLOW_TYPE 10`,
`RNGFND1_TYPE 100` fed by a one-beam lidar in Gazebo, with the real sensors' settings in comments) and
fuses the velocities from all of them (`EK3_SRC_OPTIONS 1`), with optical flow as the second velocity
source (`EK3_SRC2_VELXY 5`).

**The onboard computers, emulated.** The localization runs on each drone's own computer: a Radxa Cubie A7Z
on the Lacewing, or one of your own profile's (a Raspberry Pi 5 is the other board offered; the Iris runs on
the PC). `rowpilot/board.py` limits it to roughly that board's
compute: `vio_bridge` (and the Lacewing's stereo matching) is pinned with `taskset` to as many of the PC's
fastest cores as the board has big cores (4 / 2), and each frame's result is held back, in simulation
time, until slowdown × its processing time on the PC has passed; frames that arrive meanwhile are dropped
but the newest. The slowdown is the ratio of single-core Geekbench 6 scores: about 3.2 for the Pi 5 and
4.6 for the Cubie A7Z against the i9-14900HX this was tuned on (`ROWPILOT_PC_SCORE` for another PC).
Memory bandwidth, caches and thermal throttling are not modelled. `BOARD=pc` runs the localization on the
PC unlimited.

**Simulation only, the AGV: `imu_synth`.** The AGV has no flight controller, and OpenVINS uses its
D435i's IMU. Gazebo's IMU sensor reports wrong linear accelerations while the robot rotates if it sits away
from its link's origin, which made OpenVINS diverge in every turn. `rowpilot/imu_synth.py` keeps Gazebo's
gyro and computes the accelerometer from the physics (the sensor link's pose at 1 kHz), with BMI055-like
noise and bias. The drones' flight-controller IMU sits at its link's origin and does not need this.

## 11. Talking to ArduCopter

`rowpilot/ardupilot.py`, over MAVLink (pymavlink), `tcp:127.0.0.1:5760` in SITL:

| Action | MAVLink |
|---|---|
| Set the EKF origin (needed for GUIDED without GPS) | SET_GPS_GLOBAL_ORIGIN |
| Arm and take off | GUIDED mode (DO_SET_MODE), COMPONENT_ARM_DISARM, NAV_TAKEOFF |
| Fly | SET_POSITION_TARGET_LOCAL_NED with frame BODY_NED, velocity and yaw-rate only |
| Land | LAND mode (ArduCopter descends, detects touchdown, disarms) |
| Read state | HEARTBEAT (armed, mode), LOCAL_POSITION_NED, ATTITUDE, SYS_STATUS (battery) |
| Feed the VIO | ODOMETRY |

Two ArduCopter behaviours the vehicle code handles: a velocity target during NAV_TAKEOFF cancels the
climb, so velocity targets are held back until the drone is airborne; and on the ground velocity
targets do not make it climb (it disarms instead).

## 12. The simulators

| | Python simulator (`rowpilot/sim.py`) | ArduPilot SITL + Gazebo |
|---|---|---|
| Run | `python -m rowpilot run`, or the editor (*Python simulator*) | `./scripts/run_ardupilot_sim.sh`, or the editor (*Gazebo + ArduPilot + OpenVINS*) |
| Speed | a full mission in ~1 s | real time (~7 min for 6 lanes) |
| Flight dynamics | velocity loop with ArduCopter's measured dead time and lag, gusts | ArduCopter + Gazebo physics with the drone's model |
| Localization | VO with random-walk drift and scripted dropouts | OpenVINS on the rendered stereo images |
| Depth | rays against the rack faces, rack ends and end wall, with ragged stock | rendered (Iris) or stereo-matched (Lacewing) from the racks and their printed stock |
| Use | tests (CI), trying mission logic quickly | the real drone's software chain end to end |
| Log | the tree's nodes | the tree's nodes, ArduPilot's messages, and (in the editor) MAVLink, EKF3 and OpenVINS progress |

The behaviour tree, perception and control code are the same in both: they only see the `Vehicle`
interface (`state`, `arm`, `send`, `land`, `depth_scan`; `rowpilot/vehicle.py`).

### Isaac Sim in place of Gazebo (`SIM=isaac`)

`SIM=isaac ./scripts/run_ardupilot_sim.sh`, or *Isaac Sim + ArduPilot + OpenVINS* in the editor, swaps
Gazebo for NVIDIA Isaac Sim 4.5 and keeps everything else: ArduCopter SITL, OpenVINS (`vio_bridge`),
the behaviour tree, the topics and the run folder.

```mermaid
flowchart LR
    AP["ArduCopter SITL<br/>--model JSON"] -- "servo PWM, UDP 9002" --> IS["Isaac Sim<br/>isaac/warehouse_isaac.py"]
    IS -- "state (JSON), lock-step 1 kHz" --> AP
    IS -- "images, ToF scans, pose, clock<br/>TCP 9100" --> RL["rowpilot.isaac_relay<br/>(.venv-sim)"]
    RL -- "gz-transport, same topics as Gazebo" --> VIO["vio_bridge"]
    RL --> BT["rowpilot ardupilot"]
```

- **Same warehouse, Isaac Sim's look.** The layout is Gazebo's; the looks are Isaac Sim's. Each part gets
  an NVIDIA MDL material for what it is made of (`isaac_scene.look_for`: painted steel racks, galvanised
  decks, printed cardboard and plastic stock, concrete with a normal map), and NVIDIA's HDRI sky and a sun
  light the scene (Gazebo's shadowless roof is left out). Render cost per frame, the two cameras plus the
  follow view (RTX 4070 Laptop): about 25 ms headless. `--quality high` (global illumination) is for stills.
  `isaac/warehouse_isaac.py --preview <folder>` renders stills of the scene without ArduPilot.
- **Same geometry.** Isaac Sim does not load SDF, so `rowpilot/isaac_scene.py` reads the world
  `ardupilot/install.sh` generated (shapes, colours, textures; `WAREHOUSE_ARGS` included) and the Isaac app
  builds it in USD; a printed box gets the texture on every face, as Gazebo maps it.
- **Same protocol to ArduPilot.** ArduPilot's JSON SITL interface, which ardupilot_gazebo's plugin also
  uses, so `gps_denied.parm` and `lacewing.parm` carry over. One physics step per servo packet.
- **The Lacewing as one rigid body.** Mass, inertia, the collision box, its landing feet and its meshes come
  from what its install generated from the CAD (`lacewing.lacewing_quad`). The four rotors are forces: speed
  from the PWM with the Gazebo joint controller's response, thrust proportional to speed², and the yaw
  reaction of the Gazebo blades (`rowpilot/isaac_link.py:RotorThrust`). The props do not spin visually.
- **Its sensors.** The OV9281 pair is rendered; the stereo depth is matched from it outside Isaac Sim
  (`stereo_depth`), as in Gazebo. The rangefinder and the VL53L8s are cast as rays against the colliders
  (the floor, the racks' boxes, the walls): the rangefinder goes to ArduPilot in the JSON reply (`rng_1`),
  the VL53L8s to the relay as `gz.msgs.LaserScan`. The rays hit colliders, not what sticks out of the
  shelves, as Gazebo's lidars would.
- **OpenVINS uses the flight controller's IMU**, as in Gazebo: `fc_imu` relays ArduPilot's, which comes
  from the physics through the JSON interface.
- **The window.** Isaac Sim renders headless; a window (`rowpilot/isaac_view.py`) shows a level camera following the drone and its cameras live, as the Gazebo window does. `ISAAC_WINDOW=1` opens Isaac Sim's own window instead, where the desktop allows it: on a desktop running on software rendering (`glxinfo -B` says llvmpipe), Isaac Sim cannot create its Vulkan window and crashes.
- **The relay** exists because Isaac Sim ships its own Python, which cannot load the system's
  gz-transport bindings. It republishes the stream on `/rp_lacewing/{left,right,chase}`, the VL53L8s'
  topics, `/world/warehouse/pose/info` and `/world/warehouse/clock`.
- **Status:** the scene builds and renders with the Lacewing, and its rangefinder and VL53L8 rays read; a full
  flight in Isaac Sim has not been made yet.

Things to check on a first run: the image stamps against the IMU (rendering is set to synchronous so
that an image belongs to the step it is stamped with), and the real-time factor that `isaac.log`
prints every 10 simulated seconds.

## 13. What each run saves, and where

| Run | Folder | Files |
|---|---|---|
| Python simulator | the `--out` folder you give, e.g. `runs/nominal/` | `path.png` (the path plot), `summary.json`, `events.jsonl`, `trace.csv` |
| Editor, Python simulator | kept in the editor while it runs (the Log tab, the map) | not saved to disk |
| Editor, Gazebo | `runs/editor-<date>-<time>-<id>/` | as a terminal Gazebo run, plus `tree.json` (the tree that flew) |
| ArduPilot + Gazebo | `runs/ardupilot-<date>-<time>/` | `path.png`, `summary.json`, `events.jsonl`, `trace.json`, `logs/*.BIN` (ArduPilot dataflash log), `gazebo.log`, `arducopter.log`, `openvins.log`, `fc_imu.log` (the Lacewing: `stereo_depth.log`; the AGV: `imu_synth.log`) |
| ArduPilot + Isaac Sim | `runs/ardupilot-<date>-<time>/` (editor: `runs/editor-...`) | as above, with `isaac.log` and `isaac_relay.log` in place of `gazebo.log` |
| Camera views | `docs/views/` (or `--out`) | from `scripts/camera_views.py` |

`runs/` is not committed to git. The pictures in the README are copies kept in `docs/`.

- **`path.png`**: the warehouse from above, the racks in colour, the true path in blue, what the drone
  believed (VO estimate) dashed orange, the end wall, home and the end point; the title has the outcome,
  lanes done, time, battery and the worst distance from the lane centre.
- **`summary.json`**: outcome, duration, battery left, lanes completed, RMS and worst distance from the
  lane centre (against ground truth), how often the near-range check stopped the drone (`obstacle_stops`).
  Gazebo runs also give the nearest anything came straight ahead in flight (`min_clearance_m`) and, for a
  drone with VL53L8s, the share of ticks they had points (`tof_frames_with_points`) and points in the lane
  scan (`tof_frames_in_lane_scan`).
- **`events.jsonl`**: one line per event: every node's status change and every log line, with time.
  This is what a node editor would replay.
- **`trace.json` / `trace.csv`** (10 Hz): estimated and true pose, height, battery, active node, lane
  estimate, commands sent; in Gazebo also `clearance` (straight ahead) and, with VL53L8s, what each source sees
  ahead (`depth_clearance`, `tof_clearance`), their nearest return (`tof_min_range`) and point counts.
- **ArduPilot `.BIN`**: everything inside the flight controller (attitude, rates, motor outputs, EKF,
  vibration). Open it with MAVExplorer or UAV Log Viewer (plot.ardupilot.org).

## 14. What the cameras see

**Live, in the Gazebo window.** `run_ardupilot_sim.sh` opens Gazebo with its own layout
(`ardupilot/gui.config`): the 3D view follows the drone, and screens on the right show its stereo camera's
left image (what OpenVINS tracks) and its depth image colour-coded (blue near, red far;
`rowpilot/depth_view.py` converts it for display). Drag or resize the screens as you like; close one with
its ×. The 3D view can be moved with the mouse (that stops the following; right-click the drone → Follow to
resume).

![What the Lacewing's left camera sees in a lane](views/lane-left.png)

**Saved pictures.** `scripts/camera_views.py` saves the cameras' current images from a running simulation:

```bash
GZ_IP=127.0.0.1 PYTHONNOUSERSITE=1 .venv-sim/bin/python scripts/camera_views.py --out docs/views --prefix lane-
```

Turning round at the end wall, the cameras see mostly the wall, with fewer features to track and no rack
faces. Turns are short (≈6 s) and the drone holds position on OpenVINS meanwhile; on a real drone this is the
place to watch OpenVINS closely.

## 15. Parameters you may want to change

| What | Where | Default |
|---|---|---|
| Flight height, sweep and transit speed | `MissionParams` in `rowpilot/mission.py` | 1.5 m, 0.8 m/s, 1.0 m/s |
| Battery thresholds | `MissionParams` | start ≥ 40 %, reserve 25 %, critical 12 % |
| VO glitch tolerance, align and lane-lost timeouts | `MissionParams` | 3 s, 20 s, 5 s |
| Warehouse size, lanes, closed or open ends, how close to the end wall | `WarehouseLayout` in `rowpilot/layout.py` (or `--lanes`, `--length`, `--path-width`, `--open-ends`) | 6 lanes, 13.3 m, 1.6 m, closed, 1.0 m |
| Controller gains | `rowpilot/control.py` | see §9 |
| A profile's sensors and airframe | its `robot.yaml` ([robots.md](robots.md)) | the Iris: stereo camera 20 cm ahead, 15° down |
| Lacewing mass, thrust | `MASS_KG`, `MAX_THRUST_N` in `rowpilot/lacewing.py` | 1 kg, 10 N per motor (estimate); the rest from its CAD (not public) |
| Lacewing sensor placement | `private/lacewing/sensors.json`, beside its CAD (not public) | stereo camera on the front face, 30° down; optical flow and rangefinder underneath |
| ArduCopter frame, battery, rate gains | `robots/lacewing/lacewing.parm`; the Iris: ArduPilot's `gazebo-iris.parm` | |
| GPS-denied EKF3 setup | `ardupilot/gps_denied.parm` | |

## 16. Adding a node to the tree

Example: take a photo of every bay of the racks.

1. Write the node in `rowpilot/mission.py`. A mission step subclasses `Once` (so it is re-entrant):
   implement `start()` (called when it starts, or resumes after an interruption) and `run()` (called
   every tick; return `Status.RUNNING`, `Status.SUCCESS`, or `self.fail("reason")`). A check subclasses
   `Condition` and implements `check()`.
2. Read the world only from `self.ctx.s` (the tick's snapshot) and `self.ctx.lane`; act only through
   `self.ctx.send(Command(...))` or the vehicle's `land()` / `arm()`.
3. Put it into `build_tree` where it belongs (e.g. after `Sweep in` in each lane's Sequence).
   To offer it in the editor's palette too, add a `NodeType` for it to `NODE_TYPES` in
   `rowpilot/editor/nodes.py` (its category, a one-line help, its parameters and a builder), and, if
   the mission tree uses it, the same step to `_add_lane` / `default_graph` there:
   `tests/test_editor.py` checks that the editor's mission tree still equals `build_tree`.
4. Log with `self.log("...")`: it appears in the console, in `events.jsonl` and in the node's
   `feedback_message`.
5. Add a test in `tests/test_mission.py` that runs a mission in the Python simulator and checks the
   events (see the existing tests), and run `pytest -q`.

## 17. The warehouse AGV

A second robot on the same framework (`rowpilot/agv.py`): a warehouse AGV (automated guided vehicle), a long
low chassis (1.5 x 0.6 m) that drives the lanes on a guide line painted down the middle of each one, which a
sensor under its front follows, and drives and turns on its wheels in the cross-aisle. It carries a D435i at
its front. It runs in the Python simulator and in Gazebo (below).

**Plain motor control.** The tree sends a forward speed and a turn rate (`Command.vx`, `Command.yaw_rate`;
`vy` and `vz` are ignored), answered with a 0.25 s motor lag. No flight controller, no MAVLink.

**What the simulator models** (`AgvSim`, a `SimVehicle` underneath for the depth camera, the visual
odometry and the battery):
- off a line it drives and turns on the spot; touching a rack or the wall is a crash;
- it picks up a lane's guide line when its chassis reaches the line start lined up within 6 cm and 4 deg;
  worse, its line sensor misses the line and it makes a safety stop (it never drives into a lane unguided);
  on the line it moves only along the lane; past the end of the line it makes a safety stop; reversing off
  the line start puts it back in the cross-aisle;
- `VehicleState.on_line` is its line sensor: which lane's line it is on;
- obstacles (`AgvConfig.obstacles`: position, radius, from/until) are seen by the depth camera and
  are a crash if driven into.

**Localization.** On a line: the line fixes y and heading, wheel odometry gives x. Off a line: wheel
odometry (`WheelOdometry`: a scale error per run on distance and turning, noise per metre and per radian)
from where it left the line, or from the dock; the trips are short (2-4 m) and every line start
re-localizes it. Visual odometry (OpenVINS) runs as an independent check: `LocalizationOK` needs it off a
line, so a long loss there stops the AGV (it could not tell whether its wheels slip). Why the wheels lead
off a line: in Gazebo, OpenVINS on the AGV was 10-20 cm off after every start and stop and up to 1.3 m over
a run, against 3.3 cm for the wheels. (On the drone it stays within 0.15 m over a 150 m flight; the AGV's
step-wise velocity changes in Gazebo may be what upsets it: not investigated further. The run's `trace.json` has OpenVINS's position as `vio_x`, `vio_y`.)

**The tree** (`build_agv_tree`; in the editor, the default tree for the AGV):

```
Root (Sequence)
├── SafetyGuard (Selector)
│   ├── AllHealthy: NotAborted, BatteryAboveReserve, LocalizationOK
│   └── Failsafe
│       ├── PoseGlitch: VOLostBriefly -> Stop                        off a line: wait it out
│       ├── EmergencyStop: MustStopNow -> StopHere                   battery critical / lost > 3 s off a line
│       └── ReturnAndDock: MotorsOn -> ReverseOut -> ReturnToDock -> Dock   low battery, a failed step
└── Mission: Preflight, Lane 1 .. Lane n, ReturnToDock, Dock
    Lane k: GoToLineStart -> PickUpLine -> DriveAlongLine -> ReverseOut
```

| Node | What it does |
|---|---|
| `GoToLineStart` | along the AGVs' driving line in the cross-aisle (front 1.5 m short of the line starts) to the lane's line, facing along it |
| `PickUpLine` | drives on, steering on visual odometry; 0.25 m before the line start it checks 3 cm / 2.5 deg, else backs up and retries (3 tries) |
| `DriveAlongLine` | to 0.5 m short of the line's end, slowing down near it; stops 0.45 m from anything in the way, waits, gives up after 60 s ("lane blocked") |
| `ReverseOut` | back along the line and off it; the lane counts as done |
| `ReturnToDock`, `Dock` | along the driving line to the dock; stop, motors off |
| `Stop`, `StopHere` | stand still (waiting); stop and switch the motors off |

The run ends when the motors are off (`at_rest`), not when it stands still: it stands still while it
waits for a worker to move.

**Results** (default settings, `tests/test_agv.py`): every lane, docked (within 0.3 m: the way back
from the last lane, up to 10 m with turns, is on wheel odometry alone; a dock's guide would do the rest), ~330 s and 11 % of the
battery for six lanes; 30 of 30 seeds complete. Waits for a worker and carries on; abandons a lane
blocked for good and docks; docks on a low battery; on a line a loss of visual odometry does not
matter, off a line a short one is waited out and a long one stops it.

**In Gazebo** (`rowpilot/agv_gazebo.py`; `VEHICLE=agv scripts/run_ardupilot_sim.sh`, or the editor):
- the model (`agv_sdf`: a yellow chassis with bumpers, drive wheels, castors, a line sensor and a warning
  light; with the D435i rig on a post at the front, `rp_agv_sdf`) has no gravity and no collision shapes;
  Gazebo's VelocityControl moves it at the body velocity it is sent;
- `AgvGazebo` is its motor controller and line follower, at 100 Hz on Gazebo's true pose and clock, with
  the same rules as the Python simulator (`agv.mount`, `floor_collision`, `past_line_end`, `off_line_start`):
  on a line it holds the AGV on the lane's centre and lets it move only along it;
- no ArduPilot: the tree drives the motors directly. OpenVINS runs on the Gazebo cameras with the IMU
  from `imu_synth`, as for the drone; at the dock the AGV nudges forwards and back a few centimetres
  until OpenVINS initialises (its static initialisation waits for a jolt);
- results (2026-12-02): alone, two lanes done and docked in 112 s; in a fleet with the Lacewing, its lane
  done and docked.

**Limits.** With three times the default wheel-odometry error, the error in its own estimate exceeds the
6 cm tolerance of the line starts in most runs and it meets them misaligned (its line-up check passes on a
wrong estimate). The depth camera does not help here: at the rack ends it sees their ragged ends, and mixing
it in made the line-up worse (measured: 2.8 cm error instead of 1.8 cm). A real AGV would want a fix at each
line start: a marker, or its line sensor finding the line over a wider field.

