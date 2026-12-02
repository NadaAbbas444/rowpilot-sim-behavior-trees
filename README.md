# rowpilot-sim-behavior-trees

<p align="center">
  <picture>
    <source srcset="docs/logo/rowpilot-logo-dark.png" media="(prefers-color-scheme: dark)" />
    <img src="docs/logo/rowpilot-logo.png" alt="rowpilot: warehouse robots &amp; simulator" width="520" />
  </picture>
</p>

[![Tests](https://github.com/NadaAbbas444/rowpilot-sim-behavior-trees/actions/workflows/test.yml/badge.svg)](https://github.com/NadaAbbas444/rowpilot-sim-behavior-trees/actions/workflows/test.yml)
![Python 3.10+](https://img.shields.io/badge/python-3.10%2B-3776ab)
[![License: MIT](https://img.shields.io/badge/license-MIT-lightgrey)](LICENSE)

**Robots for GPS-denied warehouses, flown by behaviour trees.**

A drone that flies the aisles ("lanes") between the shelf racks of a warehouse, where there is no GPS: it scans every lane, for example to photograph the stock. The lanes are dead ends by default: the drone flies into each lane, turns round short of the end wall and flies back out the same way. It localizes with visual-inertial odometry, keeps itself centred in each lane using the racks it sees in its depth image, and runs the mission as a **behaviour tree** that handles a low battery, lost tracking and something in its way safely. A warehouse AGV that follows painted guide lines shares the same framework, and any mix of drones and AGVs can work the warehouse together.

The core of this repo is the part that does not depend on a simulator or the hardware: perception, control, the behaviour tree, and a lightweight simulator behind the same `Vehicle` interface the ArduPilot simulation uses. It runs anywhere with Python 3.10+ and is covered by tests and CI. The full simulation (ArduPilot SITL + Gazebo + OpenVINS) runs on Ubuntu 22.04; NVIDIA Isaac Sim is optional.

**See it in action: [the showcase page](https://nadaabbas444.github.io/rowpilot-sim-behavior-trees/)** (the robots close up, the editor, and every document).

![The Lacewing in a warehouse lane, in Isaac Sim: racks of printed stock on both sides and the AGV's guide line on the floor](docs/media/isaac-lacewing.jpg)

**New here? Start with [docs/setup.md](docs/setup.md)**: setting it up on your laptop and running everything, step by step.

## Documentation

| | |
|---|---|
| [docs/setup.md](docs/setup.md) | **set up and run everything**: the Python simulator, the editor, Gazebo + ArduPilot + OpenVINS; stopping and cleaning up; troubleshooting |
| [docs/editor.md](docs/editor.md) | the behaviour tree editor: using it, how it is built, its API |
| [docs/reference.md](docs/reference.md) | every command, script, option and environment variable; ports and processes |
| [docs/fleets.md](docs/fleets.md) | **several robots in one warehouse**: any mix of drones and AGVs, in the editor, the Python simulator and Gazebo; each its own tree, localization and mission; shared positions and traffic rules; or your own multi-robot code |
| [docs/scenarios.md](docs/scenarios.md) | **a whole setup in one YAML file**: the warehouse, the mission's parameters, the robots with their spots, lanes and trees; for the editor, the Python simulator and Gazebo |
| [docs/docker.md](docs/docker.md) | **everything in Docker**: the editor and the full simulation without installing Gazebo, ArduPilot or OpenVINS on your computer |
| [docs/robots.md](docs/robots.md) | **fly your own drone**: a robot profile (`robot.yaml`) with its airframe, sensors, ArduPilot parameters and your own localization, no code |
| [docs/how-it-works.md](docs/how-it-works.md) | the whole system: processes and topics, the behaviour tree node by node, failsafes, how the drone finds each lane, perception, control, localization, what each run saves |
| [docs/bt/](docs/bt/) | behaviour tree diagrams |

## Quick start

| | |
|---|---|
| Python simulator (any OS, 5 min) | `pip install -e ".[dev,plot]"` then `python -m rowpilot run --out runs/nominal` |
| The editor (+ Node.js 18) | `cd web && npm ci && npm run build && cd ..` then `python -m rowpilot editor`, open http://127.0.0.1:8000 |
| Gazebo + ArduPilot + OpenVINS (Ubuntu 22.04) | `./scripts/setup_ardupilot_sim.sh` once, then `./scripts/run_ardupilot_sim.sh` or *Run settings → Gazebo* in the editor |
| All of it in Docker (nothing installed locally) | `docker/rowpilot.sh build` once, then `docker/rowpilot.sh editor` or `docker/rowpilot.sh sim FLEET="iris agv"` ([docs/docker.md](docs/docker.md)) |

Full steps: [docs/setup.md](docs/setup.md).

![Low-battery run: three lanes swept, then back home along a lane and landed](docs/low-battery-run.png)

*`python -m rowpilot run --battery 45`: the battery reaches the reserve in lane 3, so the tree turns round, flies back out of the dead-end lane (never through a rack) and home, and lands. Blue is the true path; dashed orange is what visual odometry believed.*

## Run it (Python simulator)

```bash
python3 -m venv .venv && source .venv/bin/activate   # Ubuntu: sudo apt install python3-venv if missing
pip install -U pip && pip install -e ".[dev,plot]"
python -m rowpilot tree                                    # print the behaviour tree
python -m rowpilot run --out runs/nominal                  # the full 6-lane warehouse
python -m rowpilot run --battery 45 --out runs/low-battery # returns home on the reserve
python -m rowpilot run --vo-dropout 60:1.5 --vo-dropout 200:10 --out runs/vo
python -m rowpilot run --lanes 1 --obstacle 6:L1:0.2:0:24 --out runs/obstacle  # a worker in lane 1 for 24 s
python -m rowpilot run --fleet 3 --out runs/fleet          # three drones sharing the lanes
pytest -q
```

Each run writes `events.jsonl` (every node's status changes and log lines), `trace.csv` (true and estimated pose, battery and active node at 10 Hz), `summary.json` and `path.png`.

## The robots

| | Lacewing | Iris | Warehouse AGV |
|---|---|---|---|
| What | quad X drone designed by Mohamed Keshk (its CAD is not public, see below) | ardupilot_gazebo's Iris quadcopter | a guide-line AGV, 1.5 × 0.6 m |
| Flies / drives | ArduCopter, GPS-denied | ArduCopter, GPS-denied | plain motor control, no flight controller |
| Localization | two Arducam OV9281 global-shutter cameras (front, 30° down) + the flight controller's IMU: OpenVINS → EKF3, fused with a PMW3901 optical-flow sensor and a rangefinder looking down | a D435i-like stereo camera (front, 15° down) + the flight controller's IMU: OpenVINS → EKF3 | its guide line in a lane (position across it and heading), wheel odometry along it and in the cross-aisle; OpenVINS on its D435i as a check |
| Lane perception | depth matched from the OV9281 pair on its onboard computer, its own body masked out; two VL53L8 time-of-flight sensors at the front corners | rendered depth | its guide line |
| Onboard computer (emulated) | Radxa Cubie A7Z | this PC | this PC |
| Runs on | the user's machine with its CAD; Gazebo and Isaac Sim | any machine; Gazebo | any machine; Gazebo |

Each drone is a **robot profile** (`robots/lacewing/`, `robots/iris/`), and a drone of your own is one more: its airframe, sensors, ArduPilot parameters, onboard computer and localization (OpenVINS, or a command of yours) in a `robot.yaml`, no code. With no drone named, the Lacewing flies where its CAD is, else the Iris. See [docs/robots.md](docs/robots.md).

**The Lacewing's design is not public.** It was designed by **Mohamed Keshk** (mohamed.t.keshk@gmail.com): to fly it in the simulation, ask him for the CAD (a SolidWorks `sw_urdf_exporter` folder), then put it at `private/lacewing/` (ignored by git) or point `LACEWING_CAD` at it. Nothing taken from it is in this repository: `rowpilot/lacewing.py` reads it when the Gazebo files are generated (rotor positions and spin, body shape, colour and mass distribution, turned to rowpilot's axes, and the mask of where its cameras see its own body), into the build folder. Without the CAD the Lacewing is simply not offered and the Iris flies. Where its sensors are is kept beside the CAD in `private/lacewing/sensors.json`, also not public; the cameras' resolution, field of view and frame rate are the OV9281's. Estimated: 1 kg all up, ~10 N per motor, the battery (6S 2200 mAh).

## The warehouse AGV

The same framework drives a ground robot: a **warehouse AGV** that follows a guide line painted down the middle of each lane and drives on its wheels in the cross-aisle. It is driven by plain motor control (a forward speed and a turn rate) and has its own mission tree with the drone's safety guard:

```
Lane k: GoToLineStart -> PickUpLine -> DriveAlongLine -> ReverseOut      (then ReturnToDock, Dock)
```

- **On a line** it does not steer: it drives to the end of the line and reverses back out. The line fixes its position across the lane and its heading, and the wheels measure how far along it is.
- **Off a line** it goes by its wheel odometry, from where it left the line (or the dock): the trips are short and every line start re-localizes it. OpenVINS runs as an independent check: lost for long off a line, the AGV stops.
- **Picking up a line**: it lines up in the cross-aisle and drives on; just before the line start it checks it is lined up (3 cm, 2.5 deg) and otherwise backs up and tries again (three tries). Missing the line, or running past its end, is a safety stop.
- **Failsafes**: an obstacle on the line (a worker, a pallet truck) is waited for, and a lane blocked for good is abandoned (reverse out, back to the dock); a low battery reverses out and docks; a short loss of visual odometry off a line is waited out, a long one stops it.

```bash
python -m rowpilot run --robot agv --out runs/agv          # the Python simulator
python -m rowpilot tree --robot agv
VEHICLE=agv ./scripts/run_ardupilot_sim.sh                 # Gazebo + OpenVINS, no ArduPilot needed
```

In the editor: *Run settings* → *Robot* → *Warehouse AGV* loads its mission tree and its nodes in the palette. Details: [docs/how-it-works.md](docs/how-it-works.md#17-the-warehouse-agv).

![The AGV's mission: every lane along its guide line and back, along the cross-aisle between lanes, docked](docs/agv-run.png)

## Behaviour tree editor

Draw or change the tree in the browser, run it and watch every node live: running nodes light up, each node keeps its own log, and a map shows the flight. Run it in the fast Python simulator, or in the full chain (Gazebo + ArduPilot SITL + OpenVINS), with ArduPilot's, EKF3's and OpenVINS's messages in the log next to the tree's. React + React Flow page, FastAPI server running the same tree code. **[docs/editor.md](docs/editor.md)**

```bash
pip install -e ".[editor]"
cd web && npm ci && npm run build && cd ..
python -m rowpilot editor          # http://127.0.0.1:8000
```

![The editor running the mission: active branch in amber, done in green, per-node log and map](docs/editor/editor-run.png)

## How it works

| Piece | File | What it does |
|---|---|---|
| Layout | `rowpilot/layout.py` | Warehouse geometry: lanes, racks, cross-aisle, home. Lanes closed at the far end (default: in and back out of each lane) or open at both ends (`--open-ends`: serpentine) |
| Lane perception | `rowpilot/perception.py` | Horizontal depth scan → distance from the lane centre and heading error. RANSAC line fit for each rack face, nearest face wins, both faces fitted together with a shared slope, sanity checks (parallel faces, correct lane width). Says "don't know" rather than guessing |
| Control | `rowpilot/control.py` | Lane follower (PD on the sideways offset, P on heading, slows down when off-centre); waypoint path following with cross-track correction |
| Mission | `rowpilot/mission.py` | The behaviour tree (py_trees), plus lane-centric localization: inside a lane, the perceived offset corrects the VO cross-track drift |
| Vehicle interface | `rowpilot/vehicle.py` | `state()`, `arm()`, `disarm()`, `send(velocity)`, `depth_scan()`, which is all the mission needs |
| Simulator | `rowpilot/sim.py` | Velocity-loop lag, gusts, drifting VO with dropouts, battery drain, depth rays hitting the rack faces, rack ends and the end wall. Keeps ground truth for tests |
| Runner | `rowpilot/runner.py` | Ticks the tree at 10 Hz and records per-node events (`on_event` streams them live) |

### The behaviour tree

![The behaviour tree](docs/bt/tree.png)

![One lane, step by step](docs/bt/lane.png)

![One tick of the tree](docs/bt/tick.png)

*Drawn from the code by `python scripts/bt_diagrams.py`; [docs/how-it-works.md](docs/how-it-works.md) explains every node.*

```
Root (Sequence, re-evaluated every tick)
├── SafetyGuard (Selector)
│   ├── AllHealthy: NotAborted, BatteryAboveReserve, VOHealthy
│   └── Failsafe (ends the run when it finishes)
│       ├── VOGlitch: VOLostBriefly → Hover               pause, then resume the mission
│       ├── EmergencyLand: MustLandNow → LandHere         battery critical / VO lost > 3 s
│       └── ReturnAndLand: Airborne → ReturnHome → Land   low battery / a mission step failed
└── Mission (Sequence)
    ├── Preflight, Takeoff
    ├── Lane 1: GoToEntry → Align → Sweep in → TurnAround → Sweep out → Exit
    │           (open lanes: GoToEntry → Align → Sweep → Exit)
    ├── … one subtree per lane
    └── ReturnHome, Land
```

The guard is ticked before the mission on every tick, so a failing check interrupts whatever is running. That is why mission nodes are **re-entrant**: each remembers when it has finished, so after a VO glitch the mission continues from the node it was in instead of starting over. This is the main design rule to keep when adding nodes.

### What the tests check

- Perception matches the true offset and heading across positions and angles, including lane entries seen from the cross-aisle, and is never confidently wrong in hard poses.
- Full missions against ground truth: every lane swept and landed; dead-end lanes flown in and back out without nearing the end wall, open lanes still serpentine; the whole 6-lane warehouse on one battery; strong gusts (0.5 m/s rms, with the flight controller's measured delay) without hitting a rack; return home on a low battery; hover and resume on a short VO dropout; land in place on a long one; refusing to take off on a low battery.
- The AGV, fleets of any mix, scenarios, robot profiles, the generated worlds, the Isaac Sim link and the editor's API.

## ArduPilot SITL + Gazebo

The behaviour tree flies ArduCopter SITL in the Gazebo warehouse, with each drone's own sensors and estimator chain:
Gazebo stereo camera + the flight controller's IMU (over MAVLink) → OpenVINS on the emulated onboard computer (no ROS) → MAVLink ODOMETRY → ArduPilot EKF3 (ExternalNav, GPS-denied) → GUIDED velocity targets from the tree.

| Piece | File |
|---|---|
| Robot profiles: the Lacewing (from its CAD on your machine), the Iris, your own | `robots/`, `rowpilot/robots.py`, `rowpilot/lacewing.py` |
| Airframes generated by code (quad X, ArduPilotPlugin rotors) | `rowpilot/airframe.py` |
| Warehouse world: racks with printed stock (cartons, totes), back panels, guide lines, concrete floor, walls, roof | `rowpilot/gazebo_world.py`, `rowpilot/warehouse_assets.py` |
| Stock sticking out into the lanes up high (`overhang: light` / `heavy`), never below 1.85 m; the same in Gazebo, Isaac Sim and the Python simulator | `rowpilot/overhang.py` |
| OpenVINS config: each robot's stereo camera and IMU | `rowpilot/openvins_config.py` |
| VIO bridge: stereo pair + IMU → OpenVINS → odometry | `vio_bridge/` |
| The flight controller's IMU for OpenVINS (ArduPilot's, over MAVLink) | `rowpilot/fc_imu.py` |
| Depth from the Lacewing's OV9281 pair (stereo matching, its own body masked out) | `rowpilot/stereo_depth.py` |
| The onboard computers (Radxa Cubie A7Z, Raspberry Pi 5), emulated on the PC | `rowpilot/board.py` |
| OpenVINS pose → warehouse frame | `rowpilot/vio_link.py` |
| The AGV's D435i accelerometer computed from the physics (simulation only) | `rowpilot/imu_synth.py` |
| `ArduPilotVehicle` (MAVLink: ODOMETRY to EKF3, GUIDED take-off and velocity targets, LAND mode) | `rowpilot/ardupilot.py` |
| ArduCopter parameters for GPS-denied flight, and the Lacewing's frame, battery and rate gains | `ardupilot/gps_denied.parm`, `robots/lacewing/lacewing.parm` |

```bash
./scripts/setup_ardupilot_sim.sh                                 # once: ArduPilot SITL, ardupilot_gazebo, OpenVINS, the bridge, .venv-sim
./scripts/run_ardupilot_sim.sh ~/ardupilot ~/ardupilot_gazebo    # opens Gazebo and flies the default drone; results in runs/ardupilot-<time>/
VEHICLE=iris ./scripts/run_ardupilot_sim.sh                      # the Iris (no private files needed)
FLEET="lacewing agv" WAREHOUSE_ARGS="--lanes 3" ./scripts/run_ardupilot_sim.sh   # a drone and the AGV together
```

**Results** (Gazebo, warehouse, scored against Gazebo ground truth, 2026-12-02):

| Run | Outcome |
|---|---|
| Iris, 2 lanes (twice) | completed both times, 1.3–2.7 cm RMS from the lane centre, 0.08–0.11 m worst, no obstacle stop, ~125 s |
| Lacewing, all 6 lanes | completed, 1.4–5.3 cm RMS from the lane centre, 0.28 m worst, 4 brief obstacle stops, 349 s |
| Lacewing, 2 lanes | completed, 2.7 / 3.5 cm RMS |
| Lacewing + AGV, 3 lanes (twice) | both completed every time; the Lacewing's lanes 1.4 / 1.9 cm RMS, 0.06–0.08 m worst, no obstacle stop; the AGV's lane done and docked |
| AGV alone, 2 lanes | completed and docked, 112 s |

![The Lacewing in ArduPilot SITL + OpenVINS in Gazebo: dead-end lanes, each flown in and back out, then home and landed](docs/lacewing-gazebo-run.png)

How the whole system works (processes and topics, the behaviour tree node by node, failsafes, perception, control, localization, what each run saves): **[docs/how-it-works.md](docs/how-it-works.md)**.

Each run folder has `gazebo.log`, `arducopter.log`, `openvins.log`, `fc_imu.log` (the Lacewing also `stereo_depth.log`), `events.jsonl`, `trace.json` (estimate, ground truth, lane estimate and commands at 10 Hz), `summary.json` and `path.png`. `HEADLESS=1` runs without the Gazebo window; `GPU=0` keeps the default OpenGL renderer; `BOARD=pc` runs the localization on the PC unlimited instead of on the emulated onboard computer.

Things learned getting it to fly, all handled in the scripts and code:
- **GPU rendering.** On a hybrid-graphics laptop OpenGL falls back to llvmpipe (CPU) and the cameras slow Gazebo to a fraction of real time. The run script uses NVIDIA PRIME offload when there is an NVIDIA GPU: 1.0× real time.
- **1 kHz physics.** In SITL the IMU rate is the physics rate, and ArduCopter's pre-arm check needs it ≥ 1.8 × its 400 Hz loop: 400 Hz physics never arms.
- **gz-transport on loopback** (`GZ_IP=127.0.0.1`): with several network interfaces (Wi-Fi, docker0) the GUI's "starting world" message can miss the server, which then waits forever. Gazebo also sometimes segfaults at start-up (a getenv race in gz-transport); the run script restarts it.
- **Take-off.** A GUIDED velocity target cancels ArduCopter's NAV_TAKEOFF climb, and on the ground ArduCopter does not climb on velocity targets (it disarms). The vehicle holds velocity targets back until the take-off is airborne.
- **Stereo matching needs a world that does not repeat, and must not see the drone.** Evenly spaced wall ribs were matched one rib off and seen as a wall half a metre ahead; open racks let the cameras see through into the next lane; and the Lacewing sees its own frame at the top of its images. The walls have uneven panels and signs, the racks a back panel, and the Lacewing's own body is masked out of its depth: in the lanes its lane perception went from 76 % to 99 % valid frames.
- **Visual features.** The stock is printed (tape, labels, barcodes, several looks per colour) and the floor is concrete with aggregate, cracks and tyre marks, so the cameras have something to track and match at every distance. SDF's default metalness (0.5) renders a floor dark and featureless; it is set to 0.
- **Gazebo's IMU accelerometer is wrong while a robot rotates** if the sensor sits away from its link's origin: OpenVINS diverged in every turn. The AGV's accelerometer is computed from the physics instead; the drones use the flight controller's IMU, at its link's origin, which Gazebo gets right.
- **ZUPT only before take-off.** Hovering or creeping, the image barely changes and OpenVINS's zero-velocity test passes for a drone that is not standing still.
- **Generated rotors.** The rotor model is the Iris's (a joint spun at ArduPilot's commanded speed, two lift-drag blades), with the blade area set for the drone's thrust; the Iris's blade-shaped rotor inertia shook a light body apart, so generated rotors are discs with a matching speed-loop gain.
- **The flight controller's response.** ArduCopter follows GUIDED velocity targets with ~0.5 s dead time and a 0.3 s lag (its jerk and acceleration limits). The Python simulator models that, and the lane and waypoint controllers are tuned for it.

### Isaac Sim instead of Gazebo

The same mission can run in NVIDIA Isaac Sim, from the terminal or the editor (*Isaac Sim + ArduPilot +
OpenVINS*). ArduCopter SITL, OpenVINS and the behaviour tree are unchanged. Isaac Sim builds the same
warehouse from the generated world and flies the Lacewing through ArduPilot's JSON lock-step interface; its
rangefinder and time-of-flight sensors are cast as rays. A small relay republishes its cameras and sensors on
the Gazebo topics.

```bash
./scripts/setup_isaac_sim.sh                                              # once, after setup_ardupilot_sim.sh: Isaac Sim 4.5 in .venv-isaac
SIM=isaac ./scripts/run_ardupilot_sim.sh ~/ardupilot ~/ardupilot_gazebo   # HEADLESS=1 works too
```

| Piece | File |
|---|---|
| The Isaac Sim app: warehouse in USD, the Lacewing's rigid body and rotors, cameras, range sensors, lock-step loop | `isaac/warehouse_isaac.py` |
| The generated Gazebo world read back as shapes, camera conventions, Isaac Sim's materials | `rowpilot/isaac_scene.py` |
| ArduPilot JSON protocol, rotor forces, range-sensor rays, stream framing | `rowpilot/isaac_link.py` |
| Relay onto gz-transport (Isaac Sim's Python cannot load the gz bindings) | `rowpilot/isaac_relay.py` |
| The window: the view following the drone and its cameras | `rowpilot/isaac_view.py` |

Needs an NVIDIA RTX GPU (driver ≥ 535), ~30 GB of free disk and Python 3.10, and the Lacewing's CAD.
**Status:** the protocol, rotor, range-sensor, scene and relay code is tested (`tests/test_isaac_*.py`, and the relay against real gz-transport), and the warehouse with the Lacewing builds and renders (the picture at the top). A full flight in Isaac Sim has not been made yet. Details: [docs/how-it-works.md](docs/how-it-works.md#isaac-sim-in-place-of-gazebo-simisaac).

## PX4 SITL + Gazebo

The older PX4 path (kept, not the priority: the drones run ArduPilot). The same behaviour tree flies the PX4 flight stack in Gazebo, through a `Vehicle` implementation over MAVSDK. No GPS and no magnetometer: PX4's EKF2 fuses only the vision odometry.

| Piece | File |
|---|---|
| Warehouse world generated from the same `WarehouseLayout` | `rowpilot/gazebo_world.py` |
| `rp_x500`: x500 with vision odometry and a forward horizontal lidar standing in for one row of a depth image | `px4/models/rp_x500/` |
| Airframe for GPS-denied flight (no GPS, no compass, offboard only) | `px4/airframes/4099_gz_rp_x500` |
| Copies the above into a PX4-Autopilot checkout | `px4/install.sh` |
| `Px4Vehicle` (MAVSDK offboard velocity, PX4 Land mode for touchdown) and the live runner | `rowpilot/px4.py` |

Not flown in the warehouse yet.

```bash
./scripts/setup_px4_sim.sh      # once: PX4, Gazebo Harmonic, the warehouse world and drone (20-40 min)
./scripts/run_px4_sim.sh        # opens Gazebo and flies the mission; results in runs/px4-<time>/
```

Things learned getting PX4 to fly it, all handled in `rowpilot/px4.py`:
- PX4 refuses to arm indoors in its default Hold mode (it needs a global position), so it switches to offboard first, then arms.
- Without GPS, PX4 sends no global position, so MAVSDK's `heading()` is NaN; yaw comes from attitude.
- PX4's local frame shares the Gazebo world origin, because the vision odometry is reported in world coordinates.
- MAVSDK's local-position flag drops out for single messages, so it is debounced before the tree treats it as lost VO.
- In offboard velocity mode PX4's land detector never confirms touchdown; landing is handed to PX4's Land mode.

## Next steps

1. **Calibration at the station**: a pilot-triggered flight in front of a calibration board that recalibrates the cameras and the camera-IMU extrinsics, first in simulation.
2. **A full Isaac Sim flight** with the Lacewing.
3. **Hardware**: the Lacewing's OV9281 pair on the Cubie A7Z's MIPI CSI ports, calibrated with a fisheye model and rectified before stereo matching; OpenVINS with the flight controller's IMU over MAVLink (`HIGHRES_IMU`, a serial link at 921600 baud) and its clock synchronised (TIMESYNC), feeding ArduPilot's EKF3 as external navigation, as in the simulation.
