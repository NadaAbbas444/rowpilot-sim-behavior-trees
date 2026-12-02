# Commands and options

Every command, script and setting in one place. How to set things up and what to run first:
[setup.md](setup.md).

All `python -m rowpilot ...` commands run from the repository folder. Use the right Python:

Everything in Docker instead (no local install): `docker/rowpilot.sh build|editor|sim|run|test|shell`,
[docker.md](docker.md).

| Environment | Made by | Used for |
|---|---|---|
| `.venv/` | you (`python3 -m venv .venv`, [setup.md](setup.md) level 1) | the Python simulator, the editor, tests |
| `.venv-sim/` | `scripts/setup_ardupilot_sim.sh` | everything that talks to Gazebo (it sees Gazebo's Python bindings) |

Keep `PYTHONNOUSERSITE=1` set when you use `.venv-sim` by hand: packages installed with
`pip install --user` (in `~/.local`) break Gazebo's bindings. The scripts set it themselves.

## `python -m rowpilot run`: a mission in the Python simulator

```bash
python -m rowpilot run --out runs/nominal
```

| Option | Default | |
|---|---|---|
| `--lanes N` | 6 | lanes in the warehouse |
| `--length M` | 13.33 | rack length (m) |
| `--path-width M` | 1.6 | free lane width between the rack faces (m) |
| `--open-ends` | off | lanes open at both ends (serpentine); default: dead ends |
| `--overhang none\|light\|heavy` | none | stock sticking out into the lanes from the top of the racks, some hanging to 1.85 m (`rowpilot/overhang.py`) |
| `--seed N` | 0 | random seed: gusts, odometry drift, depth noise |
| `--battery PCT` | 100 | start battery (45 shows the low-battery failsafe) |
| `--wind M_S` | 0.3 | gust strength (m/s) |
| `--fleet N` | 1 | N drones in the warehouse, each with its own tree and share of the lanes ([fleets.md](fleets.md)) |
| `--scenario FILE` | – | the warehouse, mission, Python simulator settings and robots (any mix, with their spots, lanes and trees) from a scenario file ([scenarios.md](scenarios.md)); every `rowpilot` command takes it |
| `--vo-dropout START:SECONDS` | – | visual odometry lost at START for SECONDS; repeat for more |
| `--obstacle X:Y[:R[:FROM:UNTIL]]` | – | something in the way: an upright cylinder of radius R (0.2 m) at X, Y (`Lk`: lane k's centre), there from FROM to UNTIL s (default: all the time); repeat for more |
| `--altitude M` | 1.5 | flight height |
| `--speed M_S` | 0.8 | sweep speed |
| `--out DIR` | – | save `events.jsonl`, `trace.csv`, `summary.json`, `path.png` there |
| `--quiet` | off | print only the summary |
| `--robot agv` | drone | the warehouse AGV instead of the drone (its own tree; `--altitude` and `--wind` do not apply) |

Exit code 1 if the robot crashed, else 0.

## `python -m rowpilot tree`: print the behaviour tree

```bash
python -m rowpilot tree             # as text
python -m rowpilot tree --json      # nodes and edges
python -m rowpilot tree --robot agv       # the warehouse AGV's tree
```

Takes the warehouse options (`--lanes`, `--length`, `--path-width`, `--open-ends`, `--overhang`).

## `python -m rowpilot editor`: the behaviour tree editor

```bash
python -m rowpilot editor           # http://127.0.0.1:8000
```

| Option | Default | |
|---|---|---|
| `--host` | 127.0.0.1 | `0.0.0.0` to reach it from another computer on the network |
| `--port` | 8000 | |
| `--trees DIR` | `trees` | where **Save** puts trees |
| `--ardupilot DIR` | `~/ardupilot` | for Gazebo runs |
| `--ardupilot-gazebo DIR` | `~/ardupilot_gazebo` | for Gazebo runs |

Needs the editor's Python packages (`pip install -e ".[editor]"`, included in `.[dev]`) and the built
web page (`cd web && npm ci && npm run build`). At start it prints whether Gazebo runs are ready, or
what is missing. Stop it with Ctrl+C (this also stops a run it started). See [editor.md](editor.md).

## `scripts/setup_ardupilot_sim.sh`: install the full simulation (once)

```bash
./scripts/setup_ardupilot_sim.sh [install_dir]      # default: your home folder
```

Installs Gazebo Harmonic and build packages (asks for `sudo` once, skipped if installed), creates
`.venv-sim/`, builds ArduPilot SITL into `install_dir/ardupilot`, the ardupilot_gazebo plugin into
`install_dir/ardupilot_gazebo`, OpenVINS into `install_dir/open_vins`, and rowpilot's VIO bridge into
`build/vio/`. Uses the exact commits listed at the top of the script. Safe to run again: it skips
what is there. Ubuntu 22.04.

## `scripts/run_ardupilot_sim.sh`: fly the mission in Gazebo

```bash
./scripts/run_ardupilot_sim.sh [ardupilot_dir] [ardupilot_gazebo_dir]   # default: ~/ardupilot ~/ardupilot_gazebo
```

Starts Gazebo (with its window), ArduCopter SITL, OpenVINS (`vio_bridge` on the emulated onboard computer,
with `fc_imu`; the Lacewing also `stereo_depth`; the AGV `imu_synth`), the depth display, then `rowpilot ardupilot`. Ctrl+C lands and closes everything. Results in
`runs/ardupilot-<date>-<time>/`.

Environment variables (put them before the command, e.g. `HEADLESS=1 ./scripts/run_ardupilot_sim.sh`):

| Variable | Default | |
|---|---|---|
| `HEADLESS=1` | 0 | no Gazebo window (faster; servers) |
| `VEHICLE=<drone>` | lacewing, else iris | the drone: a profile in `robots/` or on `ROWPILOT_ROBOTS` (`python -m rowpilot.robots list`; [robots.md](robots.md)). The default is the Lacewing where its CAD is (not public: `private/lacewing/` or `LACEWING_CAD`; see the README), else the Iris |
| `FLEET="lacewing iris agv"` | – | several robots, a drone profile or `agv` each: each its own ArduPilot (drones, `-I k`), localization and mission, the lanes shared out, positions shared on `/rowpilot/fleet/poses` ([fleets.md](fleets.md)) |
| `SCENARIO=<file.yaml>` | – | the whole setup from a scenario file: sets `FLEET`, `WAREHOUSE_ARGS` and `TREE_<k>`, and the robots' spots, lanes and mission parameters ([scenarios.md](scenarios.md)) |
| `TREE_<k>=<file.json>` | – | member k's own tree, flown as drawn (instead of `TREE`, shared by lanes) |
| `MISSION=none` | tree | start the simulation, ArduPilot and the localization only, and print each robot's endpoints: run them from your own code |
| `ROWPILOT_ROBOTS=dir[:dir]` | – | more folders of drone profiles (or profile folders), for your own drones ([robots.md](robots.md)) |
| `BOARD=pc` | the drone's (`pi5`, `cubie_a7z`) | run the localization on the PC unlimited instead of emulating the drone's onboard computer (`rowpilot/board.py`); `ROWPILOT_PC_SCORE` sets the PC's single-core score |
| `ISAAC_LOOK=gazebo` | isaac | with `SIM=isaac`: the Gazebo world's plain look instead of Isaac Sim's materials and sky (faster to render) |
| `ISAAC_PICAM=1` | 0 | with `SIM=isaac`: render the Pi Camera too (costs about a quarter of the render time; nothing in the flight uses it) |
| `ISAAC_WINDOW=1` | 0 | with `SIM=isaac`: Isaac Sim's own window instead of the `isaac_view` window (needs a display Vulkan can draw on) |
| `SIM=isaac` | gazebo | simulate in NVIDIA Isaac Sim instead of Gazebo (the drones whose profile has `isaac`: the Lacewing; `scripts/setup_isaac_sim.sh` once; `ISAAC_PYTHON` to use another Isaac Sim Python) |
| `VEHICLE=agv` | – | the warehouse AGV: no ArduPilot (plain motor control), `rowpilot agv-gazebo` drives it |
| `GPU=0` | 1 | do not use the NVIDIA GPU (only if PRIME offload causes problems) |
| `WAREHOUSE_ARGS="--lanes 4 --open-ends"` | – | another warehouse (the world and the mission): `--lanes`, `--length`, `--path-width`, `--open-ends`, `--overhang` |
| `TREE=<file.json>` | – | fly this tree (a graph saved by the editor) instead of the mission |
| `OUT_DIR=<folder>` | `runs/ardupilot-<date>-<time>` | where the results go |
| `STREAM=1` | – | print the run as JSON lines (what the editor reads) |
| `GZ_IP` | 127.0.0.1 | Gazebo's network interface (loopback avoids hangs with Wi-Fi + Docker) |

## `python -m rowpilot agv-gazebo`: the AGV's tree in a running Gazebo

What `VEHICLE=agv scripts/run_ardupilot_sim.sh` runs once Gazebo and OpenVINS are up. Takes the
warehouse options, `--out DIR`, `--max-sim-time S` (1200), `--tree graph.json` (a tree from the editor) and
`--stream` (JSON lines for the editor; 'stop' on stdin stops the AGV). In a fleet: `--fleet "lacewing agv"
--member K` (its model, dock, lanes and odometry topic, and the fleet's radio), or `--scenario FILE`.

## `python -m rowpilot ardupilot`: the tree against a running ArduPilot SITL

Started by `run_ardupilot_sim.sh`; run it by hand only with Gazebo and ArduCopter already running.
Use `.venv-sim/bin/python`.

| Option | Default | |
|---|---|---|
| warehouse options | | as for `run` (must match the Gazebo world) |
| `--url` | `tcp:127.0.0.1:5760` | MAVLink connection to ArduCopter |
| `--fleet "A B"`, `--member K` | – | fly member K of a fleet (its port, model, topic, home, lanes); the run script does this |
| `--scenario FILE` | – | the warehouse, mission parameters and member K's spot and lanes from a scenario file |
| `--vehicle` | lacewing, else iris | the drone's profile (`lacewing`, `iris`, or one on `ROWPILOT_ROBOTS`): its model and sensors |
| `--max-sim-time S` | 900 | give up after this much simulated time |
| `--out DIR` | – | save the results there |
| `--tree FILE` | – | fly an editor tree instead of the mission |
| `--stream` | off | JSON lines for the editor; `stop` on stdin lands and ends the run |

## `python -m rowpilot world`: write the Gazebo world

```bash
python -m rowpilot world --template ardupilot/world_template.sdf --out build/gz/worlds/warehouse.sdf \
    --assets-dir build/gz/models/warehouse_assets --vehicle model://rp_lacewing
```

Warehouse options as for `run`. `--assets-dir` writes the procedural floor and stock textures (omit for plain
boxes); `--vehicle URI[@X,Y[,Z[,YAW]]]` puts that model at home or there (repeat for a fleet).
`ardupilot/install.sh` runs this for every Gazebo run.

## `ardupilot/install.sh`: the Gazebo files

```bash
ardupilot/install.sh <out_dir> [python] [<drone>|agv]
```

Writes every drone's models from its profile (`python -m rowpilot.robots install`: the Iris with its stereo camera,
the Lacewing from its CAD if it is here, and any on `ROWPILOT_ROBOTS`), the AGV, the warehouse world,
OpenVINS's configuration (`openvins_<drone>/`), ArduCopter's parameter file and the window layout into `out_dir`
(`build/gz/` when called by the run script). `WAREHOUSE_ARGS` as above.

## `python -m rowpilot.robots`: the drones' profiles

| Command | What it does |
|---|---|
| `python -m rowpilot.robots list` | the drones found (`robots/`, `ROWPILOT_ROBOTS`) and whether each can fly here |
| `python -m rowpilot.robots env <drone> [--gz DIR] [--ardupilot DIR]` | its profile as shell variables (what the run script reads) |
| `python -m rowpilot.robots install <gz_dir> [--require <drone>]` | generate every available drone's Gazebo files |
| `python -m rowpilot.robots fleet <gz_dir> <robot> [<robot> ...] [--scenario FILE]` | generate a fleet's per-robot models (drones and AGVs) and print each member's variables ([fleets.md](fleets.md)) |
| `python -m rowpilot.fleet <robot> [<robot> ...] [--lanes N]` | a fleet's members: name, model, MAVLink port, home, lanes |
| `python -m rowpilot.scenario check FILE` | a scenario file: each robot, its spot and lanes; or what is wrong and where ([scenarios.md](scenarios.md)) |
| `python -m rowpilot.scenario env FILE` | its run-script variables (`FLEET`, `WAREHOUSE_ARGS`, `TREE_<k>`) |

[robots.md](robots.md) describes `robot.yaml`.

## Other scripts

| Command | What it does |
|---|---|
| `.venv-sim/bin/python scripts/camera_views.py --out docs/views --prefix lane-` | saves the D435i infrared, depth and Pi Camera images from a running Gazebo simulation (`--model`, `--timeout`) |
| `python scripts/bt_diagrams.py` | redraws the behaviour tree diagrams in `docs/bt/` from the code (`--out`) |
| `./scripts/setup_px4_sim.sh`, `./scripts/run_px4_sim.sh` | the same mission on PX4 SITL instead of ArduPilot (older; the drone uses ArduPilot) |
| `python -m rowpilot px4` | the tree against PX4 SITL (`--url`, `--world`, `--model`, `--max-time`, `--out`) |

## Tests and checks

```bash
pytest -q                          # Python: tree, perception, control, editor server (no Gazebo needed)
ruff check . && ruff format --check .
cd web && npm test                 # the editor page (Vitest)
cd web && npm run build            # type check + build
```

CI (`.github/workflows/test.yml`) runs all of these, plus three example missions, on every push.

## Ports and processes of a Gazebo run

| Process | What | Port / topic |
|---|---|---|
| `gz sim server`, `gz sim gui` | Gazebo: physics, cameras; the window | gz-transport (loopback) |
| `arducopter` | ArduCopter SITL | MAVLink tcp:5760 (rowpilot), 5762 (the IMU for OpenVINS, `fc_imu`), 5763 (spare, e.g. a ground station); JSON UDP 9002 (Gazebo plugin) |
| `vio_bridge` | OpenVINS on the stereo camera and the flight controller's IMU, pinned to the emulated board's cores | publishes `/rowpilot/vio/odometry` |
| `python -m rowpilot.fc_imu` | ArduPilot's IMU (HIGHRES_IMU, 200 Hz) for OpenVINS | `/rp_<drone>/fc_imu` |
| `python -m rowpilot.stereo_depth` | the Lacewing: depth from its OV9281 pair (its own body masked out) | `/rp_lacewing/depth` |
| `python -m rowpilot.imu_synth` | the AGV: its D435i IMU with a physics-based accelerometer | `/rp_agv/d435i_imu_kin` |
| `python -m rowpilot.depth_view` | colours the depth image for the window | `/rp_lacewing/depth_view` |
| `python -m rowpilot ardupilot` | the behaviour tree | MAVLink client |
| `python -m rowpilot editor` | the editor (if used) | HTTP 8000 |
| `python -m rowpilot agv-gazebo` | the AGV's tree (an AGV in the run) | `/model/rp_agv[_k]/cmd_vel` |

In a fleet, member *k* has its own of each: ArduPilot's ports + 10*k* (`-I k`), models and topics with `_k`
(`/rp_lacewing_1/...`), its pose on `/rowpilot/<name>/vio/odometry`, and every mission says where its robot is
on `/rowpilot/fleet/poses` ([fleets.md](fleets.md)).

To see what is running, and to stop everything by hand: [setup.md, stopping and cleaning up](setup.md#stopping-and-cleaning-up).
