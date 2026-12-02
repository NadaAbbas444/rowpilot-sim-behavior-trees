#!/usr/bin/env bash
# Fly the rowpilot mission with ArduPilot SITL (ArduCopter), as on the real drone:
#   Gazebo warehouse -> stereo camera + the flight controller's IMU -> OpenVINS (on the emulated onboard
#   computer) -> ArduPilot EKF3 (GPS-denied) -> behaviour tree.
# Usage: scripts/run_ardupilot_sim.sh [ardupilot_dir] [ardupilot_gazebo_dir]
#        HEADLESS=1 to run without the simulator window.
#        VEHICLE=<drone>: any profile in robots/ or on ROWPILOT_ROBOTS (python -m rowpilot.robots list;
#        docs/robots.md). Default: the Lacewing where its CAD is (not public: see rowpilot/lacewing.py),
#        else the Iris (robots/iris, ardupilot_gazebo's, which anyone can fly).
#        FLEET="lacewing iris agv" for several robots in the warehouse, a drone profile or the AGV
#        each (repeat one for more): each its own ArduPilot (drones), localization and mission, the lanes
#        shared out, their positions shared on /rowpilot/fleet/poses (rowpilot/fleet.py, docs/fleets.md).
#        MISSION=none starts the simulation, ArduPilot and the localization only, for your own multi-robot
#        code, and prints each robot's endpoints.
#        TREE_<k>=<graph.json>: member k's own tree (flown as drawn), instead of TREE (shared by lanes).
#        SCENARIO=<file.yaml>: the whole setup from a scenario file (rowpilot/scenario.py, docs/scenarios.md): the
#        warehouse, the mission's parameters, the robots with their spots, lanes and trees. It sets FLEET,
#        WAREHOUSE_ARGS and TREE_<k>.
#        VEHICLE=agv for the warehouse AGV: no ArduPilot (plain motor control), see agv_gazebo.py.
#        Used by the behaviour tree editor: TREE=<graph.json> flies that tree, STREAM=1 prints the run
#        as JSON lines, OUT_DIR=<folder> for the results, WAREHOUSE_ARGS="--lanes 2 ..." for the
#        warehouse (the world and the mission).
#        RECORD_ASL=1 also records each robot's stereo pair, the IMU its localization uses and the ground truth
#        as a EuRoC MAV dataset in <run>/asl/ (rowpilot/record_asl.py), for offline VIO evaluation.
#        BOARD=pc to run the localization on this PC unlimited, instead of emulating the drone's onboard
#        computer (its profile's board: Raspberry Pi 5 / Radxa Cubie A7Z, see rowpilot/board.py).
#        SIM=isaac to simulate in NVIDIA Isaac Sim instead of Gazebo (the Lacewing only; set it up once with
#        scripts/setup_isaac_sim.sh). Same world, ArduPilot, OpenVINS and tree; see isaac/warehouse_isaac.py.
#        Isaac Sim renders headless and rowpilot.isaac_view shows the drone and its cameras in a window;
#        ISAAC_WINDOW=1 opens Isaac Sim's own window instead (needs a display Vulkan can draw on).
set -euo pipefail
export PYTHONNOUSERSITE=1
REPO=$(cd "$(dirname "$0")/.." && pwd)
AP=${1:-$HOME/ardupilot}
AG=${2:-$HOME/ardupilot_gazebo}
OV_BRIDGE=${VIO_BRIDGE:-$REPO/build/vio/vio_bridge}
PY=$REPO/.venv-sim/bin/python
GZ=$REPO/build/gz
OUT=${OUT_DIR:-$REPO/runs/ardupilot-$(date +%Y%m%d-%H%M%S)}
VEHICLE=${VEHICLE:-$(PYTHONPATH=$REPO "$PY" -m rowpilot.robots default)}
FLEET=${FLEET:-}
SCENARIO=${SCENARIO:-}
if [ -n "$SCENARIO" ]; then
  SCENARIO=$(cd "$(dirname "$SCENARIO")" && pwd)/$(basename "$SCENARIO")  # absolute: the script changes folder
  SC_ENV=$("$PY" -m rowpilot.scenario env "$SCENARIO") || exit 2
  eval "$SC_ENV"
  export SCENARIO
fi
SC_ARGS=(); [ -n "$SCENARIO" ] && SC_ARGS=(--scenario "$SCENARIO")
if [ -z "$FLEET" ]; then FLEET=$VEHICLE; fi
N_FLEET=$(wc -w <<< "$FLEET")
SOLO_AGV=0; [ "$FLEET" = agv ] && SOLO_AGV=1
DRONES=$(tr ' ' '\n' <<< "$FLEET" | grep -vx agv | tr '\n' ' ' || true)
HAS_AGV=0; grep -qw agv <<< "$FLEET" && HAS_AGV=1
if [ -n "${DRONES// /}" ]; then VEHICLE=${DRONES%% *}; else VEHICLE=agv; fi  # the first drone, for the checks
MISSION=${MISSION:-tree}
SIM=${SIM:-gazebo}
ISAAC_PY=${ISAAC_PYTHON:-$REPO/.venv-isaac/bin/python}
# The drone's profile (robots/<name>/robot.yaml): its model, ArduPilot parameters, onboard computer and
# localization. The AGV is a robot of its own kind (no ArduPilot), not a profile.
profile_env() {
  local env
  env=$("$PY" -m rowpilot.robots env "$VEHICLE" --gz "$GZ" --ardupilot "$AP") || return 2
  eval "$env"
}
if [ "$VEHICLE" = agv ]; then  # the AGV alone, or a fleet of AGVs
  MODEL=rp_agv; FRAME_PARM=; SIMULATORS=gazebo; PROFILE_BOARD=pc; IMU_SOURCE=camera; LOCALIZATION=openvins
  OV_CONFIG=$GZ/openvins_agv/estimator_config.yaml; CAMS="infra1 infra2"; STEREO_MATCHING=0
else
  for r in $DRONES; do
    "$PY" -m rowpilot.robots env "$r" --gz "$GZ" > /dev/null || exit 2
  done
  profile_env || exit 2
fi
[ "$SIM" = isaac ] && [ "$HAS_AGV" = 1 ] && { echo "SIM=isaac flies the drones only" >&2; exit 2; }
[ "$SIM" = isaac ] && [ "$N_FLEET" -gt 1 ] && { echo "SIM=isaac flies one drone" >&2; exit 2; }
case " $SIMULATORS " in
  *" $SIM "*) ;;
  *) echo "$VEHICLE does not fly in SIM=$SIM (its profile: simulators: $SIMULATORS)" >&2; exit 2 ;;
esac
case $SIM in
  gazebo) ;;
  isaac)
    [ -x "$ISAAC_PY" ] || { echo "No Isaac Sim Python at $ISAAC_PY: run scripts/setup_isaac_sim.sh (or set ISAAC_PYTHON)" >&2; exit 2; } ;;
  *) echo "SIM must be gazebo or isaac" >&2; exit 2 ;;
esac
mkdir -p "$OUT"
OUT=$(cd "$OUT" && pwd)  # absolute: ArduCopter is started from inside it
# One simulation at a time: a second run would stop this one's Gazebo and drive the same model. The lock
# is held while this script (and what it started) runs.
mkdir -p "$REPO/runs"
exec 9> "$REPO/runs/.simulation.lock"
if ! flock -n 9; then
  echo "Another simulation run is going (scripts/run_ardupilot_sim.sh, maybe from the editor): stop it first." >&2
  exit 1
fi

stop_all() {
  # The recorder first, gently: on SIGINT it finishes writing its images and the ground truth.
  if pkill -INT -f "rowpilot.record_asl"; then
    for _ in $(seq 1 120); do pgrep -f "rowpilot.record_asl" > /dev/null || break; sleep 0.5; done
  fi
  pkill -x vio_bridge || true; pkill -f "rowpilot.imu_synth" || true; pkill -f "rowpilot.fc_imu" || true
  pkill -f "rowpilot.stereo_depth" || true; pkill -f "rowpilot.depth_view" || true; pkill -f "rowpilot.isaac_view" || true; pkill -x arducopter || true
  pkill -f "gz sim" || true; pkill -f "isaac/warehouse_isaac.py" || true; pkill -f "rowpilot.isaac_relay" || true
  for _ in $(seq 1 20); do
    pgrep -x arducopter > /dev/null || pgrep -f "gz sim" > /dev/null || pgrep -f "isaac/warehouse_isaac.py" > /dev/null || return 0
    sleep 0.5
  done
  pkill -9 -x arducopter || true; pkill -9 -f "gz sim" || true; pkill -9 -f "isaac/warehouse_isaac.py" || true
}
trap stop_all EXIT
stop_all

# ArduCopter SITL's MAVLink port (TCP 5760) and the simulator's SITL port (UDP 9002) must be free. Another
# ArduPilot simulation (e.g. one in a docker container on the host network, which pkill above cannot
# stop) would otherwise answer instead: our ArduCopter fails to bind and the mission flies the other one.
busy=$( (ss -Htln 'sport = :5760'; ss -Huln 'sport = :9002') | awk '{print $4}')
if [ -n "$busy" ]; then
  echo "Ports in use by another ArduPilot simulation: $(echo "$busy" | tr '\n' ' ')" >&2
  echo "Stop it first (a docker container: docker ps; docker stop <name>), then run this again." >&2
  exit 1
fi

FLEET=$FLEET AG_MODELS=$AG/models WAREHOUSE_ARGS=${WAREHOUSE_ARGS:-} \
  "$REPO/ardupilot/install.sh" "$GZ" "$PY" "$VEHICLE" > /dev/null
if [ "$SOLO_AGV" = 1 ]; then
  MEMBERS="NAME=agv INDEX=0 MODEL=$MODEL KIND=agv"
else
  # Every robot (a fleet of one: the drone itself), with its own names, ports and topics; private drones'
  # sensors come from the files just generated.
  GH_LANES=$(sed -n 's/.*--lanes[ =]\([0-9][0-9]*\).*/\1/p' <<< "${WAREHOUSE_ARGS:-}"); GH_LANES=${GH_LANES:-6}
  # shellcheck disable=SC2086  # FLEET is several names
  MEMBERS=$("$PY" -m rowpilot.robots fleet "$GZ" $FLEET --lanes "$GH_LANES" --ardupilot "$AP" --no-install \
    "${SC_ARGS[@]}") || exit 2
fi
member_dir() { if [ "$N_FLEET" = 1 ]; then echo "$OUT"; else echo "$OUT/$NAME"; fi; }
# The first drone's physics port (9002 + 10k, member k): Gazebo has loaded the world once its plugin listens.
FDM_PORT=9002
while read -r line; do
  KIND=drone; eval "$line"
  if [ "$KIND" = drone ]; then FDM_PORT=$((9002 + 10 * INDEX)); break; fi
done <<< "$MEMBERS"
# Keep gz-transport on loopback: with several network interfaces (Wi-Fi, docker0 ...) the GUI's
# "starting world" message can miss the server, which then waits for it forever.
export GZ_IP=${GZ_IP:-127.0.0.1}
# Render the cameras on the NVIDIA GPU if there is one: on hybrid (PRIME) laptops OpenGL otherwise
# falls back to llvmpipe on the CPU, and the D435i + Pi camera rendering slows Gazebo ~100x.
# GPU=0 to keep the default renderer.
if [ "${GPU:-1}" = 1 ] && nvidia-smi -L > /dev/null 2>&1; then
  export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
  if [ -f /usr/share/glvnd/egl_vendor.d/10_nvidia.json ]; then
    export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
  fi
fi
export GZ_SIM_SYSTEM_PLUGIN_PATH=$AG/build
export GZ_SIM_RESOURCE_PATH=$GZ/models:$GZ/worlds:$AG/models:$AG/worlds
# The window shows the 3D view following the drone and live screens of its cameras (gui.config).
GZ_FLAGS="-r --gui-config $GZ/gui.config"; [ "${HEADLESS:-0}" = 1 ] && GZ_FLAGS="-s -r --headless-rendering"
# The world is loaded once the simulator listens for SITL (the first drone's UDP port, FDM_PORT); a world
# without a drone (no ArduPilot), once its simulation clock ticks.
sim_loaded() {  # <pid> <seconds>
  for _ in $(seq 1 "$2"); do
    if [ "$VEHICLE" = agv ]; then  # no drone, no ArduPilot
      timeout 2 gz topic -e -n 1 -t /world/warehouse/clock > /dev/null 2>&1 && return 0
    else
      ss -Huln "sport = :$FDM_PORT" | grep -q . && return 0
    fi
    kill -0 "$1" 2> /dev/null || return 1
    sleep 1
  done
  return 1
}
if [ "$SIM" = isaac ]; then
  # Isaac Sim streams the sensors to rowpilot.isaac_relay, which republishes them on the Gazebo topics.
  echo "Starting the Isaac Sim relay (log: $OUT/isaac_relay.log) ..."
  "$PY" -u -m rowpilot.isaac_relay > "$OUT/isaac_relay.log" 2>&1 &
  echo "Starting Isaac Sim (log: $OUT/isaac.log; the first start compiles shaders, several minutes) ..."
  ISAAC_FLAGS="--headless"; [ "${ISAAC_WINDOW:-0}" = 1 ] && [ "${HEADLESS:-0}" != 1 ] && ISAAC_FLAGS=""
  # Each camera costs render time: the follow view only when a window shows it, the Pi Camera on request.
  [ "${HEADLESS:-0}" = 1 ] && ISAAC_FLAGS="$ISAAC_FLAGS --chase 0"
  [ "${ISAAC_PICAM:-0}" = 1 ] && ISAAC_FLAGS="$ISAAC_FLAGS --picam"
  [ -n "${ISAAC_LOOK:-}" ] && ISAAC_FLAGS="$ISAAC_FLAGS --look $ISAAC_LOOK"
  # shellcheck disable=SC2086
  "$ISAAC_PY" -u "$REPO/isaac/warehouse_isaac.py" --gz-dir "$GZ" --model "$MODEL" $ISAAC_FLAGS > "$OUT/isaac.log" 2>&1 &
  sim_loaded $! 900 || { echo "Isaac Sim did not load the warehouse, see $OUT/isaac.log" >&2; exit 1; }
  if [ "${HEADLESS:-0}" != 1 ] && [ "${ISAAC_WINDOW:-0}" != 1 ]; then
    echo "Opening the Isaac Sim view (log: $OUT/isaac_view.log) ..."
    "$PY" -u -m rowpilot.isaac_view --model "$MODEL" > "$OUT/isaac_view.log" 2>&1 &
  fi
else
  echo "Starting Gazebo (log: $OUT/gazebo.log) ..."
  # Gazebo sometimes segfaults while starting (a getenv race in gz-transport's discovery thread): start it again.
  for attempt in 1 2 3; do
    # shellcheck disable=SC2086
    gz sim $GZ_FLAGS "$GZ/worlds/warehouse.sdf" >> "$OUT/gazebo.log" 2>&1 &
    GZ_PID=$!
    sim_loaded "$GZ_PID" 180 && break
    [ "$attempt" = 3 ] && { echo "Gazebo did not load the world, see $OUT/gazebo.log" >&2; exit 1; }
    echo "Gazebo did not start (attempt $attempt), retrying ..."
    stop_all
  done
fi
if [ "$VEHICLE" != agv ]; then
  while read -r line; do
    KIND=drone; eval "$line"; D=$(member_dir); mkdir -p "$D"
    [ "$KIND" = agv ] && continue  # no flight controller
    echo "Starting ArduCopter SITL $INDEX, $NAME (log: $D/arducopter.log) ..."
    (cd "$D" && "$AP/build/sitl/bin/arducopter" --model JSON --speedup 1 --slave 0 -I"$INDEX" \
      --defaults "$AP/Tools/autotest/default_params/copter.parm,$GZ/gps_denied.parm,$FRAME_PARM" \
      > "$D/arducopter.log" 2>&1 &)
  done <<< "$MEMBERS"
fi
# The localization, as on each robot's onboard computer (its profile says which: robots/<name>/robot.yaml):
#   Lacewing   two OV9281s + the flight controller's IMU, on a Radxa Cubie A7Z; depth by stereo matching
#   Iris       a D435i-like stereo camera + the flight controller's IMU, on this PC (no board emulated)
#   agv    D435i infrared pair + the D435i's IMU (no flight controller)
# The drones' boards are emulated (rowpilot.board): the localization and the stereo matching are pinned to as
# many of this PC's fastest cores as the board has, and slowed to the board's speed. BOARD=pc runs them unlimited.
BOARD_SET=${BOARD:-}
start_localization() {  # the current member's (variables from its line in MEMBERS)
  local D BOARD ON_BOARD SLOWDOWN IMU_TOPIC
  D=$(member_dir)
  BOARD=${BOARD_SET:-$PROFILE_BOARD}; [ "${KIND:-drone}" = agv ] && BOARD=pc
  ON_BOARD=(); SLOWDOWN=1
  if [ "$BOARD" != pc ]; then
    ON_BOARD=(taskset -c "$("$PY" -m rowpilot.board "$BOARD" cpus --share "$INDEX/$N_FLEET")")
    SLOWDOWN=$("$PY" -m rowpilot.board "$BOARD" slowdown)
    echo "$NAME's onboard computer: $("$PY" -m rowpilot.board "$BOARD" describe) (cores ${ON_BOARD[2]})"
  fi
  if [ "$IMU_SOURCE" = camera ]; then
    # The camera's own IMU (the AGV's D435i). Gazebo's IMU accelerometer is wrong while the robot rotates:
    # OpenVINS gets one computed from the physics (rowpilot.imu_synth), with Gazebo's gyro.
    IMU_TOPIC=/$MODEL/d435i_imu_kin
    "$PY" -u -m rowpilot.imu_synth --model "$MODEL" > "$D/imu_synth.log" 2>&1 &
  else
    # No camera IMU on the drones: ArduPilot's IMU over MAVLink (its second port), as on the drone.
    IMU_TOPIC=/$MODEL/fc_imu
    "$PY" -u -m rowpilot.fc_imu --model "$MODEL" --url "$FC_IMU_URL" > "$D/fc_imu.log" 2>&1 &
  fi
  if [ "${RECORD_ASL:-0}" = 1 ]; then
    if [ -z "${IMU_POSE:-}" ]; then
      echo "RECORD_ASL: where $NAME's IMU is on the body is not known (IMU_POSE): not recording." >&2
    else
      echo "Recording $NAME's cameras, IMU and ground truth as a EuRoC dataset in $D/asl (log: $D/record_asl.log) ..."
      # shellcheck disable=SC2086  # CAMS is two names, IMU_POSE six numbers
      "$PY" -u -m rowpilot.record_asl --out "$D/asl" --prefix "/$MODEL" --cams $CAMS --imu-topic "$IMU_TOPIC" \
        --imu-pose $IMU_POSE --openvins-config "$OV_CONFIG" --model "$MODEL" > "$D/record_asl.log" 2>&1 &
    fi
  fi
  if [ "$LOCALIZATION" = command ]; then
    # The profile's own localization: it publishes the pose on ROWPILOT_ODOMETRY_TOPIC (docs/robots.md).
    echo "Starting $NAME's localization: $LOCALIZATION_CMD (log: $D/localization.log) ..."
    (cd "$PROFILE_DIR" && ROWPILOT_MODEL=$MODEL ROWPILOT_TOPIC_PREFIX=/$MODEL ROWPILOT_ODOMETRY_TOPIC=$ODOMETRY_TOPIC \
      ROWPILOT_IMU_TOPIC=$IMU_TOPIC ROWPILOT_CAMS=$CAMS ROWPILOT_SLOWDOWN=$SLOWDOWN ROWPILOT_GZ=$GZ ROWPILOT_OUT=$D \
      "${ON_BOARD[@]}" bash -c "$LOCALIZATION_CMD" > "$D/localization.log" 2>&1 &)
  else
    echo "Starting OpenVINS on $NAME's stereo camera (log: $D/openvins.log) ..."
    # shellcheck disable=SC2086  # CAMS is two names
    "${ON_BOARD[@]}" "$OV_BRIDGE" "$OV_CONFIG" "/$MODEL" "$ODOMETRY_TOPIC" "$IMU_TOPIC" \
      $CAMS "$SLOWDOWN" > "$D/openvins.log" 2>&1 &
  fi
  if [ "$STEREO_MATCHING" = 1 ]; then
    echo "Starting the stereo matching for $NAME's lane depth (log: $D/stereo_depth.log) ..."
    "${ON_BOARD[@]}" "$PY" -u -m rowpilot.stereo_depth --model "$MODEL" --gz-dir "$GZ" --slowdown "$SLOWDOWN" \
      --threads 2 > "$D/stereo_depth.log" 2>&1 &
  fi
}
if [ "$SOLO_AGV" = 1 ]; then
  NAME=agv; INDEX=0; KIND=agv; ODOMETRY_TOPIC=/rowpilot/vio/odometry; FC_IMU_URL=; start_localization
else
  while read -r line; do KIND=drone; eval "$line"; mkdir -p "$(member_dir)"; start_localization; done <<< "$MEMBERS"
  KIND=drone; eval "$(head -n 1 <<< "$MEMBERS")"  # the window follows the first robot
fi
if [ "${HEADLESS:-0}" != 1 ] && [ "$SIM" = gazebo ]; then
  # Window: depth colour-coded for its live screen, and the 3D view following the drone.
  "$PY" -u -m rowpilot.depth_view --model "$MODEL" > "$OUT/depth_view.log" 2>&1 &
  gz service -s /gui/follow --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 5000 \
    --req "data: \"$MODEL\"" > /dev/null 2>&1 || true
  gz service -s /gui/follow/offset --reqtype gz.msgs.Vector3d --reptype gz.msgs.Boolean --timeout 5000 \
    --req "x: -1.2, y: -0.6, z: 2.8" > /dev/null 2>&1 || true
fi
sleep 5
if [ "$SOLO_AGV" = 1 ]; then
  echo "Driving the mission (Ctrl+C to stop) ..."
  # shellcheck disable=SC2086
  MTREE=${TREE_0:-${TREE:-}}
  "$PY" -u -m rowpilot agv-gazebo --out "$OUT" ${WAREHOUSE_ARGS:-} ${MTREE:+--tree "$MTREE"} ${STREAM:+--stream} \
    "${SC_ARGS[@]}"
elif [ "$MISSION" = none ]; then
  # Everything but rowpilot's missions: fly the drones from your own code (docs/fleets.md).
  echo "The simulation is up, no mission running. The robots (MAVLink for drones, Gazebo model, pose estimate topic):"
  # shellcheck disable=SC2086
  "$PY" -m rowpilot.fleet $FLEET --lanes "$GH_LANES" "${SC_ARGS[@]}"
  while read -r line; do eval "$line"; echo "  $NAME: odometry on $ODOMETRY_TOPIC"; done <<< "$MEMBERS"
  echo "Ground truth: /world/warehouse/pose/info; the fleet's radio: /rowpilot/fleet/poses. Ctrl+C stops it all."
  while true; do sleep 1; done
elif [ "$N_FLEET" = 1 ]; then
  echo "Flying the mission (Ctrl+C to stop) ..."
  # shellcheck disable=SC2086
  MTREE=${TREE_0:-${TREE:-}}
  "$PY" -u -m rowpilot ardupilot --vehicle "$VEHICLE" --out "$OUT" ${WAREHOUSE_ARGS:-} \
    ${MTREE:+--tree "$MTREE"} ${STREAM:+--stream} "${SC_ARGS[@]}"
else
  echo "Running $N_FLEET missions, one per robot (Ctrl+C to stop) ..."
  PIDS=() FIFOS=()
  exec 3<&0  # this script's input: the editor's 'stop', passed on to every mission below
  while read -r line; do
    KIND=drone; eval "$line"; D=$(member_dir)
    rm -f "$D/stdin"; mkfifo "$D/stdin"; FIFOS+=("$D/stdin")
    MTREE_VAR="TREE_$INDEX"; MTREE=${!MTREE_VAR:-${TREE:-}}  # its own tree, or the shared one
    RUNNER=ardupilot; [ "$KIND" = agv ] && RUNNER=agv-gazebo
    # shellcheck disable=SC2086
    ( "$PY" -u -m rowpilot "$RUNNER" --fleet "$FLEET" --member "$INDEX" --out "$D" ${WAREHOUSE_ARGS:-} \
        ${MTREE:+--tree "$MTREE"} ${STREAM:+--stream} "${SC_ARGS[@]}" < "$D/stdin" 2>&1 | tee "$D/mission.log" \
        | sed -u "s/^/[$NAME] /" ) &
    PIDS+=($!)
    exec {FD}> "$D/stdin"  # held open: the mission reads its input until the end
  done <<< "$MEMBERS"
  ( while read -r cmd; do for f in "${FIFOS[@]}"; do echo "$cmd" > "$f" || true; done; done ) <&3 &
  FORWARD=$!
  wait "${PIDS[@]}"
  kill "$FORWARD" 2> /dev/null || true
  "$PY" - "$OUT" $FLEET <<'PY'
import json, sys
from pathlib import Path
out, robots = Path(sys.argv[1]), sys.argv[2:]
names = [f"{r}_{k}" for k, r in enumerate(robots)]
runs = {n: json.loads((out / n / "summary.json").read_text()) for n in names if (out / n / "summary.json").is_file()}
(out / "fleet.json").write_text(json.dumps(runs, indent=1))
for n, s in runs.items():
    print(f"{n}: {s['outcome']}, lanes {[l + 1 for l in s['lanes_completed']]}, worst {s['max_lane_error_m']} m")
PY
fi
echo "Results in $OUT"
