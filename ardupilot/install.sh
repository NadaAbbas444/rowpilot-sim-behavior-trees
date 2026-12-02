#!/usr/bin/env bash
# Generate the rowpilot Gazebo resources for ArduPilot SITL into one folder:
#   <out>/models/<model>            each drone in robots/ (and on ROWPILOT_ROBOTS): its airframe and the
#                                   model with its sensors, e.g. rp_iris (rowpilot/robots.py);
#                                   the Lacewing's from its CAD (not public: rowpilot/lacewing.py), if present
#   <out>/models/agv, rp_agv the warehouse AGV (no ArduPilot), and with its sensors
#   <out>/models/warehouse_assets   procedural floor and stock textures
#   <out>/worlds/warehouse.sdf     the warehouse with the chosen vehicle at home
#   <out>/openvins_<drone>/         OpenVINS config for each drone, from its sensors
#   <out>/openvins_agv/         OpenVINS config for the AGV: D435i + its own IMU
#   <out>/*.parm                    ArduCopter parameters
#   <out>/gui.config                the Gazebo window: 3D view and live camera screens
# Usage: ardupilot/install.sh <out_dir> [python] [<drone>|agv]   (drones: python -m rowpilot.robots list)
#        WAREHOUSE_ARGS="--lanes 2 --open-ends" for another warehouse layout
#        FLEET="lacewing iris agv" for several robots (rowpilot/fleet.py): each its own models, at its own
#        spot (drone profiles, or the AGV);
#        AG_MODELS=<ardupilot_gazebo>/models where an airframe a profile names may be (e.g. the Iris)
set -euo pipefail
OUT=${1:?output folder}
PY=${2:-python3}
HERE=$(cd "$(dirname "$0")" && pwd)
mkdir -p "$OUT/models/agv" "$OUT/models/rp_agv" "$OUT/worlds"
export PYTHONPATH="$HERE/..${PYTHONPATH:+:$PYTHONPATH}"
VEHICLE=${3:-$("$PY" -m rowpilot.robots default)}  # default: the Lacewing where its CAD is, else the Iris
"$PY" - "$OUT" <<'PY'
import sys
from pathlib import Path
from rowpilot.openvins_config import camera_imu_spec, write_openvins_config
from rowpilot.agv_gazebo import AGV_RIG, rp_agv_sdf, agv_sdf
out = Path(sys.argv[1])


def model(name: str, sdf: str, description: str) -> None:
    (out / f"models/{name}/model.sdf").write_text(sdf)
    (out / f"models/{name}/model.config").write_text(
        f'<?xml version="1.0"?>\n<model>\n  <name>{name}</name>\n  <version>1.0</version>\n'
        f"  <sdf version=\"1.9\">model.sdf</sdf>\n  <description>{description}</description>\n</model>\n")


model("agv", agv_sdf(), "Warehouse AGV (plain motor control, Gazebo VelocityControl).")
model("rp_agv", rp_agv_sdf(), "Warehouse AGV with the RealSense D435i (front post) and Pi Camera Module 3.")
# The AGV: the D435i with its own IMU.
write_openvins_config(out / "openvins_agv", AGV_RIG.stereo, camera_imu_spec("rp_agv", AGV_RIG.stereo),
                      "rp_agv")
PY
# The drones, from their profiles (robots/<name>/robot.yaml, and any on ROWPILOT_ROBOTS). One whose private
# files are not here (the Lacewing without its CAD) is skipped, unless it is the drone to fly.
FLEET=${FLEET:-$VEHICLE}
REQUIRE=()
for r in $FLEET; do [ "$r" = agv ] || REQUIRE+=(--require "$r"); done
"$PY" -m rowpilot.robots install "$OUT" "${REQUIRE[@]}" > /dev/null
cp "$HERE/gps_denied.parm" "$OUT/"
VEHICLES=()
SC_ARGS=(); [ -n "${SCENARIO:-}" ] && SC_ARGS=(--scenario "$SCENARIO")  # spots and lanes from a scenario file
if [ "$FLEET" = agv ] && [ -z "${SCENARIO:-}" ]; then
  MODEL=rp_agv; HOME_Z=0.0; CAMERA_LABEL="D435i infrared"; CAMS="infra1 infra2"; DEPTH_LABEL="D435i depth"
  VEHICLES=(--vehicle "model://$MODEL")
else
  # Each member of the fleet (one drone: itself), its own models, at its own spot (rowpilot/fleet.py)
  LANES=$(sed -n 's/.*--lanes[ =]\([0-9][0-9]*\).*/\1/p' <<< "${WAREHOUSE_ARGS:-}"); LANES=${LANES:-6}
  # shellcheck disable=SC2086  # FLEET is several names
  MEMBERS=$("$PY" -m rowpilot.robots fleet "$OUT" $FLEET --lanes "$LANES" --model-path "${AG_MODELS:-}" \
    "${SC_ARGS[@]}")
  FIRST=$(head -n 1 <<< "$MEMBERS")
  while read -r line; do
    KIND=drone; eval "$line"
    Z=0.2; YAW=0; [ "$KIND" = agv ] && Z=0.0 && YAW=${HOME_YAW:-0}  # the AGV stands on the floor
    VEHICLES+=(--vehicle "model://$MODEL@$HOME_X,$HOME_Y,$Z,$YAW")
  done <<< "$MEMBERS"
  eval "$FIRST"  # the window shows the first drone's cameras
fi
VEHICLE_Z=0.2; [ "$FLEET" = agv ] && VEHICLE_Z=0.0  # the AGV stands on the floor, without gravity
# shellcheck disable=SC2086  # WAREHOUSE_ARGS is several options
"$PY" -m rowpilot world --template "$HERE/world_template.sdf" --out "$OUT/worlds/warehouse.sdf" \
  --assets-dir "$OUT/models/warehouse_assets" "${VEHICLES[@]}" --vehicle-z "$VEHICLE_Z" ${WAREHOUSE_ARGS:-} \
  "${SC_ARGS[@]}"
LEFT=${CAMS%% *}
sed -e "s/@MODEL@/$MODEL/g" -e "s/@CAMERA@/$CAMERA_LABEL/g" -e "s/@LEFT@/$LEFT/g" -e "s/@DEPTH@/$DEPTH_LABEL/g" \
  "$HERE/gui.config" > "$OUT/gui.config"
echo "Installed into $OUT ($VEHICLE)"
