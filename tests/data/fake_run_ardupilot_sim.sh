#!/usr/bin/env bash
# Behaves like run_ardupilot_sim.sh with STREAM=1: progress lines, OpenVINS's log, then the run as JSON.
set -e
echo "Starting Gazebo (log: $OUT_DIR/gazebo.log) ..."
if [ "${FAKE_SLOW_START:-0}" = 1 ]; then sleep 600; fi
echo "warehouse: $WAREHOUSE_ARGS window: $HEADLESS vehicle: $VEHICLE sim: ${SIM:-}"
printf '\033[33m[init]: failed static init: no accel jerk detected\n[init]: failed static init: no accel jerk detected\n[init]: successful initialization in 0.0002 seconds\n[ZUPT]: accepted\n' > "$OUT_DIR/openvins.log"
sleep 0.8
ID=$(python3 -c "import json,sys; g=json.load(open(sys.argv[1])); print(next(n['id'] for n in g['nodes'] if n['name']=='Takeoff'))" "$TREE")
if [ "$(wc -w <<< "${FLEET:-}")" -gt 1 ]; then  # a fleet: each drone's mission lines, tagged with its name
  K=0
  for R in $FLEET; do
    N="${R}_$K"; mkdir -p "$OUT_DIR/$N"
    printf '[init]: successful initialization in 0.0002 seconds\n' > "$OUT_DIR/$N/openvins.log"
    echo "[$N] @rowpilot {\"kind\": \"tick\", \"t\": 18.$K, \"x\": -2.5, \"y\": $K.0, \"z\": 0.5, \"yaw\": 0.0, \"est_x\": -2.5, \"est_y\": $K.0, \"battery\": 100, \"vo_ok\": true, \"node\": \"Takeoff\"}"
    echo "[$N] @rowpilot {\"kind\": \"event\", \"t\": 18.0, \"type\": \"status\", \"node\": \"Takeoff\", \"id\": \"$ID\", \"status\": \"RUNNING\"}"
    echo "[$N] Arming"
    echo "[$N] @rowpilot {\"kind\": \"summary\", \"outcome\": \"completed\", \"sim_duration_s\": 2$K.0, \"battery_end_pct\": 9$K, \"lanes_completed\": [$K], \"lane_rms_error_m\": {\"$K\": 0.04}, \"max_lane_error_m\": 0.1$K}"
    K=$((K + 1))
  done
  sleep 0.8
  echo "Results in $OUT_DIR"
  exit 0
fi
echo '@rowpilot {"kind": "event", "type": "system", "source": "ekf", "node": "ekf", "msg": "EKF3 has a position from the visual odometry"}'
echo '@rowpilot {"kind": "event", "type": "system", "source": "mavlink", "node": "mavlink", "msg": "GUIDED mode, motors armed"}'
echo "@rowpilot {\"kind\": \"event\", \"t\": 18.0, \"type\": \"status\", \"node\": \"Takeoff\", \"id\": \"$ID\", \"status\": \"RUNNING\"}"
for i in 1 2 3; do
  echo "@rowpilot {\"kind\": \"tick\", \"t\": 18.$i, \"x\": -2.5, \"y\": 0.0, \"z\": 0.$i, \"yaw\": 0.0, \"est_x\": -2.5, \"est_y\": 0.0, \"battery\": 100, \"vo_ok\": true, \"armed\": true, \"node\": \"Takeoff\"}"
done
if [ "${FAKE_SIM_DIES:-0}" = 1 ]; then
  # Gazebo has died mid-flight: ArduCopter waits for it for ever (ignoring SIGTERM here, and holding this
  # script's output), and the mission takes the stop but cannot land: no more ticks, no end.
  (trap '' TERM; exec sleep 600) &
  echo $! > "$OUT_DIR/leftover.pid"
  read -r line
  echo '@rowpilot {"kind": "event", "type": "system", "source": "editor", "node": "editor", "msg": "stop requested: landing"}'
  sleep 600
fi
if [ "${FAKE_WAIT_FOR_STOP:-0}" = 1 ]; then
  read -r line
  echo '@rowpilot {"kind": "event", "type": "system", "source": "editor", "node": "editor", "msg": "stop requested: landing"}'
  OUTCOME="stopped by user (ArduPilot landing in place)"
else
  OUTCOME=completed
fi
echo "@rowpilot {\"kind\": \"summary\", \"outcome\": \"$OUTCOME\", \"sim_duration_s\": 20.5, \"battery_end_pct\": 99, \"lanes_completed\": [], \"lane_rms_error_m\": {}, \"max_lane_error_m\": 0}"
echo "Results in $OUT_DIR"
