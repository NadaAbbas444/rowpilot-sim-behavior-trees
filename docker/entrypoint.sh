#!/usr/bin/env bash
# The container's commands (docker/rowpilot.sh passes them on):
#   editor               the behaviour tree editor on port 8000 (Python simulator and Gazebo runs)
#   sim [VAR=value ...]  the full simulation, scripts/run_ardupilot_sim.sh (e.g. SCENARIO=... FLEET=...)
#   test                 the tests
#   anything else        run as a command (bash, python -m rowpilot run ...)
set -e
cd /rowpilot
# What it writes into the mounted folders (runs/, trees/) is handed back to the user on the host (HOST_UID,
# HOST_GID from docker/rowpilot.sh), else they would belong to root.
give_back() { [ -n "${HOST_UID:-}" ] && chown -R "$HOST_UID:${HOST_GID:-$HOST_UID}" /rowpilot/runs /rowpilot/trees 2>/dev/null || true; }
trap give_back EXIT
case "${1:-editor}" in
  editor)
    shift || true
    python -m rowpilot editor --host 0.0.0.0 --port 8000 --trees /rowpilot/trees \
      --ardupilot "$ROWPILOT_ARDUPILOT" --ardupilot-gazebo "$ROWPILOT_ARDUPILOT_GAZEBO" "$@" ;;
  sim)
    shift
    env "$@" ./scripts/run_ardupilot_sim.sh "$ROWPILOT_ARDUPILOT" "$ROWPILOT_ARDUPILOT_GAZEBO" ;;
  test)
    shift
    python -m pytest -q "$@" ;;
  *)
    "$@" ;;
esac
