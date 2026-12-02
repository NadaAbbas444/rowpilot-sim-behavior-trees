#!/usr/bin/env bash
# rowpilot in Docker: nothing to install on this computer but Docker (docs/docker.md).
#   docker/rowpilot.sh build                 build the image (once, ~40 minutes, ~9 GB)
#   docker/rowpilot.sh editor                the editor on http://127.0.0.1:8000 (Python simulator and Gazebo)
#   docker/rowpilot.sh sim [VAR=value ...]   the full simulation, e.g. FLEET="iris agv" or SCENARIO=...
#   docker/rowpilot.sh run ARGS ...          python -m rowpilot ARGS (e.g. run --scenario examples/...)
#   docker/rowpilot.sh test                  the tests
#   docker/rowpilot.sh shell                 a shell inside
# Kept on this computer, in the repository folder: runs/ (results), trees/ (the editor's saved trees). Your own
# robot profiles: ROWPILOT_ROBOTS=<folder> docker/rowpilot.sh ... (mounted). private/ (the Lacewing's CAD, not
# public) is mounted read-only when it is there; it is never part of the image.
# GPU: the NVIDIA GPU is used when Docker can reach it (the NVIDIA Container Toolkit, docs/docker.md); without it
# Gazebo renders the cameras on the CPU, much slower. The Gazebo window: through this computer's X display.
set -euo pipefail
REPO=$(cd "$(dirname "$0")/.." && pwd)
IMAGE=${ROWPILOT_IMAGE:-rowpilot:latest}
cmd=${1:-editor}; shift || true

if [ "$cmd" = build ]; then
  exec docker build -f "$REPO/docker/Dockerfile" -t "$IMAGE" "$@" "$REPO"
fi

mkdir -p "$REPO/runs" "$REPO/trees"
args=(--rm --init --name "rowpilot-$cmd-$$" --ipc=host
  -v "$REPO/runs:/rowpilot/runs" -v "$REPO/trees:/rowpilot/trees"
  -e "OUT_DIR=${OUT_DIR:-}" -e "HOST_UID=$(id -u)" -e "HOST_GID=$(id -g)")
[ -d "$REPO/private" ] && args+=(-v "$REPO/private:/rowpilot/private:ro")
if [ -n "${ROWPILOT_ROBOTS:-}" ]; then
  args+=(-v "$(cd "$ROWPILOT_ROBOTS" && pwd):/robots:ro" -e ROWPILOT_ROBOTS=/robots)
fi
# The NVIDIA GPU, if Docker can use it
GPU_ARGS=(--gpus all -e NVIDIA_DRIVER_CAPABILITIES=graphics,compute,utility)
if docker run --rm "${GPU_ARGS[@]}" "$IMAGE" true > /dev/null 2>&1; then
  args+=("${GPU_ARGS[@]}")
else
  echo "note: no GPU for Docker (NVIDIA Container Toolkit not set up?): Gazebo renders on the CPU, slowly" >&2
fi
# The Gazebo window, on this computer's display (HEADLESS=1 for none)
if [ -n "${DISPLAY:-}" ] && [ "${HEADLESS:-0}" != 1 ]; then
  xhost +local:docker > /dev/null 2>&1 || true
  args+=(-e "DISPLAY=$DISPLAY" -v /tmp/.X11-unix:/tmp/.X11-unix:rw)
else
  HEADLESS=1
  args+=(-e HEADLESS=1)
fi
[ -t 0 ] && args+=(-it)

case "$cmd" in
  editor) exec docker run "${args[@]}" -p "${PORT:-8000}:8000" "$IMAGE" editor "$@" ;;
  sim)
    # a scenario file from this computer: mounted, and passed by its path inside
    for a in "$@"; do
      case "$a" in SCENARIO=*)
        f=${a#SCENARIO=}; f=$(cd "$(dirname "$f")" && pwd)/$(basename "$f")
        args+=(-v "$f:/rowpilot/runs/.scenario.yaml:ro")
        set -- "${@/SCENARIO=*/SCENARIO=/rowpilot/runs/.scenario.yaml}" ;;
      esac
    done
    exec docker run "${args[@]}" "$IMAGE" sim "HEADLESS=${HEADLESS:-0}" "$@" ;;
  run) exec docker run "${args[@]}" "$IMAGE" python -m rowpilot "$@" ;;
  test) exec docker run "${args[@]}" "$IMAGE" test "$@" ;;
  shell) exec docker run "${args[@]}" "$IMAGE" bash ;;
  *) echo "usage: docker/rowpilot.sh build|editor|sim|run|test|shell (docs/docker.md)" >&2; exit 2 ;;
esac
