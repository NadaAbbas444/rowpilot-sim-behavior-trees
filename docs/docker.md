# Docker: everything without installing it

Level 3 of the setup ([setup.md](setup.md)) installs Gazebo Harmonic and its libraries from apt and builds
ArduPilot, ardupilot_gazebo and OpenVINS, which can clash with libraries of your own. The Docker image holds
all of it instead: the Python simulator, the editor and the full simulation (Gazebo + ArduPilot SITL + OpenVINS),
built by the same setup script at the same tested commits. On your computer you need only Docker.

```bash
docker/rowpilot.sh build                      # once: ~40 minutes, ~9 GB
docker/rowpilot.sh editor                     # the editor on http://127.0.0.1:8000
```

## What it runs

| command | |
|---|---|
| `docker/rowpilot.sh editor` | the editor on http://127.0.0.1:8000 (`PORT=8080` for another port): the Python simulator and Gazebo runs |
| `docker/rowpilot.sh sim [VAR=value …]` | the full simulation, as `scripts/run_ardupilot_sim.sh` with the same variables: `FLEET="iris agv"`, `SCENARIO=examples/scenarios/drone_and_agv.yaml` (a file on your computer), `WAREHOUSE_ARGS="--lanes 2"`, `HEADLESS=1` … |
| `docker/rowpilot.sh run ARGS` | `python -m rowpilot ARGS`, e.g. `run --scenario examples/scenarios/drone_and_agv.yaml --out runs/x` |
| `docker/rowpilot.sh test` | the tests |
| `docker/rowpilot.sh shell` | a shell inside (rowpilot in `/rowpilot`, ArduPilot and the rest in `/opt/sim`) |

**Kept on your computer**, in the repository folder, and mounted: `runs/` (every run's results) and `trees/`
(the editor's saved trees). Your own robot profiles ([robots.md](robots.md)): `ROWPILOT_ROBOTS=<folder>
docker/rowpilot.sh editor`. Changes to rowpilot's code need `docker/rowpilot.sh build` again, which takes
seconds: ArduPilot and OpenVINS are in a layer of their own.

**Private files.** `private/` (the Lacewing's CAD, which is not public) is never copied into the image
(`.dockerignore`). When it is in your repository folder, it is mounted read-only at run time, so the
Lacewing flies in the container too, and an image you share carries none of it.

## The GPU and the Gazebo window

- **GPU.** Gazebo renders five cameras per drone. Without the NVIDIA GPU it renders them on the CPU, about
  100x slower than real time. For Docker to reach the GPU, install the NVIDIA Container Toolkit and tell
  Docker about it, once:
  ```bash
  sudo nvidia-ctk runtime configure --runtime=docker && sudo systemctl restart docker
  ```
  `docker/rowpilot.sh` uses the GPU when Docker can reach it, and says so when it cannot.
- **The window.** The Gazebo window comes up on your screen through X11 (`DISPLAY` and `/tmp/.X11-unix`,
  allowed with `xhost +local:docker`). Without a display, or with `HEADLESS=1`, the simulation runs headless;
  the editor shows the run either way.

## Limits

- Linux hosts with X11. On Wayland, XWayland usually works. macOS and Windows run the Python simulator and the
  editor, but Gazebo needs a GPU-backed display the container can reach.
- Isaac Sim is not in the image (it is a separate 30 GB install, [setup.md](setup.md)).
