# rowpilot in a container: the Python simulator, the editor and the full simulation (Gazebo Harmonic +
# ArduPilot SITL + OpenVINS), without installing any of it on your computer. Build and run it with
# docker/rowpilot.sh (docs/docker.md).
#
# The image is built by the same setup script as a local install (scripts/setup_ardupilot_sim.sh), so it
# matches it: ArduPilot, ardupilot_gazebo and OpenVINS at the tested commits, in /opt/sim.

# ---- the editor's web page ---------------------------------------------------------------------
FROM node:22-bookworm-slim AS web
WORKDIR /web
COPY web/package.json web/package-lock.json ./
RUN npm ci --no-audit --no-fund
COPY web/ ./
RUN npm run build

# ---- the simulation --------------------------------------------------------------------------------
FROM ubuntu:22.04
ENV DEBIAN_FRONTEND=noninteractive TZ=Etc/UTC LANG=C.UTF-8
# What the setup script expects to find (it installs the rest), and what the run script uses.
RUN apt-get update -q && apt-get install -y -q --no-install-recommends \
      sudo curl ca-certificates gnupg lsb-release git python3 python3-venv python3-pip \
      procps iproute2 util-linux psmisc \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /rowpilot
# Only what the setup needs first, so that changing rowpilot's code does not rebuild ArduPilot and OpenVINS.
COPY pyproject.toml README.md LICENSE ./
COPY rowpilot/__init__.py rowpilot/__init__.py
COPY rowpilot/editor/__init__.py rowpilot/editor/__init__.py
COPY vio_bridge/ vio_bridge/
COPY scripts/setup_ardupilot_sim.sh scripts/
RUN ./scripts/setup_ardupilot_sim.sh /opt/sim \
    && .venv-sim/bin/pip install -q "fastapi>=0.110" "uvicorn[standard]>=0.29" "httpx>=0.27" "pytest>=7" \
    && rm -rf /var/lib/apt/lists/* /root/.cache /opt/sim/ardupilot/build/sitl/ArduCopter /opt/sim/ardupilot/.git
# rowpilot itself (private/ and the outputs stay out: .dockerignore)
COPY . .
COPY --from=web /web/dist web/dist
RUN .venv-sim/bin/pip install -q --no-deps -e ".[plot,stereo,editor]"
ENV PATH=/rowpilot/.venv-sim/bin:$PATH PYTHONNOUSERSITE=1 GZ_IP=127.0.0.1 \
    ROWPILOT_ARDUPILOT=/opt/sim/ardupilot ROWPILOT_ARDUPILOT_GAZEBO=/opt/sim/ardupilot_gazebo
EXPOSE 8000
COPY docker/entrypoint.sh /usr/local/bin/rowpilot-entrypoint
ENTRYPOINT ["rowpilot-entrypoint"]
CMD ["editor"]
