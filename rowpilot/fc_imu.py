"""The flight controller's IMU for OpenVINS: ArduPilot's IMU over MAVLink, as on the real drones.

Neither drone has a camera IMU: OpenVINS on the onboard computer uses the flight controller's, which
ArduPilot streams over MAVLink (HIGHRES_IMU at 200 Hz, its own port: SERIAL1, SITL's TCP 5762; on the
drone a serial link to the onboard computer at 921600 baud). This node turns it into gz.msgs.IMU on
/<model>/fc_imu, which vio_bridge reads:

  - axes: ArduPilot's body frame is FRD; rowpilot's (and OpenVINS's IMU frame here) FLU;
  - values: what ArduPilot's AHRS uses (after its own low-pass filters, INS_GYRO_FILTER/INS_ACCEL_FILTER),
    from the airframe's IMU at its centre of mass (airframe.quad_sdf);
  - time: ArduPilot stamps samples with its boot time; the cameras are stamped with the simulation clock.
    The offset between them is constant (SITL runs in lock-step with the simulator) and is estimated as the
    smallest difference seen between the simulation clock and the samples' stamps over the first seconds
    (the role TIMESYNC plays between a real flight controller and its onboard computer).

    python -m rowpilot.fc_imu [--model rp_lacewing] [--url tcp:127.0.0.1:5762]
"""

from __future__ import annotations

import argparse
import math
import time

import numpy as np

FRD_TO_FLU = np.diag([1.0, -1.0, -1.0])
RATE_HZ = 200.0


def to_flu(acc_frd, gyro_frd) -> tuple[np.ndarray, np.ndarray]:
    return FRD_TO_FLU @ np.asarray(acc_frd, float), FRD_TO_FLU @ np.asarray(gyro_frd, float)


class ClockOffset:
    """sim time = flight-controller time + offset. The offset is the smallest (sim clock - stamp) seen
    over the first `settle` samples (the delivery delay only ever adds to it), then held."""

    def __init__(self, settle: int = 400):
        self.settle, self.n, self.offset = settle, 0, math.inf

    def update(self, sim_now: float, fc_t: float) -> None:
        if self.n < self.settle:
            self.offset = min(self.offset, sim_now - fc_t)
            self.n += 1

    @property
    def ready(self) -> bool:
        return self.n >= self.settle

    def __call__(self, fc_t: float) -> float:
        return fc_t + self.offset


def connect(url: str, timeout_s: float = 300.0):
    from pymavlink import mavutil

    end = time.monotonic() + timeout_s
    while True:
        try:
            conn = mavutil.mavlink_connection(url, source_system=200, source_component=192)
            if conn.wait_heartbeat(timeout=5):
                return mavutil, conn
            conn.close()
        except OSError:
            pass
        if time.monotonic() > end:
            raise TimeoutError(f"no flight controller at {url}")
        time.sleep(1.0)


def main(argv: list[str] | None = None) -> int:
    from .robots import default_model

    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--model", default=default_model())
    ap.add_argument("--url", default="tcp:127.0.0.1:5762", help="ArduPilot's MAVLink port for the onboard computer")
    ap.add_argument("--world", default="warehouse")
    a = ap.parse_args(argv)

    from gz.msgs10.clock_pb2 import Clock
    from gz.msgs10.imu_pb2 import IMU
    from gz.transport13 import Node

    node = Node()
    clock = {"t": None}

    def on_clock(m) -> None:
        clock["t"] = m.sim.sec + 1e-9 * m.sim.nsec

    node.subscribe(Clock, f"/world/{a.world}/clock", on_clock)
    pub = node.advertise(f"/{a.model}/fc_imu", IMU)
    mavutil, conn = connect(a.url)
    mav = mavutil.mavlink

    def request() -> None:
        conn.mav.command_long_send(
            conn.target_system,
            conn.target_component,
            mav.MAV_CMD_SET_MESSAGE_INTERVAL,
            0,
            mav.MAVLINK_MSG_ID_HIGHRES_IMU,
            1e6 / RATE_HZ,
            0,
            0,
            0,
            0,
            0,
        )

    request()
    print(f"[fc_imu] {a.url} HIGHRES_IMU (FRD) -> /{a.model}/fc_imu (FLU, simulation time)", flush=True)
    offset = ClockOffset()
    count, last_fc_t, last_report, last_request = 0, -1.0, time.monotonic(), time.monotonic()
    while True:
        m = conn.recv_match(type="HIGHRES_IMU", blocking=True, timeout=1.0)
        now = time.monotonic()
        if count == 0 and now - last_request > 2.0:
            request()  # until the stream comes: ArduPilot may not have listened yet
            last_request = now
        if m is None:
            continue
        fc_t = m.time_usec * 1e-6
        if clock["t"] is None or fc_t <= last_fc_t:
            continue
        last_fc_t = fc_t
        offset.update(clock["t"], fc_t)
        if not offset.ready:
            continue
        acc, gyro = to_flu((m.xacc, m.yacc, m.zacc), (m.xgyro, m.ygyro, m.zgyro))
        t = offset(fc_t)
        o = IMU()
        o.header.stamp.sec = int(t)
        o.header.stamp.nsec = int((t - int(t)) * 1e9)
        o.linear_acceleration.x, o.linear_acceleration.y, o.linear_acceleration.z = (float(v) for v in acc)
        o.angular_velocity.x, o.angular_velocity.y, o.angular_velocity.z = (float(v) for v in gyro)
        o.orientation.w = 1.0
        pub.publish(o)
        count += 1
        if now - last_report > 5.0:
            last_report = now
            print(f"[fc_imu] {count} samples, clock offset {offset.offset:.4f} s", flush=True)


if __name__ == "__main__":
    raise SystemExit(main())
