"""The fleet's radio in the full simulation: every robot says where it is, and hears the others.

In a fleet (rowpilot.fleet) each robot's mission runs in its own process, as on the real robots. Each one
publishes its own estimate of where it is on one gz-transport topic (TOPIC), as JSON, every tick, and keeps
what it hears from the others: MissionContext.peers (rowpilot.mission), what the fleet's traffic rules use
(a peer in the way ahead; a busy lane mouth). A robot not heard for STALE_S is gone (its mission ended).

The same topic is there for your own multi-robot code: subscribe to it (gz.msgs.StringMsg) to know where
every robot says it is, or publish your own robots on it.

    {"name": "lacewing_0", "kind": "drone", "x": .., "y": .., "z": .., "radius": 0.22, "parked": false,
     "moving": true, "waiting": false, "t": ..}
"""

from __future__ import annotations

import json
import math
import threading
import time

from .mission import Peer
from .vehicle import VehicleState

TOPIC = "/rowpilot/fleet/poses"
STALE_S = 1.0  # wall-clock seconds


class FleetRadio:
    def __init__(self, name: str, kind: str = "drone", radius: float = 0.22, topic: str = TOPIC):
        from gz.msgs10.stringmsg_pb2 import StringMsg
        from gz.transport13 import Node

        self.name, self.kind, self.radius = name, kind, radius
        self._msg = StringMsg
        self._node = Node()
        self._pub = self._node.advertise(topic, StringMsg)
        self._heard: dict[str, tuple[float, Peer]] = {}
        self._lock = threading.Lock()
        self._last: tuple[float, float, float, float, float] | None = None  # t, x, y, z, yaw said last
        self._node.subscribe(StringMsg, topic, self._hear)

    def _hear(self, msg) -> None:
        try:
            d = json.loads(msg.data)
            if d["name"] == self.name:
                return
            p = Peer(
                d["name"],
                d["x"],
                d["y"],
                d["z"],
                d.get("radius", 0.22),
                d.get("kind", "drone"),
                d.get("parked", False),
                d.get("moving", True),
                d.get("waiting", False),
            )
        except (ValueError, KeyError, TypeError):
            return
        with self._lock:
            self._heard[p.name] = (time.monotonic(), p)

    def say(self, s: VehicleState | None, parked: bool | None = None, waiting: bool = False) -> None:
        """Tell the others where this robot is (its estimate)."""
        if s is None:
            return
        parked = (not s.armed and s.landed) if parked is None else parked
        moving, last = True, self._last
        if last and s.t > last[0]:
            dt = s.t - last[0]
            speed = math.dist((s.x, s.y, s.z), last[1:4]) / dt
            turn = abs((s.yaw - last[4] + math.pi) % (2 * math.pi) - math.pi) / dt
            moving = speed > 0.05 or turn > 0.03
        if not last or s.t > last[0]:
            self._last = (s.t, s.x, s.y, s.z, s.yaw)
        m = self._msg()
        m.data = json.dumps(
            {
                "name": self.name,
                "kind": self.kind,
                "x": s.x,
                "y": s.y,
                "z": s.z,
                "radius": self.radius,
                "parked": parked,
                "moving": moving,
                "waiting": waiting,
                "t": s.t,
            }  # fmt: skip
        )
        self._pub.publish(m)

    def peers(self) -> list[Peer]:
        """The others heard lately."""
        now = time.monotonic()
        with self._lock:
            return [p for t, p in self._heard.values() if now - t < STALE_S]
