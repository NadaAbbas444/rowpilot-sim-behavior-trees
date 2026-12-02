"""Warehouse geometry in the map frame.

Map frame: origin at the start of lane 0, x along the racks, y across them (left when facing +x).
The drone flies in the free *lanes* (aisles) between shelf racks. Lane i is centred at y = i * pitch.
Rack k (rack_depth deep, rack_height tall and row_length long) sits between lane
k-1 and lane k, so n lanes need n + 1 racks. The cross-aisle is the cross-aisle in front of the racks.

closed_end (the default): the aisles are dead ends, closed by the end wall at x = row_length. The drone
enters every aisle from the near cross-aisle (x < 0), sweeps it to the closed end, turns round and flies
back out the same aisle, then crosses to the next one. With closed_end=False both ends are open and the
aisles are swept serpentine: even ones towards +x, odd ones towards -x, turning in the far cross-aisle.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class WarehouseLayout:
    n_lanes: int = 6
    row_length: float = 40.0 / 3  # m, length of the racks (x from 0 to row_length)
    path_width: float = 1.6  # m, free width of a lane between the two rack faces
    rack_depth: float = 0.4  # m, depth of one rack (across the lane)
    rack_height: float = 2.6  # m
    cross_aisle: float = 1.5  # m, free space before the rows (and beyond them, if the far end is open)
    closed_end: bool = True  # lanes closed at x = row_length: in and back out the same lane
    end_clearance: float = 1.0  # m, how close to the closed end the drone flies before turning round
    overhang: str = "none"  # things sticking out into the lanes up high: none, light or heavy (rowpilot/overhang.py)

    def __post_init__(self) -> None:
        if self.overhang not in ("none", "light", "heavy"):
            raise ValueError(f"overhang must be none, light or heavy, not {self.overhang!r}")

    @property
    def pitch(self) -> float:
        return self.path_width + self.rack_depth

    @property
    def home(self) -> tuple[float, float]:
        """Take-off and landing spot, in the near cross-aisle next to lane 0."""
        return (-self.cross_aisle - 1.0, 0.0)

    def lane_center_y(self, lane: int) -> float:
        return lane * self.pitch

    def rack_centers_y(self) -> list[float]:
        return [(k - 0.5) * self.pitch for k in range(self.n_lanes + 1)]

    def rack_face_ys(self) -> list[float]:
        """y of every long rack face (two per rack). Faces run from x=0 to x=row_length."""
        faces = []
        for c in self.rack_centers_y():
            faces += [c - self.rack_depth / 2, c + self.rack_depth / 2]
        return faces

    @property
    def far_x(self) -> float:
        """x of the far warehouse wall: the closed lane ends, or beyond the far cross-aisle."""
        return self.row_length if self.closed_end else self.row_length + self.cross_aisle + 2.0

    def lane_direction(self, lane: int) -> int:
        """Direction the lane is entered and swept in (+1 towards +x)."""
        return 1 if self.closed_end or lane % 2 == 0 else -1

    def turn_x(self) -> float:
        """Closed lanes: where the drone turns round, end_clearance before the closed end."""
        return self.row_length - self.end_clearance

    def lane_yaw(self, lane: int) -> float:
        return 0.0 if self.lane_direction(lane) > 0 else math.pi

    def lane_entry(self, lane: int) -> tuple[float, float]:
        x = -self.cross_aisle if self.lane_direction(lane) > 0 else self.row_length + self.cross_aisle
        return (x, self.lane_center_y(lane))

    def lane_exit(self, lane: int) -> tuple[float, float]:
        """Where the drone leaves the lane: back where it came in if the lane is closed."""
        if self.closed_end:
            return self.lane_entry(lane)
        x = self.row_length + self.cross_aisle if self.lane_direction(lane) > 0 else -self.cross_aisle
        return (x, self.lane_center_y(lane))

    def planned_route(
        self, lanes: list[int] | None = None, home: tuple[float, float] | None = None
    ) -> list[tuple[float, float]]:
        """The intended flight path, as the mission tree plans it: from home through every lane (in to
        the turning point and back out for closed lanes; through to the far cross-aisle for open ones),
        then home along the near cross-aisle. lanes, home: one drone's share in a fleet (rowpilot.fleet)."""
        home = home or self.home
        route = [home]
        for i in range(self.n_lanes) if lanes is None else lanes:
            route.append(self.lane_entry(i))
            if self.closed_end:
                route += [(self.turn_x(), self.lane_center_y(i)), self.lane_entry(i)]
            else:
                route.append(self.lane_exit(i))
        last_x, last_y = route[-1]
        if last_x > 0:  # ended in the far cross-aisle: back along the last lane, never through a rack
            route.append((-self.cross_aisle, last_y))
        route.append(home)
        return route

    def progress_along_lane(self, lane: int, x: float) -> float:
        """Distance travelled along the racks of a lane (0 at the row start, row_length at the end)."""
        return x if self.lane_direction(lane) > 0 else self.row_length - x

    def nearest_lane(self, y: float) -> int:
        return min(max(round(y / self.pitch), 0), self.n_lanes - 1)

    def in_rack(self, x: float, y: float, margin: float = 0.0) -> bool:
        """True if (x, y) lies inside a rack (expanded by margin, e.g. the drone's radius)."""
        if not (-margin <= x <= self.row_length + margin):
            return False
        half = self.rack_depth / 2 + margin
        return any(abs(y - c) <= half for c in self.rack_centers_y())
