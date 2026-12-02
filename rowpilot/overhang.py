"""Things sticking out of the shelves into the aisles, high up: stock not pushed back, loose straps.

Two kinds, both seeded by the layout alone, so every simulator puts them in the same places:
- "top": a carton pushed out over the beam near the top of the rack (from 2.25-2.6 m, down to 1.9 m at the
  lowest), 25-50 cm into the aisle. From above it covers part of the aisle; the drone flies under it.
- "droop": a strap or wrapping film hanging lower, its end at 1.85-2.0 m (never below LOWEST_M), 30-60 cm
  into the aisle: just above the mission's obstacle check for a drone at 1.5 m (0.3 m over it), in the upper
  part of its cameras' view. Flown higher, the drone sees it as something in the way.

The Gazebo world draws them (gazebo_world._overhang_visuals), Isaac Sim takes them from that world, and the
Python simulator narrows the aisle where they are (sim.SimVehicle). Visuals only: a drone brushing one does
not crash.

    warehouse:
      overhang: light      # none (default), light or heavy
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .layout import WarehouseLayout

# things per metre of rack face, and the share of them that droop lower
LEVELS: dict[str, tuple[float, float]] = {"none": (0.0, 0.0), "light": (0.35, 0.3), "heavy": (0.9, 0.4)}
SPRAY_WIDTH_M = 0.35  # along the row
VARIANTS = 3  # looks of each kind (the carton texture a "top" one gets)
TOP_REACH_M, TOP_DROP_M = 0.4, 0.4  # typical size; each one is scaled from it
DROOP_REACH_M, DROOP_DROP_M = 0.45, 0.5
LOWEST_M = 1.85  # nothing hangs lower: above the mission's obstacle check (0.3 m over a drone at 1.5 m)


@dataclass(frozen=True)
class Overhang:
    row: int  # rack (layout.rack_centers_y)
    side: int  # +1: into the lane at +y of the row (lane `row`), -1: into lane `row - 1`
    x: float  # m along the row
    kind: str  # "top" or "droop"
    reach: float  # m into the lane, past the rack face
    z_top: float  # where it comes out of the rack
    z_low: float  # its lowest point
    variant: int

    @property
    def lane(self) -> int:
        return self.row if self.side > 0 else self.row - 1

    @property
    def drop(self) -> float:
        return self.z_top - self.z_low


def overhangs(layout: WarehouseLayout) -> list[Overhang]:
    """Everything sticking out over a lane (none for layout.overhang "none")."""
    per_m, droop_share = LEVELS[layout.overhang]
    if per_m <= 0:
        return []
    rng = np.random.default_rng(7919 + 31 * layout.n_lanes)
    L, h = layout.row_length, layout.rack_height
    out = []
    for row in range(layout.n_lanes + 1):
        for side in (-1, 1):
            if not 0 <= (row if side > 0 else row - 1) < layout.n_lanes:
                continue  # the outer faces look at the walls
            n = rng.poisson(per_m * L)
            for x in np.sort(rng.uniform(0.3, L - 0.3, n)):
                droop = rng.random() < droop_share
                variant = int(rng.integers(0, VARIANTS))
                if droop:
                    z_top = h - rng.uniform(0.2, 0.5)
                    z_low, reach = rng.uniform(LOWEST_M, LOWEST_M + 0.15), rng.uniform(0.3, 0.6)
                else:
                    z_top = h - rng.uniform(0.0, 0.35)
                    z_low, reach = z_top - rng.uniform(0.2, 0.35), rng.uniform(0.25, 0.5)
                out.append(Overhang(row, side, float(x), "droop" if droop else "top", reach, z_top, z_low, variant))
    return out
