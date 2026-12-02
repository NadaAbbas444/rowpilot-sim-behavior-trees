"""The onboard computer that runs the localization, emulated on the PC that runs the simulation.

    pi5        Raspberry Pi 5    BCM2712, 4x Cortex-A76 @ 2.4 GHz      (for a drone of your own)
    Lacewing   Radxa Cubie A7Z   Allwinner A733, 2x Cortex-A76 @ 2.0 GHz + 6x Cortex-A55 @ 1.8 GHz

Two limits, both rough:
  - cores: the localization (OpenVINS, and the Lacewing's stereo matching) is pinned (taskset) to as many of
    the PC's fastest cores, one thread per physical core, as the board has big cores. The A733's six A55s are
    left out: they are several times slower than its A76s, and the flight-controller link, the camera driver
    and the rest of the system live there.
  - speed: each frame's processing is stretched to what it would take on the board, slowdown x its time on
    the PC, by waiting in simulation time before the result is published (vio_bridge --slowdown,
    stereo_depth --slowdown). Frames that come in meanwhile wait, and only the newest is kept, as a camera
    driver with a short queue does. The slowdown is the ratio of single-core scores (Geekbench 6):
    Pi 5 ~900 (770-960 in published runs), A733 ~630 (590-660), this PC (i9-14900HX) ~2900 (2700-3400).
    Another PC: set ROWPILOT_PC_SCORE to its single-core score.

What this does not model: memory bandwidth and caches (the boards' are much smaller), thermal throttling
(the Pi 5 needs its fan), and that the stretched time is spent waiting rather than using the cores.

    python -m rowpilot.board <board> cpus|slowdown
"""

from __future__ import annotations

import argparse
import os
from dataclasses import dataclass
from pathlib import Path

PC_SCORE = 2900.0  # Geekbench 6 single-core, i9-14900HX (the simulation PC)


@dataclass(frozen=True)
class Board:
    name: str
    big_cores: int
    single_core_score: float  # Geekbench 6

    def slowdown(self, pc_score: float | None = None) -> float:
        pc = pc_score or float(os.environ.get("ROWPILOT_PC_SCORE") or PC_SCORE)
        return max(1.0, pc / self.single_core_score)


BOARDS = {
    "pi5": Board("Raspberry Pi 5", 4, 900.0),
    "cubie_a7z": Board("Radxa Cubie A7Z", 2, 630.0),
}


def fastest_cpus(n: int, sysfs: Path = Path("/sys/devices/system/cpu")) -> list[int]:
    """n logical CPUs on n different physical cores, the fastest first (highest max clock), skipping CPU 0
    when there are enough others (the kernel's and interrupts' favourite)."""
    cores: dict[tuple[str, str], tuple[int, int]] = {}  # (package, core) -> (max kHz, first cpu)
    for d in sorted(sysfs.glob("cpu[0-9]*"), key=lambda p: int(p.name[3:])):
        cpu = int(d.name[3:])
        try:
            core = ((d / "topology/physical_package_id").read_text(), (d / "topology/core_id").read_text())
            khz = int((d / "cpufreq/cpuinfo_max_freq").read_text())
        except (OSError, ValueError):
            continue
        cores.setdefault(core, (khz, cpu))
    ranked = sorted(cores.values(), key=lambda c: (-c[0], c[1]))
    cpus = [c for _, c in ranked if c != 0] if len(ranked) > n else [c for _, c in ranked]
    return sorted(cpus[:n]) if cpus else list(range(n))


def member_cpus(cores: int, k: int, n: int, sysfs: Path = Path("/sys/devices/system/cpu")) -> list[int]:
    """Fleet member k of n: its own cores, from the n x cores fastest; members share when there are not enough."""
    pool = fastest_cpus(cores * n, sysfs)
    if len(pool) >= cores * n:
        return pool[k * cores : (k + 1) * cores]
    return [pool[(k * cores + i) % len(pool)] for i in range(cores)]


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("board", choices=sorted(BOARDS))
    ap.add_argument("what", choices=("cpus", "slowdown", "describe"))
    ap.add_argument("--share", default="0/1", metavar="K/N", help="fleet member K of N: its own cores (rowpilot.fleet)")
    a = ap.parse_args(argv)
    b = BOARDS[a.board]
    if a.what == "cpus":
        k, n = (int(v) for v in a.share.split("/"))
        print(",".join(str(c) for c in member_cpus(b.big_cores, k, n)))
    elif a.what == "slowdown":
        print(f"{b.slowdown():.2f}")
    else:
        print(f"{b.name}: {b.big_cores} cores, each {b.slowdown():.1f}x slower than this PC's")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
