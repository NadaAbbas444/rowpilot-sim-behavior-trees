"""Depth from a stereo pair (the Lacewing's two OV9281s), for the lane perception, on the onboard computer.

The OV9281 pair has no depth output: depth is computed from the two images, as on the drone. OpenCV's
semi-global block matching (StereoSGBM) on the pair halved to the matching resolution (OV9281Stereo.
depth_size), then depth = fx * baseline / disparity, along the optical axis (as Gazebo's depth camera gives
it, so the lane perception does not change). The simulated cameras are ideal, parallel and the same height:
the pair is rectified already. On the drone, rectify with the stereo calibration first (cv2.stereoRectify,
fisheye model for the 130 deg lens).

The drone sees part of itself (the front of its frame, at the top of the images). Matching there gives false
points half a metre ahead, which narrow the lane and look like obstacles; robots mask out their own body. With a
self mask (<gz>/self_mask_<profile>.png, which a profile's install writes from its CAD: self_mask), those pixels
are +inf: where the left camera sees the body, and where the right camera does at any disparity searched.

Publishes gz.msgs.Image R_FLOAT32 on /<model>/depth, stamped with the images' time; no match: +inf.
With --slowdown (rowpilot.board), each depth image is published only after the time it would take on the
onboard computer (in simulation time), and frames that come in meanwhile are dropped but the newest.

    python -m rowpilot.stereo_depth [--model rp_lacewing] [--gz-dir build/gz] [--slowdown 4.6]
"""

from __future__ import annotations

import argparse
import math
import threading
import time
from pathlib import Path

import numpy as np

from .sensors import Camera, OV9281Stereo

MIN_DEPTH_M = 0.25  # the disparity search reaches this close
TRUSTED_DEPTH_M = 0.3  # matches nearer than this are dropped (see StereoMatcher.depth)


def num_disparities(depth_cam: Camera, baseline: float, min_depth: float = MIN_DEPTH_M) -> int:
    """Disparity search range (a multiple of 16) that reaches down to min_depth."""
    return int(math.ceil(depth_cam.fx * baseline / min_depth / 16.0)) * 16


def _project(points: np.ndarray, cam: Camera) -> tuple[np.ndarray, np.ndarray]:
    """Body-frame points (N, 3) into the camera's pixels (u, v), and which are in front of it."""
    from .sensors import _rot

    x, y, z, roll, pitch, yaw = cam.pose
    pc = (np.asarray(points, float) - [x, y, z]) @ _rot(roll, pitch, yaw)  # camera FLU: x along the optical axis
    front = pc[:, 0] > 0.02
    depth = np.where(front, pc[:, 0], 1.0)
    uv = np.stack([cam.cx - cam.fx * pc[:, 1] / depth, cam.cy - cam.fx * pc[:, 2] / depth], axis=1)
    return uv, front


def self_mask(triangles: np.ndarray, stereo: OV9281Stereo, margin_px: int = 3) -> np.ndarray:
    """Where the drone sees itself in the depth image (True: masked), from its own mesh (triangles (n, 3, 3)
    in the body frame): the body as the left camera sees it, and every left pixel whose match in the right
    image, at any disparity searched, would be on the body."""
    import cv2

    cam = stereo.depth()
    w, h = cam.width, cam.height
    masks = []
    for side in ("left", "right"):
        c = stereo.ir(side)
        c = Camera(c.name, w, h, c.hfov_deg, c.rate_hz, c.pose)  # at the matching resolution
        tri = np.asarray(triangles, float).reshape(-1, 3)
        uv, front = _project(tri, c)
        uv, front = uv.reshape(-1, 3, 2), front.reshape(-1, 3).all(axis=1)
        m = np.zeros((h, w), np.uint8)
        polys = [np.round(p).astype(np.int32) for p in uv[front] if np.abs(p).max() < 1e5]
        if polys:
            cv2.fillPoly(m, polys, 1)
        masks.append(m.astype(bool))
    left, right = masks
    out = left.copy()
    for d in range(num_disparities(cam, stereo.baseline) + 1):  # left pixel u matches right pixel u - d
        out[:, d:] |= right[:, : w - d]
    if margin_px:
        out = cv2.dilate(out.astype(np.uint8), np.ones((2 * margin_px + 1,) * 2, np.uint8)).astype(bool)
    return out


def write_self_mask(path: Path, triangles: np.ndarray, stereo: OV9281Stereo) -> Path:
    from PIL import Image

    Image.fromarray((self_mask(triangles, stereo) * 255).astype(np.uint8)).save(path)
    return path


def load_self_mask(gz_dir: Path, model: str) -> np.ndarray | None:
    """The self mask of the drone whose Gazebo model this is, if its install wrote one."""
    from PIL import Image

    from .robots import by_model

    f = gz_dir / f"self_mask_{by_model(model).name}.png"
    return np.asarray(Image.open(f)) > 0 if f.is_file() else None


class StereoMatcher:
    def __init__(self, stereo: OV9281Stereo, threads: int | None = None, mask: np.ndarray | None = None):
        import cv2

        if threads:
            cv2.setNumThreads(threads)
        self.cv2, self.stereo, self.cam, self.mask = cv2, stereo, stereo.depth(), mask
        self.nd = num_disparities(self.cam, stereo.baseline)
        block = 5
        self.sgbm = cv2.StereoSGBM_create(
            minDisparity=0,
            numDisparities=self.nd,
            blockSize=block,
            P1=8 * block * block,
            P2=32 * block * block,
            disp12MaxDiff=1,
            uniquenessRatio=10,
            speckleWindowSize=100,
            speckleRange=2,
            mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY,
        )

    def depth(self, left: np.ndarray, right: np.ndarray) -> np.ndarray:
        """Depth (m, along the optical axis) at the matching resolution; +inf where nothing matched."""
        w, h = self.cam.width, self.cam.height
        if left.shape != (h, w):
            left = self.cv2.resize(left, (w, h), interpolation=self.cv2.INTER_AREA)
            right = self.cv2.resize(right, (w, h), interpolation=self.cv2.INTER_AREA)
        disp = self.sgbm.compute(left, right).astype(np.float32) / 16.0  # fixed point, 4 fractional bits
        with np.errstate(divide="ignore"):
            # At the far end of the search range the matcher saturates: where it finds nothing better (low
            # texture, the far warehouse at the top of the image) it settles on the largest disparities, a false
            # surface just beyond MIN_DEPTH_M (in Gazebo: a band at 0.25-0.27 m). Only depths from TRUSTED_DEPTH_M
            # are kept (near-range sensors see closer).
            ok = (disp > 0.5) & (disp < self.cam.fx * self.stereo.baseline / TRUSTED_DEPTH_M)
            d = np.where(ok, self.cam.fx * self.stereo.baseline / np.where(ok, disp, 1.0), np.inf).astype(np.float32)
        d[:, : self.nd] = np.inf  # the left edge: the right camera does not see it
        if self.mask is not None and self.mask.shape == d.shape:
            d[self.mask] = np.inf  # the drone itself
        return d


def load_stereo(gz_dir: Path, model: str) -> OV9281Stereo:
    """The stereo camera of the drone whose Gazebo model this is (its profile: rowpilot.robots)."""
    from .robots import by_model

    v = by_model(model).vehicle(gz_dir)
    if not isinstance(v.rig.stereo, OV9281Stereo):
        raise SystemExit(f"{model} has a depth camera of its own: no stereo matching needed")
    return v.rig.stereo


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--model", default="rp_lacewing")
    ap.add_argument("--gz-dir", type=Path, default=Path(__file__).resolve().parent.parent / "build" / "gz")
    ap.add_argument("--world", default="warehouse")
    ap.add_argument("--slowdown", type=float, default=1.0, help="the onboard computer's speed (rowpilot.board)")
    ap.add_argument("--threads", type=int, default=0, help="OpenCV threads (default: OpenCV's choice)")
    a = ap.parse_args(argv)

    from gz.msgs10.clock_pb2 import Clock
    from gz.msgs10.image_pb2 import Image
    from gz.msgs10.image_pb2 import PixelFormatType as PF
    from gz.transport13 import Node

    stereo = load_stereo(a.gz_dir, a.model)
    mask = load_self_mask(a.gz_dir, a.model)
    print(f"[stereo_depth] self mask: {int(mask.sum()) if mask is not None else 'none'} pixels", flush=True)
    matcher = StereoMatcher(stereo, a.threads or None, mask)
    cond = threading.Condition()
    frames: dict[str, dict[float, np.ndarray]] = {"left": {}, "right": {}}
    clock = {"t": 0.0}

    def stamp(m) -> float:
        return m.header.stamp.sec + 1e-9 * m.header.stamp.nsec

    def on_image(side: str):
        def cb(m) -> None:
            img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width).copy()
            with cond:
                frames[side][stamp(m)] = img
                while len(frames[side]) > 4:
                    frames[side].pop(min(frames[side]))
                cond.notify()

        return cb

    def on_clock(m) -> None:
        with cond:
            clock["t"] = m.sim.sec + 1e-9 * m.sim.nsec
            cond.notify()

    node = Node()
    node.subscribe(Image, f"/{a.model}/{stereo.left_name}", on_image("left"))
    node.subscribe(Image, f"/{a.model}/{stereo.right_name}", on_image("right"))
    node.subscribe(Clock, f"/world/{a.world}/clock", on_clock)
    pub = node.advertise(f"/{a.model}/depth", Image)
    cam = matcher.cam
    print(
        f"[stereo_depth] /{a.model}/{{{stereo.left_name},{stereo.right_name}}} -> /{a.model}/depth "
        f"{cam.width}x{cam.height}, {matcher.nd} disparities (>= {MIN_DEPTH_M} m), slowdown {a.slowdown:g}",
        flush=True,
    )
    min_dt = 1.0 / cam.rate_hz
    last_t, n, busy_s, dropped = -math.inf, 0, 0.0, 0
    report = time.monotonic()

    def pairs() -> list[float]:
        """Stamps of the complete pairs due (at least min_dt after the last one), oldest first."""
        return sorted(t for t in frames["left"].keys() & frames["right"].keys() if t >= last_t + min_dt)

    while True:
        with cond:
            if not cond.wait_for(pairs, timeout=1.0):
                continue
            both = pairs()
            t = both[-1]
            dropped += len(both) - 1
            left, right = frames["left"].pop(t), frames["right"].pop(t)
            for side in frames.values():
                for k in [k for k in side if k <= t]:
                    side.pop(k)
            start = clock["t"]
        w0 = time.monotonic()
        depth = matcher.depth(left, right)
        work = time.monotonic() - w0
        busy_s += work
        if a.slowdown > 1.0:  # what it takes on the onboard computer, in simulation time
            done_at = start + work * a.slowdown
            with cond:
                cond.wait_for(lambda done_at=done_at: clock["t"] >= done_at, timeout=30.0)
        o = Image()
        o.header.stamp.sec, o.header.stamp.nsec = int(t), int((t - int(t)) * 1e9)
        o.width, o.height, o.step = cam.width, cam.height, cam.width * 4
        o.pixel_format_type = PF.R_FLOAT32
        o.data = depth.tobytes()
        pub.publish(o)
        last_t, n = t, n + 1
        if time.monotonic() - report > 5.0:
            report = time.monotonic()
            print(
                f"[stereo_depth] {n} depth images, {1000 * busy_s / n:.0f} ms each on this PC "
                f"(~{1000 * a.slowdown * busy_s / n:.0f} ms on the board), {dropped} frames skipped",
                flush=True,
            )


if __name__ == "__main__":
    raise SystemExit(main())
