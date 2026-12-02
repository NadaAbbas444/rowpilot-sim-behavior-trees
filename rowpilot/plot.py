"""Top-down plot of a run: racks, the planned path, the true flight path, and what visual odometry thought."""

from __future__ import annotations

from .layout import WarehouseLayout
from .runner import RunResult


def plot_run(result: RunResult, layout: WarehouseLayout, path: str, robot: str = "drone") -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle

    x_span = layout.far_x + layout.cross_aisle + 3.0  # sized to the warehouse, so the equal-aspect plot fills it
    y_span = (layout.n_lanes + 1) * layout.pitch
    fig, ax = plt.subplots(figsize=(min(16.0, 4.0 + 0.42 * x_span), 1.6 + 0.42 * y_span))
    for c in layout.rack_centers_y():
        ax.add_patch(
            Rectangle(
                (0, c - layout.rack_depth / 2), layout.row_length, layout.rack_depth, color="#a0784b", alpha=0.85, lw=0
            )
        )
    if robot == "agv":
        from .agv import planned_route as agv_route

        for y in (layout.lane_center_y(i) for i in range(layout.n_lanes)):
            ax.plot([0, layout.row_length], [y, y], color="#e0b000", lw=0.8, zorder=0)  # the AGV's guide lines
        route = agv_route(layout)
    else:
        route = layout.planned_route()
    px, py = zip(*route, strict=True)
    ax.plot(px, py, color="#2ca02c", lw=3.2, alpha=0.35, solid_joinstyle="round", label="planned path", zorder=1)
    xs, ys = [t["x"] for t in result.trace], [t["y"] for t in result.trace]
    ax.plot(
        [t["est_x"] for t in result.trace],
        [t["est_y"] for t in result.trace],
        color="#e08a1e",
        lw=1,
        ls="--",
        label="estimate (line + wheels)" if robot == "agv" else "visual odometry estimate",
    )
    ax.plot(xs, ys, color="#1f5fa8", lw=1.4, label="true path")
    hx, hy = layout.home
    ax.plot(hx, hy, marker="s", color="k", ms=6, label="home")
    ax.plot(xs[-1], ys[-1], marker="v", color="#c0392b", ms=8, label="end")
    ax.set_aspect("equal")
    if layout.closed_end:
        y0, y1 = layout.rack_centers_y()[0], layout.rack_centers_y()[-1]
        ax.plot([layout.far_x] * 2, [y0 - 0.5, y1 + 0.5], color="#555", lw=3, label="end wall")
    ax.set_xlim(hx - 1, layout.far_x + (0.6 if layout.closed_end else -1.0))
    ax.set_xlabel("along the racks (m)")
    ax.set_ylabel("across (m)")
    ax.set_title(
        f"{result.outcome} · {len(result.lanes_completed)}/{layout.n_lanes} lanes · "
        f"{result.duration_s:.0f} s · battery left {result.battery_end_pct:.0f}% · "
        f"worst distance from lane centre {result.max_lane_error_m:.2f} m",
        fontsize=10,
    )
    ax.legend(loc="center left", bbox_to_anchor=(1.01, 0.5), frameon=False, fontsize=9)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


FLEET_COLOURS = ("#1f5fa8", "#c0392b", "#8e44ad", "#d68910", "#17a589", "#7f8c8d")


def plot_fleet(result, layout: WarehouseLayout, path: str) -> None:
    """Top-down plot of a fleet's run (rowpilot.fleet): every drone's true path in its own colour."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle

    x_span = layout.far_x + layout.cross_aisle + 3.0
    y_span = (layout.n_lanes + 1) * layout.pitch
    fig, ax = plt.subplots(figsize=(min(16.0, 4.0 + 0.42 * x_span), 1.6 + 0.42 * y_span))
    for c in layout.rack_centers_y():
        ax.add_patch(
            Rectangle(
                (0, c - layout.rack_depth / 2), layout.row_length, layout.rack_depth, color="#a0784b", alpha=0.85, lw=0
            )
        )
    for k, m in enumerate(result.members):
        col = FLEET_COLOURS[k % len(FLEET_COLOURS)]
        xs, ys = [t["x"] for t in m.trace], [t["y"] for t in m.trace]
        lanes = ", ".join(str(i + 1) for i in m.lanes_completed) or "none"
        ax.plot(xs, ys, color=col, lw=1.4, label=f"drone {k}: lanes {lanes} · {m.outcome}")
        ax.plot(xs[0], ys[0], marker="s", color=col, ms=6)
    ax.set_aspect("equal")
    if layout.closed_end:
        y0, y1 = layout.rack_centers_y()[0], layout.rack_centers_y()[-1]
        ax.plot([layout.far_x] * 2, [y0 - 0.5, y1 + 0.5], color="#555", lw=3)
    ax.set_xlabel("along the racks (m)")
    ax.set_ylabel("across (m)")
    sep = result.min_separation_m
    ax.set_title(
        f"{len(result.members)} drones · {result.outcome} · {result.duration_s:.0f} s · "
        f"closest two came {sep:.2f} m (centres) · collisions {result.collisions}",
        fontsize=10,
    )
    ax.legend(loc="center left", bbox_to_anchor=(1.01, 0.5), frameon=False, fontsize=9)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)
