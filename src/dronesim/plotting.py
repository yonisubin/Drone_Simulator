"""Plot a flight from a telemetry CSV (see telemetry.py) as a grid of small multiples.

Encoding, consistent across panels:
- colour = the entity (x / y, roll / pitch, motor 1-4, wind axis), fixed slot order;
- line style = the source: solid = truth, dashed = FC estimate, dotted = setpoint/hold;
- one quantity (one unit) per panel - no dual axes;
- mission steps are hairline verticals labelled along the top panel.
Truth is relative to the world origin; estimate and hold are relative to home (the take-off
point, which is the origin in the sim's default scenarios).
"""

from __future__ import annotations

from pathlib import Path

import numpy as np

from dronesim.telemetry import load_telemetry

# Reference palette (validated light-mode categorical slots 1-4) and chart chrome.
SERIES = ["#2a78d6", "#eb6834", "#1baf7a", "#eda100"]
SURFACE = "#fcfcfb"
INK = "#0b0b0b"
INK_SECONDARY = "#52514e"
INK_MUTED = "#898781"
GRID = "#e1e0d9"
BASELINE = "#c3c2b7"
SETPOINT = INK_SECONDARY

TRUTH, ESTIMATE, HOLD = "-", (0, (4, 2)), (0, (1, 1.5))


def step_boundaries(data) -> list[tuple[float, str]]:
    """(time, step name) wherever the step label changes."""
    steps, t = data["step"], data["t"]
    out = []
    for i in range(len(steps)):
        if steps[i] and (i == 0 or steps[i] != steps[i - 1]):
            out.append((float(t[i]), str(steps[i])))
    return out


def _style(ax, title: str, unit: str) -> None:
    ax.set_facecolor(SURFACE)
    ax.set_title(title, loc="left", fontsize=10, color=INK, pad=6)
    ax.set_ylabel(unit, fontsize=8, color=INK_MUTED)
    ax.grid(True, color=GRID, linewidth=0.6)
    ax.tick_params(colors=INK_MUTED, labelsize=8, length=0)
    for side in ("top", "right", "left"):
        ax.spines[side].set_visible(False)
    ax.spines["bottom"].set_color(BASELINE)


def _legend(ax) -> None:
    # Above the plot area, right-aligned beside the title: never covers data.
    leg = ax.legend(fontsize=7, frameon=False, loc="lower right", bbox_to_anchor=(1.0, 1.0),
                    ncol=4, handlelength=2.6, borderaxespad=0.2)
    for text in leg.get_texts():
        text.set_color(INK_SECONDARY)


def plot_flight(csv_path: str | Path, out_path: str | Path | None = None, show: bool = False) -> Path | None:
    import matplotlib

    if not show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    d = load_telemetry(csv_path)
    t = d["t"]
    has_fc = not np.all(np.isnan(d["est_z"]))
    boundaries = step_boundaries(d)

    fig = plt.figure(figsize=(14, 14), facecolor=SURFACE)
    grid = fig.add_gridspec(5, 2, height_ratios=[0.35, 1, 1, 1, 1])
    fig.suptitle(f"Flight: {Path(csv_path).stem}", x=0.01, ha="left", fontsize=13, color=INK)
    ax_steps = fig.add_subplot(grid[0, :])
    ax_alt, ax_path = fig.add_subplot(grid[1, 0]), fig.add_subplot(grid[1, 1])
    ax_xy, ax_rp = fig.add_subplot(grid[2, 0], sharex=ax_alt), fig.add_subplot(grid[2, 1], sharex=ax_alt)
    ax_yaw, ax_motor = fig.add_subplot(grid[3, 0], sharex=ax_alt), fig.add_subplot(grid[3, 1], sharex=ax_alt)
    ax_wind, ax_err = fig.add_subplot(grid[4, 0], sharex=ax_alt), fig.add_subplot(grid[4, 1], sharex=ax_alt)

    # Altitude
    ax_alt.plot(t, d["z"], TRUTH, color=SERIES[0], lw=1.6, label="height (truth)")
    if has_fc:
        ax_alt.plot(t, d["est_z"], linestyle=ESTIMATE, color=SERIES[0], lw=1.2, label="estimate")
        ax_alt.plot(t, d["hold_z"], linestyle=HOLD, color=SETPOINT, lw=1.4, label="setpoint")
    _style(ax_alt, "Height above ground", "m")
    _legend(ax_alt)

    # Top-down path (equal aspect so circles look like circles)
    ax_path.plot(d["x"], d["y"], TRUTH, color=SERIES[0], lw=1.6, label="path (truth)")
    if has_fc:
        ax_path.plot(d["hold_x"], d["hold_y"], linestyle=HOLD, color=SETPOINT, lw=1.4, label="setpoint")
    ax_path.plot(d["x"][0], d["y"][0], "o", ms=8, color=SERIES[0], mec=SURFACE, mew=2, label="start")
    ax_path.set_aspect("equal", adjustable="datalim")
    _style(ax_path, "Path seen from above (x east, y north)", "y, m")
    ax_path.set_xlabel("x, m", fontsize=8, color=INK_MUTED)
    _legend(ax_path)

    # Horizontal position vs time
    for i, axis in enumerate("xy"):
        ax_xy.plot(t, d[axis], TRUTH, color=SERIES[i], lw=1.6, label=f"{axis} (truth)")
        if has_fc:
            ax_xy.plot(t, d[f"hold_{axis}"], linestyle=HOLD, color=SERIES[i], lw=1.4, label=f"{axis} setpoint")
    _style(ax_xy, "Horizontal position", "m")
    _legend(ax_xy)

    # Roll & pitch (same unit, same panel); yaw separately (it wraps at +/-180)
    for i, name in enumerate(("roll", "pitch")):
        ax_rp.plot(t, d[name], TRUTH, color=SERIES[i], lw=1.4, label=f"{name} (truth)")
        if has_fc:
            ax_rp.plot(t, d[f"est_{name}"], linestyle=ESTIMATE, color=SERIES[i], lw=1.0, label=f"{name} estimate")
    _style(ax_rp, "Tilt", "deg  (+pitch nose down, +roll right side down)")
    _legend(ax_rp)

    def unwrap(deg):
        return np.degrees(np.unwrap(np.radians(deg)))

    ax_yaw.plot(t, unwrap(d["yaw"]), TRUTH, color=SERIES[0], lw=1.4, label="yaw (truth)")
    if has_fc:
        ax_yaw.plot(t, unwrap(d["est_yaw"]), linestyle=ESTIMATE, color=SERIES[0], lw=1.0, label="estimate")
        ax_yaw.plot(t, unwrap(d["hold_yaw"]), linestyle=HOLD, color=SETPOINT, lw=1.4, label="setpoint")
    _style(ax_yaw, "Heading, unwrapped (0 = east, 90 = north)", "deg")
    _legend(ax_yaw)

    # Motor commands
    for i in range(4):
        ax_motor.plot(t, d[f"cmd{i + 1}"] * 100, TRUTH, color=SERIES[i], lw=1.0, label=f"M{i + 1}")
    _style(ax_motor, "Motor commands", "% of full")
    ax_motor.set_ylim(-2, 102)
    _legend(ax_motor)

    # Wind
    for i, (axis, name) in enumerate((("wind_x", "east"), ("wind_y", "north"), ("wind_z", "up"))):
        ax_wind.plot(t, d[axis], TRUTH, color=SERIES[i], lw=1.0, label=name)
    _style(ax_wind, "Wind at the drone", "m/s")
    _legend(ax_wind)

    # Estimation error (metres only; attitude errors are visible in the tilt/heading panels)
    if has_fc:
        horizontal = np.hypot(d["x"] - d["est_x"], d["y"] - d["est_y"])
        vertical = np.abs(d["z"] - d["est_z"])
        ax_err.plot(t, horizontal, TRUTH, color=SERIES[0], lw=1.2, label="horizontal")
        ax_err.plot(t, vertical, TRUTH, color=SERIES[1], lw=1.2, label="height")
        _legend(ax_err)
    else:
        ax_err.text(0.5, 0.5, "no flight-controller data in this log", ha="center", va="center",
                    transform=ax_err.transAxes, color=INK_MUTED, fontsize=9)
    _style(ax_err, "Estimate error (truth - FC estimate)", "m")

    # Mission timeline strip: one segment per step, labels staggered on two rows.
    ax_steps.set_facecolor(SURFACE)
    ax_steps.set_xlim(t[0], t[-1])
    ax_steps.set_ylim(0, 2)
    ax_steps.axis("off")
    ends = [when for when, _ in boundaries[1:]] + [float(t[-1])]
    for k, ((start, name), end) in enumerate(zip(boundaries, ends)):
        row = 1.25 if k % 2 == 0 else 0.35
        ax_steps.plot([start, end], [row - 0.15, row - 0.15], color=BASELINE, lw=3, solid_capstyle="butt")
        ax_steps.text(start, row, f"{k + 1}. {name}", fontsize=7.5, color=INK_SECONDARY, va="bottom")
    ax_steps.set_title("Mission steps" if boundaries else "", loc="left", fontsize=10, color=INK)
    for ax in (ax_alt, ax_xy, ax_rp, ax_yaw, ax_motor, ax_wind, ax_err):
        for when, _ in boundaries[1:]:
            ax.axvline(when, color=GRID, lw=0.8, zorder=0)
    for ax in (ax_err, ax_wind):
        ax.set_xlabel("time, s", fontsize=8, color=INK_MUTED)

    crashed = np.nonzero(d["crashed"] > 0)[0]
    if len(crashed):
        ax_alt.annotate("crash", (t[crashed[0]], d["z"][crashed[0]]), xytext=(10, 20),
                        textcoords="offset points", fontsize=8, color=INK,
                        arrowprops=dict(arrowstyle="-", color=INK_SECONDARY, lw=0.8))

    fig.tight_layout(rect=(0, 0, 1, 0.97), h_pad=3.0)
    saved = None
    if out_path is not None:
        saved = Path(out_path)
        fig.savefig(saved, dpi=110, facecolor=SURFACE)
    if show:
        plt.show()
    plt.close(fig)
    return saved
