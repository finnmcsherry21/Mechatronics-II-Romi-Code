"""Plots and animation for simulator results."""

import math
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.patches import Circle, Polygon


def _robot_outline(ax, x, y, theta, cfg, color="tab:orange", alpha=0.35, zorder=5):
    r = cfg["ROBOT"]["body_radius"]
    body = Circle((x, y), r, fill=False, ec=color, lw=1.0, alpha=alpha, zorder=zorder)
    ax.add_patch(body)
    c, s = math.cos(theta), math.sin(theta)
    nose = (x + c * r, y + s * r)
    ax.plot([x, nose[0]], [y, nose[1]], color=color, lw=1.0, alpha=alpha, zorder=zorder)
    return body


def _sensor_bar(cfg, x, y, theta):
    robot = cfg["ROBOT"]
    half = (robot["sensor_count"] - 1) / 2 * robot["sensor_pitch"]
    f = robot["sensor_forward"]
    c, s = math.cos(theta), math.sin(theta)
    return [(x + c * f - s * half, y + s * f + c * half), (x + c * f + s * half, y + s * f - c * half)]


def _zoom_limits(data, track, margin=0.15):
    x0, x1 = np.min(data["x"]) - margin, np.max(data["x"]) + margin
    y0, y1 = np.min(data["y"]) - margin, np.max(data["y"]) + margin
    return (max(0, x0), min(track.width, x1)), (max(0, y0), min(track.height, y1))


def plot_path(result, ax=None, zoom=False, title=None, footprint_every_s=1.0):
    data, track, cfg = result["data"], result["track"], result["config"]
    if ax is None:
        _, ax = plt.subplots(figsize=(14, 6))
    track.draw(ax)
    points = np.column_stack([data["x"], data["y"]])
    segments = np.stack([points[:-1], points[1:]], axis=1)
    lc = LineCollection(segments, cmap="viridis", linewidth=2.2, zorder=6)
    lc.set_array(data["t"][:-1])
    ax.add_collection(lc)
    cbar = plt.colorbar(lc, ax=ax, pad=0.01, fraction=0.03)
    cbar.set_label("time (s)")
    ax.plot(data["bar_x"], data["bar_y"], color="tab:cyan", lw=0.8, alpha=0.8, zorder=6,
            label="sensor bar centre")
    _draw_cup(ax, result)

    step = max(1, int(round(footprint_every_s / cfg["SIM"]["record_period_s"])))
    for i in range(0, len(data["t"]), step):
        _robot_outline(ax, data["x"][i], data["y"][i], data["theta"][i], cfg)
    _robot_outline(ax, data["x"][-1], data["y"][-1], data["theta"][-1], cfg,
                   color="tab:red", alpha=0.9)
    bar = _sensor_bar(cfg, data["x"][-1], data["y"][-1], data["theta"][-1])
    ax.plot(*zip(*bar), color="tab:red", lw=2, zorder=7)

    switching = data["lane_switch_active"] > 0
    if np.any(switching):
        ax.plot(data["x"][switching], data["y"][switching], ".", ms=2, color="tab:pink",
                zorder=7, label="lane switch active")
    for t, source, text in result["events"]:
        if source == "sim" and text.startswith("COLLISION"):
            i = min(np.searchsorted(data["t"], t), len(data["t"]) - 1)
            ax.plot(data["x"][i], data["y"][i], "X", color="red", ms=12, zorder=8, label="collision")
    if zoom:
        xlim, ylim = _zoom_limits(data, track)
        ax.set_xlim(*xlim)
        ax.set_ylim(*ylim)
    s = result["summary"]
    ax.set_title(title or "{} | {} | {:.1f} s, {:.2f} m".format(
        s["mission"], s["outcome"], s.get("sim_time_s", 0), s.get("distance_m", 0)), fontsize=10)
    ax.legend(loc="upper right", fontsize=7)
    return ax


def plot_signals(result, fig=None):
    data = result["data"]
    t = data["t"]
    if fig is None:
        fig = plt.figure(figsize=(12, 10))
    axes = fig.subplots(5, 1, sharex=True)

    ax = axes[0]
    ax.plot(t, data["setpoint_left"], "--", color="tab:blue", lw=1, label="left setpoint")
    ax.plot(t, data["meas_left"], color="tab:blue", lw=1, label="left encoder")
    ax.plot(t, data["setpoint_right"], "--", color="tab:orange", lw=1, label="right setpoint")
    ax.plot(t, data["meas_right"], color="tab:orange", lw=1, label="right encoder")
    ax.set_ylabel("wheel (rad/s)")
    ax.legend(fontsize=7, ncol=4, loc="lower right")

    ax = axes[1]
    ax.plot(t, data["volt_left"], color="tab:blue", lw=1, label="left")
    ax.plot(t, data["volt_right"], color="tab:orange", lw=1, label="right")
    ax.axhline(7.2, color="gray", lw=0.6, ls=":")
    ax.axhline(-7.2, color="gray", lw=0.6, ls=":")
    ax.set_ylabel("motor (V)")
    ax.legend(fontsize=7, loc="lower right")

    ax = axes[2]
    ax.plot(t, data["line_error"], color="tab:green", lw=1, label="line_error (index)")
    ax.set_ylabel("line error")
    ax2 = ax.twinx()
    ax2.plot(t, data["cross_track"] * 1000, color="tab:gray", lw=0.8, label="true distance to tape (mm)")
    ax2.set_ylabel("to tape (mm)", color="tab:gray")
    ax2.set_ylim(0, max(25, float(np.nanmax(data["cross_track"]) * 1000) * 1.05 if len(t) else 25))
    _shade(ax, t, data["lane_switch_active"] > 0, "tab:pink", "lane switch")
    ax.legend(fontsize=7, loc="upper left")

    ax = axes[3]
    ax.plot(t, np.degrees(np.unwrap(data["theta"])), color="black", lw=1, label="true heading (CCW)")
    ax.plot(t, -np.degrees(np.unwrap(data["imu_heading"])), color="tab:purple", lw=1, ls="--",
            label="IMU heading (sign flipped)")
    ax.set_ylabel("heading (deg)")
    ax.legend(fontsize=7, loc="lower left")

    ax = axes[4]
    sensors = np.array([data["sensor_{}".format(i + 1)] for i in range(13)])
    ax.imshow(sensors, aspect="auto", cmap="gray_r", vmin=0, vmax=1, origin="lower",
              extent=(t[0], t[-1], 0.5, 13.5), interpolation="nearest")
    ax.set_ylabel("sensor #\n(black = tape)")
    ax.set_xlabel("time (s)")
    ax.set_yticks([1, 7, 13])

    states = data["mission_state"]
    changes = [i for i in range(1, len(states)) if states[i] != states[i - 1]]
    if not changes or t[changes[0]] > 0.3:
        changes = [0] + changes
    for i in changes:
        for a in axes:
            a.axvline(t[i], color="gray", lw=0.5, ls=":")
        axes[0].annotate(states[i], (t[i], 1.02), xycoords=("data", "axes fraction"),
                         fontsize=7, rotation=0, color="dimgray")
    fig.tight_layout()
    return fig


def _shade(ax, t, mask, color, label):
    if not np.any(mask):
        return
    edges = np.diff(np.concatenate([[0], mask.astype(int), [0]]))
    starts, stops = np.where(edges == 1)[0], np.where(edges == -1)[0]
    for k, (a, b) in enumerate(zip(starts, stops)):
        ax.axvspan(t[a], t[min(b, len(t) - 1)], color=color, alpha=0.2, lw=0,
                   label=label if k == 0 else None)


def plot_overlay(results, labels, ax=None, zoom=True, title="Parameter sweep"):
    """Several runs' paths on one track (used by sweep.py)."""
    if ax is None:
        _, ax = plt.subplots(figsize=(14, 6))
    results[0]["track"].draw(ax)
    colors = plt.cm.tab10(np.linspace(0, 1, max(10, len(results))))
    xs, ys = [], []
    for k, (result, label) in enumerate(zip(results, labels)):
        d = result["data"]
        ax.plot(d["x"], d["y"], lw=1.4, color=colors[k % len(colors)], label=label, zorder=6)
        ax.plot(d["x"][-1], d["y"][-1], "o", color=colors[k % len(colors)], ms=4, zorder=7)
        xs += [d["x"].min(), d["x"].max()]
        ys += [d["y"].min(), d["y"].max()]
    if zoom:
        ax.set_xlim(max(0, min(xs) - 0.15), min(results[0]["track"].width, max(xs) + 0.15))
        ax.set_ylim(max(0, min(ys) - 0.15), min(results[0]["track"].height, max(ys) + 0.15))
    ax.set_title(title, fontsize=10)
    ax.legend(fontsize=7, loc="upper right")
    return ax


def _draw_cup(ax, result):
    data, cfg = result["data"], result["config"]
    cup = cfg.get("CUP", {})
    if not cup.get("enabled") or "cup_x" not in data:
        return
    ax.add_patch(Circle((cup["target_x"], cup["target_y"]), cup["target_radius"], fill=False,
                        ec="tab:green", lw=1.2, ls=":", zorder=4))
    moved = np.hypot(data["cup_x"] - data["cup_x"][0], data["cup_y"] - data["cup_y"][0]) > 1e-4
    if np.any(moved):
        ax.plot(data["cup_x"], data["cup_y"], color="tab:brown", lw=1, zorder=6)
    ax.add_patch(Circle((data["cup_x"][-1], data["cup_y"][-1]), cup["radius"], fc="tab:brown",
                        ec="black", alpha=0.7, zorder=7, label="cup"))


def video_writer(path_without_suffix, fps):
    """MP4 if ffmpeg is installed, otherwise an animated GIF. Returns (path, writer)."""
    from matplotlib.animation import FFMpegWriter, PillowWriter
    # GIF frame times are whole centiseconds, so keep 1000/fps a multiple of
    # 10 ms (10, 20, 25, 50 fps) or playback will not be real time.
    if FFMpegWriter.isAvailable():
        return Path(str(path_without_suffix) + ".mp4"), FFMpegWriter(fps=fps, bitrate=2500)
    return Path(str(path_without_suffix) + ".gif"), PillowWriter(fps=fps)


def animate(result, speed=1.0, zoom=False, save_path=None, fps=25, writer=None,
            figsize=(14, 6), dpi=100, progress=False):
    """Play the run back. speed=1 is real time, 2 is twice as fast."""
    from matplotlib.animation import FuncAnimation, PillowWriter

    data, track, cfg = result["data"], result["track"], result["config"]
    fig, ax = plt.subplots(figsize=figsize, dpi=dpi)
    track.draw(ax, step=2)
    cup_cfg = cfg.get("CUP", {})
    cup = None
    if cup_cfg.get("enabled") and "cup_x" in data:
        ax.add_patch(Circle((cup_cfg["target_x"], cup_cfg["target_y"]), cup_cfg["target_radius"],
                            fill=False, ec="tab:green", lw=1.2, ls=":", zorder=4))
        cup = Circle((data["cup_x"][0], data["cup_y"][0]), cup_cfg["radius"], fc="tab:brown",
                     ec="black", alpha=0.8, zorder=7)
        ax.add_patch(cup)
    if zoom:
        xlim, ylim = _zoom_limits(data, track)
        ax.set_xlim(*xlim)
        ax.set_ylim(*ylim)
    trail, = ax.plot([], [], color="tab:orange", lw=1.6, zorder=6)
    body = Circle((data["x"][0], data["y"][0]), cfg["ROBOT"]["body_radius"], fc="tab:orange",
                  ec="black", alpha=0.45, zorder=7)
    ax.add_patch(body)
    nose, = ax.plot([], [], color="black", lw=1.5, zorder=8)
    bar, = ax.plot([], [], color="tab:red", lw=3, zorder=8)
    cone = Polygon([[0, 0]] * 3, closed=True, fc="tab:cyan", alpha=0.15, ec=None, zorder=5)
    ax.add_patch(cone)
    label = ax.text(0.0, 1.02, "", transform=ax.transAxes, va="bottom", fontsize=9, zorder=9)
    fig.subplots_adjust(left=0.06, right=0.99, bottom=0.11, top=0.86)

    period = cfg["SIM"]["record_period_s"]
    stride = max(1, int(round(speed / (fps * period))))
    frames = range(0, len(data["t"]), stride)
    r = cfg["ROBOT"]["body_radius"]
    half_angle = math.radians(cfg["ROBOT"]["ultrasonic_half_angle_deg"])

    def update(i):
        x, y, th = data["x"][i], data["y"][i], data["theta"][i]
        trail.set_data(data["x"][:i + 1], data["y"][:i + 1])
        body.center = (x, y)
        nose.set_data([x, x + r * math.cos(th)], [y, y + r * math.sin(th)])
        bar.set_data(*zip(*_sensor_bar(cfg, x, y, th)))
        u = data["ultrasonic"][i]
        f = cfg["ROBOT"]["ultrasonic_forward"]
        ox, oy = x + f * math.cos(th), y + f * math.sin(th)
        reach = u if np.isfinite(u) else 0.3
        cone.set_xy([(ox, oy),
                     (ox + reach * math.cos(th - half_angle), oy + reach * math.sin(th - half_angle)),
                     (ox + reach * math.cos(th + half_angle), oy + reach * math.sin(th + half_angle))])
        label.set_text("t = {:5.2f} s   v = {:4.2f} m/s   ultrasonic = {}\n{}".format(
            data["t"][i], data["v"][i], "{:.0f} mm".format(u * 1000) if np.isfinite(u) else "no echo",
            data["mission_state"][i]))
        if cup is not None:
            cup.center = (data["cup_x"][i], data["cup_y"][i])
        return trail, body, nose, bar, cone, label

    anim = FuncAnimation(fig, update, frames=frames, interval=1000 / fps, blit=False, repeat=False)
    if save_path:
        callback = None
        if progress:
            def callback(done, total):
                if done % 150 == 0 or done == total - 1:
                    print("  video frame {}/{}".format(done + 1, total))
        anim.save(save_path, writer=writer or PillowWriter(fps=fps), progress_callback=callback)
    return fig, anim
