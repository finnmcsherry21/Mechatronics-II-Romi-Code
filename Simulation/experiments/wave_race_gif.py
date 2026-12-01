"""Just for fun: 8 Romis with different settings race through the wave at once.

    python Simulation/experiments/wave_race_gif.py

Each Romi runs your FinalTrack wave state (state 18) with its own center
offsets, switch headings, speed and line gain, starting together at CP #5.
Towers fall over when hit. Writes Simulation/output/wave_race.gif.
Nothing in "Python Source Code Files" is changed.
"""

import math
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

SIM_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SIM_DIR))
sys.path.insert(0, str(SIM_DIR / "experiments"))

OUTPUT = SIM_DIR / "output" / "wave_race.gif"

RACERS = [
    ("Tuned", "#1f77b4", dict(left=4.0, right=8.0, return_center=6.0, up=215, down=145, speed=5.0, kp_line=1.0)),
    ("Dead centre", "#d62728", dict(left=6.0, right=6.0, return_center=6.0, up=215, down=145, speed=5.0, kp_line=1.0)),
    ("Speed demon", "#ff7f0e", dict(left=4.0, right=8.0, return_center=6.0, up=215, down=145, speed=9.0, kp_line=2.56)),
    ("Twitchy", "#9467bd", dict(left=4.0, right=8.0, return_center=6.0, up=215, down=145, speed=5.0, kp_line=4.0)),
    ("Wide swinger", "#2ca02c", dict(left=2.5, right=9.5, return_center=6.0, up=215, down=145, speed=5.0, kp_line=1.0)),
    ("Timid", "#8c564b", dict(left=5.0, right=7.0, return_center=6.0, up=215, down=145, speed=4.0, kp_line=1.0)),
    ("Late switcher", "#e377c2", dict(left=4.0, right=8.0, return_center=6.0, up=235, down=125, speed=5.0, kp_line=1.0)),
    ("Lazy", "#17becf", dict(left=4.0, right=8.0, return_center=6.0, up=215, down=145, speed=6.5, kp_line=0.4)),
]

X_RANGE = (0.12, 1.22)
Y_RANGE = (-0.02, 0.36)
FPS = 20
MAX_SECONDS = 9.0


def simulate(job):
    index, params = job
    import importlib.machinery as machinery
    import sim_config
    import simulator
    import wave_center_offset as wave
    source = (simulator.SOURCE_DIR / "NEWfinaltrack.py").read_text(encoding="utf-8")
    # Your file already has the wave state; swap in this racer's numbers.
    start = source.index("            elif self.state == 18:\n")
    end = source.index("            elif self.state == 27:\n")
    source = source[:start] + wave.WAVE_STATE.format(**params) + source[end:]
    source = source.replace("        self.state = 0\n", "        self.state = 18\n", 1)   # start on the wave
    real = machinery.SourceFileLoader.get_data
    machinery.SourceFileLoader.get_data = lambda loader, path: source.encode("utf-8") \
        if path.endswith("NEWfinaltrack.py") else real(loader, path)
    try:
        config = sim_config.build(SEED=index + 1, SIM={"include_user_task": False, "record_period_s": 0.01})
        sim = simulator.Simulation("final_track", config=config, start="CP5", echo=False)
    finally:
        machinery.SourceFileLoader.get_data = real
    sim.board.imu_boot_theta = 0.0     # IMU heading 0 = facing right, as at CP #0
    sim.run(MAX_SECONDS)
    data = sim.arrays()
    hit = None
    if sim.physics.blocked_by == "peg":
        from track import PEG_CENTERS_MM
        x, y = sim.physics.x, sim.physics.y
        tower = min(PEG_CENTERS_MM, key=lambda p: math.hypot(x - p[0] / 1000, y - p[1] / 1000))
        hit = (data["t"][-1], (tower[0] / 1000, tower[1] / 1000), math.atan2(tower[1] / 1000 - y, tower[0] / 1000 - x))
    return {"t": list(data["t"]), "x": list(data["x"]), "y": list(data["y"]), "theta": list(data["theta"]),
            "state": list(data["final_track_state"]), "hit": hit, "outcome": sim.stop_reason}


# ---------------------------------------------------------------------------- drawing helpers
def cylinder(cx, cy, radius, height, tilt=0.0, tilt_dir=0.0, sides=20):
    """Faces of a cylinder standing at (cx, cy), optionally tipped over by *tilt* rad toward *tilt_dir*."""
    import numpy as np
    angles = np.linspace(0, 2 * math.pi, sides, endpoint=False)
    ring = np.stack([radius * np.cos(angles), radius * np.sin(angles)], axis=1)

    def place(points_xy, z):
        pts = np.column_stack([points_xy, np.full(len(points_xy), z)])
        if tilt:
            # rotate about the horizontal axis through the base edge, perpendicular to tilt_dir
            d = np.array([math.cos(tilt_dir), math.sin(tilt_dir), 0.0])
            pivot = d * radius
            axis = np.array([-d[1], d[0], 0.0])
            p = pts - pivot
            c, s = math.cos(tilt), math.sin(tilt)
            p = p * c + np.cross(axis, p) * s + np.outer(p @ axis, axis) * (1 - c)
            pts = p + pivot
        return pts + np.array([cx, cy, 0.0])

    bottom = place(ring, 0.0)
    top = place(ring, height)
    faces = [top]
    for i in range(sides):
        j = (i + 1) % sides
        faces.append([bottom[i], bottom[j], top[j], top[i]])
    return faces


def shade(color, amount):
    from matplotlib.colors import to_rgb
    r, g, b = to_rgb(color)
    return (min(1, r * amount), min(1, g * amount), min(1, b * amount))


def render(runs):
    import numpy as np
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    from track import get_track, PEG_CENTERS_MM

    track = get_track()
    fig = plt.figure(figsize=(9.6, 5.4), dpi=90)
    ax = fig.add_axes([0.0, 0.0, 0.78, 1.0], projection="3d")
    ax.set_proj_type("ortho")
    ax.view_init(elev=32, azim=-62)
    ax.set_box_aspect((X_RANGE[1] - X_RANGE[0], Y_RANGE[1] - Y_RANGE[0], 0.16))
    ax.set_xlim(*X_RANGE)
    ax.set_ylim(*Y_RANGE)
    ax.set_zlim(0, 0.16)
    ax.set_axis_off()
    ax.computed_zorder = False          # draw order is set by hand, back to front
    fig.patch.set_facecolor("#dfe6ee")
    ax.set_facecolor("#dfe6ee")
    elev, azim = math.radians(32), math.radians(-62)
    toward_viewer = np.array([math.cos(elev) * math.cos(azim), math.cos(elev) * math.sin(azim), math.sin(elev)])

    def depth(x, y, z=0.0):
        return 3.0 + float(np.dot((x, y, z), toward_viewer))

    # the mat
    x0, x1 = X_RANGE
    y0, y1 = Y_RANGE
    ax.add_collection3d(Poly3DCollection([[(x0, y0, 0), (x1, y0, 0), (x1, y1, 0), (x0, y1, 0)]],
                                         facecolor="#fbfbf7", edgecolor="#b9c0c8", zorder=0))
    for points in track.tape_paths.values():
        inside = (points[:, 0] >= x0) & (points[:, 0] <= x1) & (points[:, 1] >= y0) & (points[:, 1] <= y1)
        if inside.sum() > 1:
            pts = points[inside]
            ax.plot(pts[:, 0], pts[:, 1], np.full(len(pts), 0.0005), color="black", lw=4.5,
                    solid_capstyle="round", zorder=1)
    for px, py in PEG_CENTERS_MM:       # the dotted ring under each tower
        ring = np.linspace(0, 2 * math.pi, 16, endpoint=False)
        ax.scatter(px / 1000 + 0.025 * np.cos(ring), py / 1000 + 0.025 * np.sin(ring), 0.0005,
                   s=3, color="black", zorder=1)
    for name in ("CP5", "CP6"):
        cx, cy = track.checkpoints[name]
        ax.text(cx, cy - 0.045, 0.0, name, color="#3a6ea5", fontsize=9, ha="center", zorder=1)

    period = 0.01
    total = max(len(r["t"]) for r in runs) * period
    frames = int(min(total, MAX_SECONDS) * FPS)
    dynamic = []
    trail_lines = [ax.plot([], [], [], color=color, lw=1.4, alpha=0.8, zorder=2)[0] for _, color, _ in RACERS]
    # A Romi that reaches CP #6 parks there.
    finish_index = []
    for run in runs:
        done = [i for i, x in enumerate(run["x"]) if x <= 0.2]
        finish_index.append(done[0] if done else None)

    status = []
    for k, (name, color, p) in enumerate(RACERS):
        fig.text(0.79, 0.93 - k * 0.105, name, color=color, fontsize=11, fontweight="bold")
        fig.text(0.79, 0.905 - k * 0.105, "speed {:g}  kp {:g}  center {:g}/{:g}".format(
            p["speed"], p["kp_line"], p["left"], p["right"]), color="#333333", fontsize=7.5)
        status.append(fig.text(0.79, 0.88 - k * 0.105, "", color="#333333", fontsize=8, style="italic"))
    title = fig.text(0.02, 0.94, "Romi Wave Race", fontsize=16, fontweight="bold", color="#24303c")
    clock = fig.text(0.02, 0.89, "", fontsize=10, color="#24303c")

    def update(frame):
        for artist in dynamic:
            artist.remove()
        dynamic.clear()
        t = frame / FPS
        # towers (fall when knocked)
        fallen = {}
        for run in runs:
            if run["hit"] and t >= run["hit"][0]:
                when, center, direction = run["hit"]
                fallen.setdefault(center, (when, direction))
        for px, py in PEG_CENTERS_MM:
            center = (px / 1000.0, py / 1000.0)
            tilt, direction = 0.0, 0.0
            if center in fallen:
                when, direction = fallen[center]
                tilt = min(math.pi / 2, (t - when) / 0.45 * math.pi / 2)
            faces = cylinder(center[0], center[1], 0.0275, 0.13, tilt, direction)
            colors = ["#f2f2f2"] + [shade("#e8590c", 0.8 + 0.25 * math.cos(i / 20 * 2 * math.pi - 1.0))
                                    for i in range(len(faces) - 1)]
            col = Poly3DCollection(faces, facecolors=colors, edgecolor="none",
                                   zorder=depth(center[0], center[1], 0.06))
            ax.add_collection3d(col)
            dynamic.append(col)
        # robots
        for k, (run, (name, color, _)) in enumerate(zip(runs, RACERS)):
            i = min(int(t / period), len(run["t"]) - 1)
            if finish_index[k] is not None:
                i = min(i, finish_index[k])
            x, y, th = run["x"][i], run["y"][i], run["theta"][i]
            faces = cylinder(x, y, 0.0815, 0.055, sides=24)
            colors = [shade(color, 1.15)] + [shade(color, 0.7 + 0.3 * math.cos(j / 24 * 2 * math.pi - th - 1.0))
                                              for j in range(24)]
            body = Poly3DCollection(faces, facecolors=colors, edgecolor="none", alpha=0.92,
                                    zorder=depth(x, y, 0.03))
            ax.add_collection3d(body)
            dynamic.append(body)
            nose = ax.plot([x, x + 0.075 * math.cos(th)], [y, y + 0.075 * math.sin(th)], [0.057, 0.057],
                           color="white", lw=2.2, zorder=depth(x, y, 0.03) + 0.001)[0]
            dynamic.append(nose)
            trail_lines[k].set_data(run["x"][:i + 1], run["y"][:i + 1])
            trail_lines[k].set_3d_properties([0.001] * (i + 1))
            finished = run["state"][i] != 18 or (x <= 0.21 and run["hit"] is None)
            if run["hit"] and t >= run["hit"][0]:
                status[k].set_text("knocked over a tower!")
                status[k].set_color("#c92a2a")
            elif finish_index[k] is not None and i == finish_index[k]:
                status[k].set_text("made it to CP6 ({:.1f} s)".format(run["t"][i]))
                status[k].set_color("#2b8a3e")
            elif i == len(run["t"]) - 1 and not finished:
                status[k].set_text("lost")
                status[k].set_color("#868e96")
            else:
                status[k].set_text("racing...")
                status[k].set_color("#333333")
        clock.set_text("t = {:4.1f} s".format(t))
        return []

    anim = FuncAnimation(fig, update, frames=frames, interval=1000 / FPS)
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    anim.save(OUTPUT, writer=PillowWriter(fps=FPS))
    plt.close(fig)


def main():
    with ProcessPoolExecutor(8) as pool:
        runs = list(pool.map(simulate, list(enumerate(p for _, _, p in RACERS))))
    for (name, _, _), run in zip(RACERS, runs):
        print("{:<14} {}  {}".format(name, run["outcome"], "hit a tower" if run["hit"] else ""))
    render(runs)
    print("saved", OUTPUT)


if __name__ == "__main__":
    main()
