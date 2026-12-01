"""Just for fun: 8 views in one GIF, each with its own Romi taking on the wave.

    python Simulation/experiments/wave_race_grid_gif.py

Three crash into tower 1, two into tower 2, two into tower 3, and one makes
it all the way. Each runs your FinalTrack wave state (state 18) with its own
settings from CP #5. Writes Simulation/output/wave_race_grid.gif.
Nothing in "Python Source Code Files" is changed.
"""

import math
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

SIM_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SIM_DIR))
sys.path.insert(0, str(SIM_DIR / "experiments"))

import wave_race_gif as race  # noqa: E402

OUTPUT = SIM_DIR / "output" / "wave_race_grid.gif"
FPS = 20            # 50 ms frames: GIF timing stays real time
HOLD_S = 1.2

TOWER_X = {1: 0.8, 2: 0.6, 3: 0.4}

# name, colour, wanted outcome (tower number or "finish"), settings
RACERS = [
    ("Dead Centre", "#d62728", 1, dict(left=6.0, right=6.0, return_center=6.0, up=205, down=135, speed=5.0, kp_line=1.0)),
    ("Over-Eager", "#ff7f0e", 1, dict(left=6.0, right=6.0, return_center=6.0, up=205, down=135, speed=4.0, kp_line=1.6)),
    ("Straight Shooter", "#bcbd22", 1, dict(left=6.0, right=6.0, return_center=6.0, up=205, down=145, speed=4.0, kp_line=1.0)),
    ("Sleepy", "#9467bd", 2, dict(left=6.0, right=6.0, return_center=6.0, up=205, down=135, speed=5.0, kp_line=0.6)),
    ("Cruiser", "#8c564b", 2, dict(left=6.0, right=6.0, return_center=6.0, up=205, down=155, speed=6.5, kp_line=0.6)),
    ("Almost", "#e377c2", 3, dict(left=6.0, right=6.0, return_center=6.0, up=225, down=155, speed=6.5, kp_line=0.6)),
    ("So Close", "#17becf", 3, dict(left=5.0, right=7.0, return_center=6.0, up=205, down=135, speed=6.5, kp_line=1.0)),
    ("Tuned", "#1f77b4", "finish", dict(left=4.0, right=8.0, return_center=6.0, up=215, down=145, speed=5.0, kp_line=1.0)),
]


def outcome(run):
    if run["hit"] is not None:
        return min(TOWER_X, key=lambda n: abs(TOWER_X[n] - run["hit"][1][0]))
    return "finish" if min(run["x"]) <= 0.2 else "lost"


def find_run(job):
    """Try robots (seeds) until this racer's settings give the wanted outcome."""
    wanted, params = job
    for seed_index in range(40):
        run = race.simulate((seed_index, params))
        if outcome(run) == wanted:
            run["seed"] = seed_index + 1
            return run
    raise SystemExit("no robot gave outcome {} for {}".format(wanted, params))


def render(runs):
    import numpy as np
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    from track import get_track, PEG_CENTERS_MM

    track = get_track()
    x0, x1 = 0.16, 1.18
    y0, y1 = 0.0, 0.33
    period = 0.01
    end_index = []
    for run in runs:
        done = [i for i, x in enumerate(run["x"]) if x <= 0.2]
        end_index.append(done[0] if done and run["hit"] is None else len(run["t"]) - 1)
    duration = max(run["t"][i] for run, i in zip(runs, end_index)) + HOLD_S
    frames = int(duration * FPS)

    fig = plt.figure(figsize=(14.4, 6.0), dpi=72)
    fig.patch.set_facecolor("#dfe6ee")
    fig.text(0.5, 0.965, "Romi Wave Race: 8 Romis, 8 settings, 3 towers", ha="center", fontsize=17,
             fontweight="bold", color="#24303c")
    clock = fig.text(0.5, 0.925, "", ha="center", fontsize=11, color="#24303c")
    elev, azim = math.radians(34), math.radians(-60)
    toward_viewer = np.array([math.cos(elev) * math.cos(azim), math.cos(elev) * math.sin(azim), math.sin(elev)])

    panels = []
    for k, ((name, color, wanted, p), run) in enumerate(zip(RACERS, runs)):
        row, col = divmod(k, 4)
        ax = fig.add_axes([0.005 + col * 0.25, 0.47 - row * 0.45, 0.245, 0.42], projection="3d")
        ax.set_proj_type("ortho")
        ax.view_init(elev=34, azim=-60)
        ax.set_box_aspect((x1 - x0, y1 - y0, 0.14), zoom=1.1)
        ax.set_xlim(x0, x1)
        ax.set_ylim(y0, y1)
        ax.set_zlim(0, 0.14)
        ax.set_axis_off()
        ax.set_facecolor("#dfe6ee")
        ax.computed_zorder = False
        ax.add_collection3d(Poly3DCollection([[(x0, y0, 0), (x1, y0, 0), (x1, y1, 0), (x0, y1, 0)]],
                                             facecolor="#fbfbf7", edgecolor="#b9c0c8", zorder=0))
        for points in track.tape_paths.values():
            inside = (points[:, 0] >= x0) & (points[:, 0] <= x1) & (points[:, 1] >= y0) & (points[:, 1] <= y1)
            if inside.sum() > 1:
                pts = points[inside]
                ax.plot(pts[:, 0], pts[:, 1], np.zeros(len(pts)), color="black", lw=2.6, zorder=1)
        trail = ax.plot([], [], [], color=color, lw=1.3, zorder=2)[0]
        label = "{}  (speed {:g}, kp {:g}, center {:g}/{:g})".format(name, p["speed"], p["kp_line"],
                                                                    p["left"], p["right"])
        fig.text(0.005 + col * 0.25 + 0.1225, 0.89 - row * 0.45, label, ha="center", fontsize=9.5,
                 fontweight="bold", color=color)
        status = fig.text(0.005 + col * 0.25 + 0.1225, 0.865 - row * 0.45, "", ha="center", fontsize=9.5,
                          style="italic", color="#333333")
        panels.append({"ax": ax, "trail": trail, "status": status, "dynamic": [], "color": color})

    def depth(x, y, z):
        return 3.0 + float(np.dot((x, y, z), toward_viewer))

    def update(frame):
        t = frame / FPS
        clock.set_text("t = {:4.1f} s".format(t))
        for panel, run, last in zip(panels, runs, end_index):
            ax = panel["ax"]
            for artist in panel["dynamic"]:
                artist.remove()
            panel["dynamic"].clear()
            i = min(int(t / period), last)
            hit = run["hit"]
            for px, py in PEG_CENTERS_MM:
                center = (px / 1000.0, py / 1000.0)
                tilt, direction = 0.0, 0.0
                if hit and center == hit[1] and t >= hit[0]:
                    tilt = min(math.pi / 2, (t - hit[0]) / 0.45 * math.pi / 2)
                    direction = hit[2]
                faces = race.cylinder(center[0], center[1], 0.0275, 0.12, tilt, direction, sides=16)
                colors = ["#f2f2f2"] + [race.shade("#e8590c", 0.8 + 0.25 * math.cos(j / 16 * 2 * math.pi - 1.0))
                                        for j in range(16)]
                tower = Poly3DCollection(faces, facecolors=colors, edgecolor="none",
                                         zorder=depth(center[0], center[1], 0.05))
                ax.add_collection3d(tower)
                panel["dynamic"].append(tower)
            x, y, th = run["x"][i], run["y"][i], run["theta"][i]
            faces = race.cylinder(x, y, 0.0815, 0.05, sides=20)
            colors = [race.shade(panel["color"], 1.15)] + [
                race.shade(panel["color"], 0.7 + 0.3 * math.cos(j / 20 * 2 * math.pi - th - 1.0)) for j in range(20)]
            body = Poly3DCollection(faces, facecolors=colors, edgecolor="none", zorder=depth(x, y, 0.03))
            ax.add_collection3d(body)
            nose = ax.plot([x, x + 0.075 * math.cos(th)], [y, y + 0.075 * math.sin(th)], [0.052, 0.052],
                           color="white", lw=2.0, zorder=depth(x, y, 0.03) + 0.001)[0]
            panel["dynamic"] += [body, nose]
            panel["trail"].set_data(run["x"][:i + 1], run["y"][:i + 1])
            panel["trail"].set_3d_properties([0.001] * (i + 1))
            if hit and t >= hit[0]:
                tower_number = min(TOWER_X, key=lambda n: abs(TOWER_X[n] - hit[1][0]))
                panel["status"].set_text("CRASH! Knocked over tower {}".format(tower_number))
                panel["status"].set_color("#c92a2a")
            elif hit is None and i == last:
                panel["status"].set_text("MADE IT to CP6 in {:.1f} s!".format(run["t"][i]))
                panel["status"].set_color("#2b8a3e")
            else:
                panel["status"].set_text("racing...")
                panel["status"].set_color("#333333")
        return []

    anim = FuncAnimation(fig, update, frames=frames, interval=1000 / FPS)
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    anim.save(OUTPUT, writer=PillowWriter(fps=FPS))
    plt.close(fig)


def main():
    with ProcessPoolExecutor(8) as pool:
        runs = list(pool.map(find_run, [(wanted, p) for _, _, wanted, p in RACERS]))
    for (name, _, wanted, _), run in zip(RACERS, runs):
        print("{:<17} robot {:>2}: {}".format(name, run["seed"], outcome(run)))
    render(runs)
    print("saved", OUTPUT)


if __name__ == "__main__":
    main()
