"""Wave by moving the line target (center) to the outside of each curve.

    python Simulation/experiments/wave_center_offset.py            # search, files untouched
    python Simulation/experiments/wave_center_offset.py --apply    # write the best result

Changes, as exact text edits of NEWfinaltrack.py:
  * line_follow(...) gets a ``center`` parameter (default 6.0, the middle
    sensor) and sets line_sensor_array.center_sensor to it.
  * States 18-26 become ONE state 18 with substates. Each substate holds the
    line at one center value and ends when the IMU heading reaches the
    wave's next switch heading.
"""

import itertools
import math
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

SIM_DIR = Path(__file__).resolve().parents[1]
SOURCE_DIR = SIM_DIR.parent / "Python Source Code Files"
sys.path.insert(0, str(SIM_DIR))

LINE_FOLLOW_OLD = """    def line_follow(self, speed, kp, ki, kp_line, ki_line):
        self.line_sensor_array.stop_on_solid_black = False
"""
LINE_FOLLOW_NEW = """    def line_follow(self, speed, kp, ki, kp_line, ki_line, center=6.0):
        # center: which sensor the line is held under (6 = middle,
        # lower = toward sensor 1 on the left, higher = toward sensor 13).
        self.line_sensor_array.stop_on_solid_black = False
        self.line_sensor_array.center_sensor = center
"""
INIT_OLD = """        self._turn_state = None
"""
INIT_NEW = """        self._turn_state = None
        self.wave_part = 0
"""

WAVE_STATE = """            elif self.state == 18:
                # CP #5 to CP #7: the wave and the return, as one line follow.
                # The towers sit inside every curve, so the line is held toward
                # the inside end of the sensor bar (the bar rides outside the
                # curve and the wheels stay on the tape). Each part ends when
                # the heading reaches the steepest point of the next slope.
                speed = {speed}
                kp = 0.1875
                ki = 3.75
                kp_line = {kp_line}
                ki_line = 0.0
                heading_tolerance = math.radians(5)
                if self.wave_part == 0:
                    # Right curve: up the first slope.
                    center = {right}
                    switch_heading = math.radians({up})
                elif self.wave_part == 1:
                    # Left curve: over the first peak.
                    center = {left}
                    switch_heading = math.radians({down})
                elif self.wave_part == 2:
                    # Right curve: through the trough.
                    center = {right}
                    switch_heading = math.radians({up})
                elif self.wave_part == 3:
                    # Left curve: over the second peak.
                    center = {left}
                    switch_heading = math.radians({down})
                elif self.wave_part == 4:
                    # Into CP #6 and the two return arcs: no towers here, so
                    # keep the line centred until facing right (0 degrees).
                    center = {return_center}
                    switch_heading = 0.0
                else:
                    # Straight: the CP #7 line.
                    center = 6.0
                    switch_heading = None
                self.line_follow(speed, kp, ki, kp_line, ki_line, center)
                if switch_heading is not None and \\
                        self.heading_reached(switch_heading, heading_tolerance):
                    self.wave_part += 1
                if switch_heading is None:
                    self.advance_if_complete(self.all_white(0.50, 3), 27)

"""


def edit_finaltrack(text, p):
    for old, new in ((LINE_FOLLOW_OLD, LINE_FOLLOW_NEW), (INIT_OLD, INIT_NEW)):
        if text.count(old) != 1:
            raise SystemExit("NEWfinaltrack.py: expected one match for:\n" + old)
        text = text.replace(old, new)
    start = text.index("            elif self.state == 18:\n")
    end = text.index("            elif self.state == 27:\n")
    return text[:start] + WAVE_STATE.format(**p) + text[end:]


def run(job):
    p, seed = job
    import importlib.machinery as machinery
    import sim_config
    import simulator
    from track import PEG_CENTERS_MM
    ft = edit_finaltrack((SOURCE_DIR / "NEWfinaltrack.py").read_text(encoding="utf-8"), p)
    real = machinery.SourceFileLoader.get_data
    machinery.SourceFileLoader.get_data = lambda loader, path: ft.encode("utf-8") \
        if path.endswith("NEWfinaltrack.py") else real(loader, path)
    try:
        config = sim_config.build(SEED=seed, SIM={"include_user_task": False, "record_period_s": 0.02})
        result = simulator.Simulation("final_track", config=config, echo=False).run(150)
    finally:
        machinery.SourceFileLoader.get_data = real
    d, s = result["data"], result["summary"]
    states = d["final_track_state"]
    wave = [i for i in range(len(states)) if states[i] == 18]
    gap = min(min(math.hypot(d["x"][i] - px / 1000, d["y"][i] - py / 1000) for i in wave)
              for px, py in PEG_CENTERS_MM) - 0.0815 - 0.0275 if wave else -1.0
    passed = states[-1] > 18 and s["collision"] is None or (s["collision"] is None and states[-1] == 28)
    end_mm = math.hypot(s["final_pose"]["x"] - 0.1, s["final_pose"]["y"] - 0.8) * 1000
    return {"passed": passed, "gap": gap * 1000, "outcome": s["outcome"], "last": states[-1],
            "time": s["sim_time_s"], "end_mm": end_mm, "heading": s["final_pose"]["heading_deg"]}


def main():
    seeds = (1, 2, 3)
    grid = []
    for offset, up, down, speed, kp_line in itertools.product(
            (2.0, 3.0, 4.0), (215, 225, 235), (125, 135, 145), (5.0, 8.8), (1.0, 2.56)):
        grid.append({"left": 6.0 - offset, "right": 6.0 + offset, "return_center": 6.0 + offset,
                     "up": up, "down": down, "speed": speed, "kp_line": kp_line})
    if "--apply" in sys.argv:
        best = {"left": 3.0, "right": 9.0, "return_center": 9.0, "up": 225, "down": 135,
                "speed": 5.0, "kp_line": 2.56}
        for arg in sys.argv[1:]:
            if "=" in arg:
                key, value = arg.split("=")
                best[key] = float(value) if key not in ("up", "down") else int(value)
        path = SOURCE_DIR / "NEWfinaltrack.py"
        path.write_text(edit_finaltrack(path.read_text(encoding="utf-8"), best), encoding="utf-8")
        print("updated", path, "with", best)
        return
    jobs = [(p, seed) for p in grid for seed in seeds]
    print("Simulating {} settings x {} robots...".format(len(grid), len(seeds)))
    with ProcessPoolExecutor(16) as pool:
        results = list(pool.map(run, jobs))
    rows = []
    for k, p in enumerate(grid):
        group = results[k * len(seeds):(k + 1) * len(seeds)]
        rows.append((sum(r["passed"] for r in group), min(r["gap"] for r in group), p, group))
    rows.sort(key=lambda r: (-r[0], -r[1]))
    print("\nBest settings:")
    for passed, gap, p, group in rows[:8]:
        print("  wave passed {}/{}  closest tower {:5.1f} mm  {}".format(passed, len(seeds), gap, p))
        for r in group:
            print("      {:<26} last state {:<5} {:5.1f} s  end {:4.0f} mm from start, heading {:5.1f}".format(
                r["outcome"], r["last"], r["time"], r["end_mm"], r["heading"]))


if __name__ == "__main__":
    main()
