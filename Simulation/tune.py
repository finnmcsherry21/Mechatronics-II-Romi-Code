"""Tune the speed and gains of EVERY full_track state for the fastest safe run.

Run:  python Simulation/sim.py tune        (or python Simulation/tune.py)

A run is SAFE only if, on every trial robot (each trial is a slightly
different random robot):
  * the mission finishes back in the start box facing right (within
    --end-error-mm and 5 deg) with nothing hit; the wave towers count as hit
    if the chassis comes within --tower-margin-mm of them,
  * the cup ends inside the target circle,
  * the wall stop leaves 10-80 mm between chassis and wall,
  * in every line-following state the sensor bar never loses the tape and
    stays within --max-error-mm of it (--wave-max-error-mm on the wave, where
    the bar must ride outside the tape to keep the chassis off the towers).

Steps:
  1. Wave search: the fastest safe CP5 -> CP6 settings with the towers.
  2. Coordinate descent, state by state from 1 to 18: try larger and smaller
     values of each speed and gain. Keep a change if the whole track gets
     faster (or equally fast and tracks the line more tightly) and stays safe.
  3. Check the result on --verify-trials random robots and save it to
     Simulation/best_settings.json, which sim.py video / live use.
"""

import argparse
import itertools
import json
import math
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import sim_config  # noqa: E402
import missions  # noqa: E402

BEST_FILE = HERE / "best_settings.json"
FAST_SIM = {"include_user_task": False, "record_period_s": 0.02}
LINE_STATES = {"1 follow top lane", "3 follow to the garage", "8 follow down to the cross",
               "11 follow down to CP3", "12 bottom line + one loop", "14 wave and return to CP7"}
SPEED_KEYS = ("speed", "creep_speed", "spin_speed")
SPEED_LIMIT = 22.0     # rad/s; the motor tasks clamp setpoints at 25
COLUMNS = ("speed", "velocity_kp", "velocity_ki", "line_kp", "line_ki")


# =============================================================================
# One simulation (runs inside a worker process)
# =============================================================================
def run_case(case):
    """case = (mission, mission_args, seed, realism, duration, limits) -> compact verdict."""
    mission, mission_args, seed, realism, duration, limits = case
    from simulator import Simulation
    config = sim_config.build(SEED=seed, REALISM=realism, SIM=dict(FAST_SIM))
    sim = Simulation(mission, mission_args, config=config, echo=False)
    result = sim.run(duration)
    return judge(result, limits, mission)


def _tower_clearance(data, config):
    body = config["ROBOT"]["body_radius"]
    radius = config["TRACK"]["peg_radius"]
    from track import PEG_CENTERS_MM
    best = float("inf")
    for px, py in PEG_CENTERS_MM:
        d = min(math.hypot(x - px / 1000.0, y - py / 1000.0) for x, y in zip(data["x"], data["y"]))
        best = min(best, d - body - radius)
    return best * 1000.0


def _state_windows(data):
    states = data["mission_state"]
    t = data["t"]
    windows = {}
    start = 0
    for i in range(1, len(states) + 1):
        if i == len(states) or states[i] != states[start]:
            windows.setdefault(states[start], []).append((start, i))
            start = i
    times = {name: sum(t[min(b, len(t) - 1)] - t[a] for a, b in spans) for name, spans in windows.items()}
    return windows, times


def judge(result, limits, mission):
    s, d = result["summary"], result["data"]
    verdict = {"safe": False, "reason": "", "time": s.get("sim_time_s"), "state_times": {},
               "worst_error_mm": 0.0, "tower_mm": None, "message": s["mission_result"].get("message", ""),
               "last_state": d["mission_state"][-1] if d else ""}
    if s["collision"]:
        verdict["reason"] = "hit " + ("a tower" if s["collision"] == "peg" else s["collision"])
        return verdict
    if s["outcome"] != "mission finished" or verdict["message"].startswith("FAILED"):
        verdict["reason"] = verdict["message"] or s["outcome"]
        return verdict
    clearance = _tower_clearance(d, result["config"])
    verdict["tower_mm"] = round(clearance, 1)
    if clearance < limits["tower_margin_mm"]:
        verdict["reason"] = "{:.1f} mm from a tower".format(clearance)
        return verdict
    windows, times = _state_windows(d)
    verdict["state_times"] = {k: round(v, 3) for k, v in times.items()}
    t = d["t"]
    line_states = LINE_STATES if mission == "full_track" else set(windows)
    worst = 0.0
    for name, spans in windows.items():
        if name not in line_states:
            continue
        wave = name.startswith(("14 ", "wave"))
        following = [(a, b) for a, b in spans]
        if not wave:
            # Only while LineController is actually following; split the
            # state's span into the stretches where it is enabled.
            following = []
            for a, b in spans:
                run_start = None
                for i in range(a, b + 1):
                    on = i < b and d["line_enabled"][i] > 0
                    if on and run_start is None:
                        run_start = i
                    elif not on and run_start is not None:
                        following.append((run_start, i))
                        run_start = None
        for a, b in following:
            keep = [i for i in range(a, b) if t[i] - t[a] >= 0.3 and t[b - 1] - t[i] >= 0.4]
            if not keep:
                continue
            error = max(d["cross_track"][i] for i in keep) * 1000.0
            tape = min(d["max_darkness"][i] for i in keep)
            worst = max(worst, error)
            if tape < 0.5:
                verdict["reason"] = "lost the line in '{}'".format(name)
                return verdict
            limit = limits["wave_max_error_mm"] if name.startswith(("14 ", "wave")) \
                else limits["max_error_mm"]
            if error > limit:
                verdict["reason"] = "swayed {:.0f} mm in '{}'".format(error, name)
                return verdict
    verdict["worst_error_mm"] = round(worst, 1)
    if mission == "full_track":
        r = s["mission_result"]
        cup = s.get("cup") or {}
        cup_limit = result["config"]["CUP"]["target_radius"] * 1000 - limits.get("cup_buffer_mm", 0)
        if not cup.get("in_target_circle") or cup.get("from_target_mm", 1e9) > cup_limit:
            verdict["reason"] = "cup missed the circle"
            return verdict
        gap = r.get("wall_gap_mm")
        low, high = limits.get("wall_gap_mm", (10, 80))
        if gap is None or not low <= gap <= high:
            verdict["reason"] = "wall gap {} mm".format(gap)
            return verdict
        if r.get("end_error_mm", 1e9) > limits["end_error_mm"] or abs(s["final_pose"]["heading_deg"]) > 5:
            verdict["reason"] = "ended {} mm / {:.1f} deg from the start pose".format(
                r.get("end_error_mm"), s["final_pose"]["heading_deg"])
            return verdict
    else:
        verdict["time"] = s["mission_result"].get("section_time_s")
    verdict["safe"] = True
    return verdict


# =============================================================================
# Search
# =============================================================================
class Tuner:

    def __init__(self, args):
        self.args = args
        self.seeds = list(range(1, args.trials + 1))
        self.verify_limits = {"max_error_mm": args.max_error_mm, "wave_max_error_mm": args.wave_max_error_mm,
                              "tower_margin_mm": args.tower_margin_mm, "end_error_mm": args.end_error_mm,
                              "wall_gap_mm": (10, 80), "cup_buffer_mm": 0}
        # While searching, demand a little extra so the result survives new robots.
        self.limits = dict(self.verify_limits, max_error_mm=args.max_error_mm - 2,
                           wave_max_error_mm=args.wave_max_error_mm - 2,
                           tower_margin_mm=args.tower_margin_mm + 0.5,
                           end_error_mm=args.end_error_mm - 10, wall_gap_mm=(15, 75), cup_buffer_mm=15)
        workers = args.workers or max(1, min(16, (os.cpu_count() or 2) - 2))
        self.pool = ProcessPoolExecutor(max_workers=workers)
        self.runs = 0
        print("Using {} worker processes, {} trial robot(s) per setting.".format(workers, len(self.seeds)))

    def evaluate_many(self, mission, arg_list, duration, seeds=None, limits=None):
        """Worst case over the seeds for each mission-argument dict."""
        seeds = seeds or self.seeds
        limits = limits or self.limits
        cases = [(mission, a, seed, self.args.realism, duration, limits)
                 for a in arg_list for seed in seeds]
        verdicts = list(self.pool.map(run_case, cases))
        self.runs += len(cases)
        out = []
        for k in range(len(arg_list)):
            group = verdicts[k * len(seeds):(k + 1) * len(seeds)]
            bad = [v for v in group if not v["safe"]]
            if bad:
                out.append({"safe": False, "reason": bad[0]["reason"],
                            "last_state": bad[0].get("last_state", "")})
            else:
                worst = max(group, key=lambda v: v["time"])
                worst = dict(worst)
                worst["worst_error_mm"] = max(v["worst_error_mm"] for v in group)
                worst["tower_mm"] = min(v["tower_mm"] for v in group if v["tower_mm"] is not None) \
                    if any(v["tower_mm"] is not None for v in group) else None
                out.append(worst)
        return out

    # ---- step 1 -------------------------------------------------------------
    def tune_wave(self):
        grid = list(itertools.product([4.0, 5.0, 6.0, 7.0, 8.0], [3.0, 4.0, 5.0],
                                      [0.35, 0.4, 0.45, 0.5], [3.0, 4.0, 5.0]))
        if self.args.quick:
            grid = list(itertools.product([5.0, 6.0, 7.0], [3.0, 4.0], [0.4, 0.45], [4.0, 5.0]))
        arg_list = [{"wave_speed": v, "wave_kp": k, "curve_gain": g, "offset_limit": o,
                     "wave_turn_limit": 2.0} for v, k, g, o in grid]
        print("\nStep 1: wave (CP5 -> CP6) with the towers, {} settings".format(len(arg_list)))
        verdicts = self.evaluate_many("wave_section", arg_list, 30.0)
        safe = sorted([(v["time"], a, v) for a, v in zip(arg_list, verdicts) if v["safe"]],
                      key=lambda x: x[0])
        print("  {} of {} settings get through safely".format(len(safe), len(arg_list)))
        for t, a, v in safe[:5]:
            print("  {:5.2f} s  speed {wave_speed:4.1f}  wave_kp {wave_kp:3.1f}  curve_gain {curve_gain:4.2f}"
                  "  offset_limit {offset_limit:3.1f}  (tower gap {tower} mm, bar {err} mm off tape)".format(
                      t, tower=v["tower_mm"], err=v["worst_error_mm"], **a))
        if not safe:
            reasons = {}
            for v in verdicts:
                reasons[v["reason"]] = reasons.get(v["reason"], 0) + 1
            print("  Failures:", reasons)
            return None
        _, a, _ = safe[0]
        return {"speed": a["wave_speed"], "wave_kp": a["wave_kp"], "curve_gain": a["curve_gain"],
                "offset_limit": a["offset_limit"], "turn_limit": a["wave_turn_limit"]}

    # ---- step 2 -------------------------------------------------------------
    def full(self, settings_list, duration):
        return self.evaluate_many("full_track", [{"settings": s} for s in settings_list], duration)

    def coordinate_descent(self, settings):
        best = self.full([settings], 150.0)[0]
        if not best["safe"]:
            print("  Starting settings are not safe on the full track: " + best["reason"])
            return None, None
        print("\nStep 2: every state, one setting at a time. Start: {:.2f} s".format(best["time"]))
        for name in missions.FULL_TRACK_STATES:
            for key in _tunable_keys(settings[name]):
                current = settings[name][key]
                for _round in range(2):
                    values = _candidates(key, current)
                    trials = []
                    for value in values:
                        trial = {n: dict(v) for n, v in settings.items()}
                        trial[name][key] = value
                        trials.append(trial)
                    verdicts = self.full(trials, best["time"] + 3.0)
                    choice = None
                    for value, v in zip(values, verdicts):
                        if not v["safe"]:
                            continue
                        faster = v["time"] < best["time"] - 0.01
                        tighter = abs(v["time"] - best["time"]) <= 0.01 and \
                            v["worst_error_mm"] < best["worst_error_mm"] - 1.0
                        if (faster or tighter) and (choice is None or v["time"] < choice[1]["time"]):
                            choice = (value, v)
                    if choice is None:
                        break
                    settings[name][key] = current = choice[0]
                    best = choice[1]
                    print("  {:<30} {:<18} -> {:<8}  total {:6.2f} s".format(name, key, _fmt(current),
                                                                           best["time"]))
        return settings, best

    def close(self):
        self.pool.shutdown()


def _failing_states(verdict):
    """Which states to put back after a failed final check."""
    reason = verdict.get("reason", "")
    if "'" in reason:                                   # "... in '<state>'"
        return [reason.split("'")[1]]
    if "tower" in reason:
        return ["14 wave and return to CP7", "13 cross the gap to CP5"]
    if "cup" in reason:
        return ["9 turn right, push cup", "8 follow down to the cross"]
    if "wall gap" in reason:
        return ["6 ultrasonic approach", "5 turn toward wall", "4 drive into garage"]
    if "ended" in reason:
        return ["15 reverse to the cusp", "16 reverse up the spur", "17 reverse into the start box",
                "18 face right"]
    last = verdict.get("last_state", "")
    return [last] if last in missions.FULL_TRACK_STATES else list(missions.FULL_TRACK_STATES)


def _tunable_keys(state):
    order = ["speed", "creep_speed", "spin_speed", "wave_kp", "curve_gain", "offset_limit", "turn_limit",
             "line_kp", "line_ki", "yaw_rate_gain", "departure_yaw_rate", "heading_gain",
             "velocity_kp", "velocity_ki"]
    return [k for k in order if k in state]


def _candidates(key, value):
    if key == "line_ki" and value == 0:
        return [0.1, 0.3]
    if key == "curve_gain":
        return sorted({round(max(0.0, value + d), 3) for d in (-0.1, -0.05, 0.05, 0.1)} - {value})
    if key == "offset_limit":
        return sorted({round(max(1.0, value + d), 2) for d in (-1.0, -0.5, 0.5, 1.0)} - {value})
    factors = (0.75, 0.9, 1.1, 1.3) if key in SPEED_KEYS else (0.6, 0.8, 1.25, 1.6)
    out = []
    for f in factors:
        v = value * f
        if key in SPEED_KEYS:
            v = min(SPEED_LIMIT, v)
        if key == "turn_limit":
            v = min(3.0, v)
        v = round(v, 4)
        if v != value and v not in out:
            out.append(v)
    return out


def _fmt(value):
    return "{:.4g}".format(value)


def print_table(settings, state_times):
    header = "{:<30} {:>7} {:>7} {:>8} {:>8} {:>8} {:>8}  {}".format(
        "state", "time s", "speed", "motor kp", "motor ki", "line kp", "line ki", "other")
    print(header)
    print("-" * len(header))
    for name, p in settings.items():
        cells = [_fmt(p[k]) if k in p else "-" for k in COLUMNS]
        other = ", ".join("{}={}".format(k, _fmt(v)) for k, v in p.items() if k not in COLUMNS)
        print("{:<30} {:>7} {:>7} {:>8} {:>8} {:>8} {:>8}  {}".format(
            name, "{:.2f}".format(state_times.get(name, 0.0)), *cells, other))


def main(argv=None):
    parser = argparse.ArgumentParser(description="Tune every full_track state's speed and gains.")
    parser.add_argument("--trials", type=int, default=3, help="random robots per setting while searching")
    parser.add_argument("--verify-trials", type=int, default=5, help="random robots for the final check")
    parser.add_argument("--max-error-mm", type=float, default=20.0)
    parser.add_argument("--wave-max-error-mm", type=float, default=30.0,
                        help="sway limit on the wave (the tape leaves the outer sensors at about 31 mm)")
    parser.add_argument("--tower-margin-mm", type=float, default=2.0,
                        help="closest the chassis may get to a wave tower (16 mm is the geometric best)")
    parser.add_argument("--end-error-mm", type=float, default=40.0)
    parser.add_argument("--realism", default="realistic", choices=sorted(sim_config.REALISM_PRESETS))
    parser.add_argument("--workers", type=int, default=0)
    parser.add_argument("--quick", action="store_true", help="smaller wave search, 1 trial while searching")
    args = parser.parse_args(argv)
    if args.quick:
        args.trials = 1
    started = time.perf_counter()
    tuner = Tuner(args)
    try:
        settings = missions.full_track_settings()
        wave = tuner.tune_wave()
        if wave is None:
            print("\nNo wave setting gets past the towers with that margin. Try a smaller --tower-margin-mm.")
            return None
        settings["14 wave and return to CP7"].update(wave)
        initial = {name: dict(values) for name, values in settings.items()}
        settings, best = tuner.coordinate_descent(settings)
        if settings is None:
            return None

        print("\nStep 3: checking on {} new random robots...".format(args.verify_trials))
        seeds = list(range(101, 101 + args.verify_trials))
        for attempt in range(8):
            check = tuner.evaluate_many("full_track", [{"settings": settings}], 150.0, seeds,
                                        limits=tuner.verify_limits)[0]
            if check["safe"]:
                break
            culprits = _failing_states(check)
            print("  failed: {}. Putting back the starting values of: {}".format(
                check["reason"], ", ".join(culprits)))
            for name in culprits:
                settings[name] = dict(initial[name])
        if not check["safe"]:
            print("  Still failing ({}); nothing saved.".format(check["reason"]))
            return None
    finally:
        tuner.close()

    print("\nBest settings (worst case over {} robots: {:.2f} s, line within {} mm, "
          "closest tower {} mm):\n".format(args.verify_trials, check["time"], check["worst_error_mm"],
                                           check["tower_mm"]))
    print_table(settings, check["state_times"])
    best_json = {
        "note": "Written by Simulation/tune.py. sim.py video/live use these values.",
        "total_time_s": check["time"],
        "states": settings,
        "state_times_s": check["state_times"],
        "worst_line_error_mm": check["worst_error_mm"],
        "closest_tower_mm": check["tower_mm"],
        "limits": dict(tuner.verify_limits, trials=args.trials, verify_trials=args.verify_trials,
                       realism=args.realism),
    }
    BEST_FILE.write_text(json.dumps(best_json, indent=2), encoding="utf-8")
    print("\nSaved to {} ({} simulations, {:.0f} s)".format(BEST_FILE, tuner.runs,
                                                           time.perf_counter() - started))
    return best_json


if __name__ == "__main__":
    main()
