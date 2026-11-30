"""Find the fastest speed and gains for the wave (CP5 to CP6) that stay safe.

A setting is SAFE only if, in every trial (each trial is a slightly different
random robot):
  * the line sensor bar never loses the tape,
  * the sensor bar centre stays within --max-error-mm of the tape centre,
  * the chassis keeps at least --peg-margin-mm from every peg's black dot
    (the dotted rings are floor markings; the chassis may roll over them),
  * nothing is hit.
Among safe settings the one with the lowest worst-case CP5->CP6 time wins.
The winner is then checked on the full track with the same trials, and saved to
Simulation/best_settings.json. sim.py video / sim.py live use that file.

Run:  python Simulation/sim.py tune        (or python Simulation/tune.py)
"""

import argparse
import itertools
import json
import math
import random
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import sim_config  # noqa: E402
from simulator import Simulation  # noqa: E402
from track import PEG_CENTERS_MM  # noqa: E402

BEST_FILE = Path(__file__).resolve().parent / "best_settings.json"
PEG_RADIUS = 0.0125   # the 25 mm black dot in each dotted ring
WAVE_KEYS = ("wave_speed", "wave_kp", "wave_turn_limit")
GAIN_KEYS = ("velocity_kp", "velocity_ki")


def run_once(candidate, seed, realism, mission="wave_section", extra_args=None):
    gains = dict(sim_config.GAINS)
    gains.update({k: candidate[k] for k in GAIN_KEYS})
    config = sim_config.build(GAINS=gains, SEED=seed, REALISM=realism)
    args = {k: candidate[k] for k in WAVE_KEYS}
    args.update(extra_args or {})
    sim = Simulation(mission, args, config=config, echo=False)
    return sim.run()


def judge_wave(result, max_error_mm, peg_margin_mm):
    """(safe?, section time s, details dict) for one wave_section run."""
    s, d = result["summary"], result["data"]
    details = {"outcome": s["outcome"], "collision": s["collision"]}
    if s["outcome"] != "mission finished" or s["collision"]:
        return False, None, details
    body = result["config"]["ROBOT"]["body_radius"]
    clearance = min(
        float(min(math.hypot(x - px / 1000, y - py / 1000) for x, y in zip(d["x"], d["y"])))
        for px, py in PEG_CENTERS_MM) - body - PEG_RADIUS
    worst_error = float(d["cross_track"].max()) * 1000
    weakest_tape = float(d["max_darkness"].min())
    details.update(max_error_mm=round(worst_error, 1), peg_clearance_mm=round(clearance * 1000, 1),
                   weakest_tape=round(weakest_tape, 2))
    safe = (weakest_tape >= 0.5 and worst_error <= max_error_mm and
            clearance * 1000 >= peg_margin_mm)
    return safe, s["mission_result"].get("section_time_s"), details


def evaluate(candidate, seeds, realism, max_error_mm, peg_margin_mm):
    """Worst case over all seeds. Stops at the first unsafe trial."""
    times, worst = [], {}
    for seed in seeds:
        safe, section_time, details = judge_wave(run_once(candidate, seed, realism),
                                                 max_error_mm, peg_margin_mm)
        worst = details
        if not safe:
            return {"safe": False, "time": None, "details": details, "seed": seed}
        times.append(section_time)
        worst = details
    return {"safe": True, "time": max(times), "details": worst}


def describe(candidate):
    return "speed {:5.1f}  kp {:4.2f}  turn {:3.1f}  vel_kp {:5.3f}  vel_ki {:5.2f}".format(
        candidate["wave_speed"], candidate["wave_kp"], candidate["wave_turn_limit"],
        candidate["velocity_kp"], candidate["velocity_ki"])


def main(argv=None):
    parser = argparse.ArgumentParser(description="Tune wave speed and gains (CP5 to CP6).")
    parser.add_argument("--trials", type=int, default=3, help="random robots each setting must survive")
    parser.add_argument("--max-error-mm", type=float, default=20.0,
                        help="largest allowed distance from sensor bar centre to tape centre")
    parser.add_argument("--peg-margin-mm", type=float, default=5.0,
                        help="smallest allowed gap between chassis and a peg dot")
    parser.add_argument("--refine", type=int, default=30, help="random refinement candidates")
    parser.add_argument("--realism", default="realistic", choices=sorted(sim_config.REALISM_PRESETS))
    parser.add_argument("--quick", action="store_true", help="1 trial and a smaller search (about 1 minute)")
    args = parser.parse_args(argv)
    if args.quick:
        args.trials, args.refine = 1, 10
    seeds = list(range(1, args.trials + 1))
    rng = random.Random(0)
    started = time.perf_counter()

    base = {"wave_turn_limit": 1.2, "velocity_kp": sim_config.GAINS["velocity_kp"],
            "velocity_ki": sim_config.GAINS["velocity_ki"]}
    speeds = [6, 8, 10, 12, 14, 16, 18, 20] if not args.quick else [6, 10, 14, 18]
    kps = [1.0, 1.5, 2.0, 3.0, 4.0, 6.0] if not args.quick else [1.5, 3.0, 5.0]
    candidates = [dict(base, wave_speed=float(v), wave_kp=k) for v, k in itertools.product(speeds, kps)]

    results = []

    def test(candidate):
        outcome = evaluate(candidate, seeds, args.realism, args.max_error_mm, args.peg_margin_mm)
        results.append((candidate, outcome))
        mark = "SAFE  {:5.2f} s".format(outcome["time"]) if outcome["safe"] else \
            "unsafe ({})".format(_why(outcome["details"], args))
        print("  [{:3d}] {}  ->  {}".format(len(results), describe(candidate), mark))

    print("Stage 1: grid of {} settings x up to {} trials".format(len(candidates), len(seeds)))
    for candidate in candidates:
        test(candidate)

    safe = sorted([r for r in results if r[1]["safe"]], key=lambda r: r[1]["time"])
    if not safe:
        print("\nNo safe setting found. Try --max-error-mm 25 or a smaller --peg-margin-mm.")
        return None

    print("\nStage 2: {} refinements around the best settings (also tunes the motor PI gains)".format(args.refine))
    leaders = [r[0] for r in safe[:3]]
    for i in range(args.refine):
        parent = leaders[i % len(leaders)]
        test({
            "wave_speed": round(min(24.0, parent["wave_speed"] * rng.uniform(0.9, 1.2)), 2),
            "wave_kp": round(parent["wave_kp"] * rng.uniform(0.7, 1.4), 2),
            "wave_turn_limit": rng.choice([1.0, 1.2, 1.5, 2.0]),
            "velocity_kp": round(parent["velocity_kp"] * rng.uniform(0.6, 1.6), 4),
            "velocity_ki": round(parent["velocity_ki"] * rng.uniform(0.6, 1.6), 3),
        })

    safe = sorted([r for r in results if r[1]["safe"]], key=lambda r: r[1]["time"])
    print("\nFastest safe settings (worst case over {} trial(s)):".format(len(seeds)))
    for candidate, outcome in safe[:5]:
        d = outcome["details"]
        print("  {:5.2f} s  {}  error {} mm  peg gap {} mm".format(
            outcome["time"], describe(candidate), d["max_error_mm"], d["peg_clearance_mm"]))

    print("\nChecking the full track with the fastest settings...")
    for candidate, outcome in safe[:5]:
        full = []
        for seed in seeds:
            s = run_once(candidate, seed, args.realism, mission="full_track")["summary"]
            full.append(s)
            if s["outcome"] != "mission finished" or "FAILED" in s["mission_result"].get("message", ""):
                break
        ok = all(s["outcome"] == "mission finished" and "FAILED" not in s["mission_result"].get("message", "")
                 for s in full) and len(full) == len(seeds)
        print("  {}  ->  full track {}".format(describe(candidate), "OK" if ok else "failed: " +
                                                full[-1]["mission_result"].get("message", full[-1]["outcome"])))
        if ok:
            best = {
                "note": "Written by Simulation/tune.py. sim.py video/live use these values.",
                "gains": {k: candidate[k] for k in GAIN_KEYS},
                "full_track_args": {k: candidate[k] for k in WAVE_KEYS},
                "wave_section_time_s": outcome["time"],
                "full_track_time_s": round(max(s["sim_time_s"] for s in full), 2),
                "limits": {"max_error_mm": args.max_error_mm, "peg_margin_mm": args.peg_margin_mm,
                           "trials": len(seeds), "realism": args.realism},
                "worst_trial": outcome["details"],
            }
            BEST_FILE.write_text(json.dumps(best, indent=2), encoding="utf-8")
            print("\nBEST: CP5->CP6 in {:.2f} s, full track in {:.1f} s".format(
                outcome["time"], best["full_track_time_s"]))
            print("  wave_speed = {wave_speed} rad/s, wave_kp = {wave_kp}, wave_turn_limit = {wave_turn_limit}"
                  .format(**best["full_track_args"]))
            print("  velocity_kp = {velocity_kp}, velocity_ki = {velocity_ki}".format(**best["gains"]))
            print("  saved to {}  ({:.0f} s)".format(BEST_FILE, time.perf_counter() - started))
            return best
    print("\nNone of the fastest wave settings finished the full track; nothing saved.")
    return None


def _why(details, args):
    if details.get("collision"):
        return "hit " + details["collision"]
    if details.get("outcome") != "mission finished":
        return details.get("outcome", "?")
    if details.get("weakest_tape", 1) < 0.5:
        return "lost the line"
    if details.get("max_error_mm", 0) > args.max_error_mm:
        return "swayed {} mm".format(details["max_error_mm"])
    return "peg gap {} mm".format(details.get("peg_clearance_mm"))


if __name__ == "__main__":
    main()
