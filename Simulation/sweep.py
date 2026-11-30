"""Try many gain or parameter combinations and rank them.

Examples (run from the repository folder):
    python Simulation/sweep.py --mission line_follow --param line_kp 0.5 1 2 4
    python Simulation/sweep.py --mission lane_change --param yaw_rate_gain 2 4 6 8 --trials 3
    python Simulation/sweep.py --mission course_start --param line_kp 1 2 --param line_ki 0 0.2 --speed 8

--param NAME can be a gain (velocity_kp, velocity_ki, line_kp, line_ki), a
lane-switch setting (yaw_rate_gain, departure_yaw_rate, timeout_ms), a ROBOT
or MOTOR setting from sim_config.py (sensor_forward, battery_voltage, ...),
or any argument of the mission (speed, before, distance, ...).
"""

import argparse
import csv
import itertools
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import sim_config  # noqa: E402
import missions  # noqa: E402
from run_sim import parse_value, parse_start  # noqa: E402
from simulator import Simulation, OUTPUT_DIR, load_gains_file  # noqa: E402


def apply_parameter(config, mission_args, name, value):
    for section in ("GAINS", "LANE_SWITCH", "ROBOT", "MOTOR", "SIM", "TRACK"):
        if name in config[section]:
            config[section][name] = value
            return
    mission_args[name] = value


def score(summary):
    """Lower is better: failures first by how far they got, then by line error."""
    ok = summary["outcome"] == "mission finished" and not summary["collision"]
    error = summary.get("line_max_error_mm")
    error = 999.0 if error is None else error
    return (0 if ok else 1, error, -summary.get("distance_m", 0.0))


def main(argv=None):
    parser = argparse.ArgumentParser(description="Sweep parameters over simulated runs.")
    parser.add_argument("--mission", default="line_follow", choices=sorted(missions.MISSIONS))
    parser.add_argument("--param", nargs="+", action="append", default=[], metavar=("NAME", "VALUES"),
                        help="parameter name followed by the values to try")
    parser.add_argument("--trials", type=int, default=1, help="random seeds per combination")
    parser.add_argument("--seed", type=int, default=sim_config.SEED)
    parser.add_argument("--realism", choices=sorted(sim_config.REALISM_PRESETS), default=sim_config.REALISM)
    parser.add_argument("--speed", type=float)
    parser.add_argument("--start")
    parser.add_argument("--duration", type=float)
    parser.add_argument("--gains-file")
    parser.add_argument("--top", type=int, default=6, help="how many runs to overlay on the plot")
    parser.add_argument("--no-plot", action="store_true")
    args = parser.parse_args(argv)

    if not args.param:
        parser.error("give at least one --param NAME VALUE [VALUE ...]")
    names = [p[0] for p in args.param]
    value_lists = [[parse_value(v) for v in p[1:]] for p in args.param]
    combos = list(itertools.product(*value_lists))
    base_gains = load_gains_file(args.gains_file) if args.gains_file else dict(sim_config.GAINS)
    total = len(combos) * args.trials
    print("Running {} simulations ({} combinations x {} trials)...".format(total, len(combos), args.trials))

    rows, results, labels = [], [], []
    started = time.perf_counter()
    for combo in combos:
        for trial in range(args.trials):
            config = sim_config.build(GAINS=dict(base_gains), REALISM=args.realism, SEED=args.seed + trial)
            mission_args = {}
            if args.speed is not None:
                mission_args["speed"] = args.speed
            for name, value in zip(names, combo):
                apply_parameter(config, mission_args, name, value)
            sim = Simulation(args.mission, mission_args, config=config,
                             start=parse_start(args.start), echo=False)
            result = sim.run(args.duration)
            s = result["summary"]
            row = dict(zip(names, combo))
            row.update({
                "seed": config["SEED"], "outcome": s["outcome"], "collision": s["collision"] or "",
                "time_s": round(s.get("sim_time_s", 0), 2), "distance_m": round(s.get("distance_m", 0), 3),
                "rms_mm": None if s.get("line_rms_error_mm") is None else round(s["line_rms_error_mm"], 2),
                "max_mm": None if s.get("line_max_error_mm") is None else round(s["line_max_error_mm"], 2),
                "final_x": round(s["final_pose"]["x"], 3), "final_y": round(s["final_pose"]["y"], 3),
                "max_volt": round(s.get("max_voltage_v", 0), 2),
                "message": s["mission_result"].get("message", ""),
                "_score": score(s),
            })
            rows.append(row)
            results.append(result)
            labels.append(", ".join("{}={}".format(n, v) for n, v in zip(names, combo)) +
                          ("" if args.trials == 1 else " (seed {})".format(config["SEED"])))
            print("  {:<40} {:<28} max {:>7} mm  {}".format(labels[-1], s["outcome"][:28],
                                                          row["max_mm"], row["message"]))

    order = sorted(range(len(rows)), key=lambda i: rows[i]["_score"])
    columns = names + ["seed", "outcome", "collision", "time_s", "distance_m", "rms_mm", "max_mm",
                       "final_x", "final_y", "max_volt", "message"]
    print("\nBest to worst:")
    print("  " + "  ".join("{:>10}".format(c[:10]) for c in columns[:-1]))
    for i in order:
        print("  " + "  ".join("{:>10}".format(str(rows[i][c])[:10]) for c in columns[:-1]))

    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    csv_path = OUTPUT_DIR / "sweep_{}_{}.csv".format(args.mission, time.strftime("%Y%m%d-%H%M%S"))
    with open(csv_path, "w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=columns, extrasaction="ignore")
        writer.writeheader()
        for i in order:
            writer.writerow(rows[i])
    print("\nSaved {} ({:.1f} s)".format(csv_path, time.perf_counter() - started))

    if not args.no_plot:
        import matplotlib.pyplot as plt
        import plots
        best = order[:args.top]
        plots.plot_overlay([results[i] for i in best], [labels[i] for i in best],
                           title="{}: best {} of {}".format(args.mission, len(best), len(rows)))
        plt.show()


if __name__ == "__main__":
    main()
