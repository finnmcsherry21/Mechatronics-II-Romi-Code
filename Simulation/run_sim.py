"""Run one simulated Romi mission and show what happened.

Examples (run from the repository folder):
    python Simulation/run_sim.py --mission line_follow
    python Simulation/run_sim.py --mission lane_change --speed 8 --animate
    python Simulation/run_sim.py --mission course_start --gains 0.2 4 1.5 0.1 --save
    python Simulation/run_sim.py --mission straight --realism ideal
    python Simulation/run_sim.py --mission final_track --duration 60
"""

import argparse
import inspect
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import sim_config  # noqa: E402
import missions  # noqa: E402
from simulator import Simulation, save_result, load_gains_file, OUTPUT_DIR  # noqa: E402


def parse_value(text):
    lowered = text.lower()
    if lowered in ("true", "false"):
        return lowered == "true"
    try:
        return int(text)
    except ValueError:
        pass
    try:
        return float(text)
    except ValueError:
        return text


def parse_start(text):
    if text is None:
        return None
    if "," in text:
        x, y, heading = (float(v) for v in text.split(","))
        return (x, y, heading)
    return text


def build_parser():
    parser = argparse.ArgumentParser(description="Simulate the Romi running your real code.")
    parser.add_argument("--mission", default="line_follow", choices=sorted(missions.MISSIONS))
    parser.add_argument("--start", help="checkpoint name (CP0, CP5, ...) or x,y,heading_deg")
    parser.add_argument("--duration", type=float, help="time limit in seconds")
    parser.add_argument("--speed", type=float, help="forward wheel speed in rad/s for the mission")
    parser.add_argument("--arg", action="append", default=[], metavar="NAME=VALUE",
                        help="extra mission argument, e.g. --arg before=0.6")
    parser.add_argument("--realism", choices=sorted(sim_config.REALISM_PRESETS),
                        default=sim_config.REALISM)
    parser.add_argument("--seed", type=int, default=sim_config.SEED)
    parser.add_argument("--gains", type=float, nargs=4, metavar=("VEL_KP", "VEL_KI", "LINE_KP", "LINE_KI"))
    parser.add_argument("--gains-file", help="a NEWoptimal_gains.json copied from the Romi")
    parser.add_argument("--settings-file",
                        help="per-state speeds and gains for full_track (best_settings.json from tune)")
    parser.add_argument("--mode", choices=["baseline", "observer", "observer_pi"],
                        default=sim_config.CONTROL_MODE, help="inner velocity loop mode")
    parser.add_argument("--animate", action="store_true", help="play the run back as an animation")
    parser.add_argument("--anim-speed", type=float, default=1.0, help="animation playback speed")
    parser.add_argument("--zoom", action="store_true", help="zoom plots to the robot's path")
    parser.add_argument("--save", action="store_true",
                        help="save plots, samples.csv, events.txt and summary.json to Simulation/output")
    parser.add_argument("--save-gif", action="store_true", help="also save the animation as a GIF")
    parser.add_argument("--video", action="store_true",
                        help="save a real-time video (MP4 if ffmpeg is installed, else GIF)")
    parser.add_argument("--video-fps", type=int, default=10,
                        help="frames per second; 10, 20, 25 or 50 keep a GIF exactly real time")
    parser.add_argument("--no-plots", action="store_true")
    parser.add_argument("--live-only", action="store_true",
                        help="with --animate, show only the animation window")
    parser.add_argument("--quiet", action="store_true", help="hide the robot's print() output")
    return parser


def make_config(args):
    gains = dict(sim_config.GAINS)
    if args.gains_file:
        gains = load_gains_file(args.gains_file)
    if args.gains:
        gains = dict(zip(("velocity_kp", "velocity_ki", "line_kp", "line_ki"), args.gains))
    return sim_config.build(GAINS=gains, REALISM=args.realism, SEED=args.seed,
                            CONTROL_MODE=args.mode)


def mission_arguments(args):
    values = {}
    for item in args.arg:
        name, _, value = item.partition("=")
        values[name.strip()] = parse_value(value.strip())
    function = missions.MISSIONS[args.mission]["function"]
    if args.settings_file and "settings" in inspect.signature(function).parameters:
        with open(args.settings_file, encoding="utf-8") as file:
            values["settings"] = json.load(file)["states"]
    if args.speed is not None and "speed" in inspect.signature(function).parameters:
        values["speed"] = args.speed
    return values


def print_summary(summary):
    print("\n=== Simulation summary ===")
    for key in ("mission", "outcome", "mission_result", "sim_time_s", "distance_m", "final_pose",
                "line_rms_error_mm", "line_max_error_mm", "time_off_line_s", "max_voltage_v",
                "collision", "gains", "realism", "seed"):
        value = summary.get(key)
        if isinstance(value, float):
            value = round(value, 4)
        elif isinstance(value, dict):
            value = {k: round(v, 4) if isinstance(v, float) else v for k, v in value.items()}
        print("  {:<18} {}".format(key, value))


def main(argv=None):
    args = build_parser().parse_args(argv)
    config = make_config(args)
    started = time.perf_counter()
    sim = Simulation(args.mission, mission_arguments(args), config=config,
                     start=parse_start(args.start), echo=not args.quiet)
    result = sim.run(args.duration)
    print_summary(result["summary"])
    print("  (computed in {:.1f} s of real time)".format(time.perf_counter() - started))

    folder = None
    if args.save or args.save_gif or args.video:
        stamp = time.strftime("%Y%m%d-%H%M%S")
        folder = save_result(result, OUTPUT_DIR / "{}_{}".format(stamp, args.mission))
        print("  saved to", folder)

    if args.no_plots and not (args.save_gif or args.video):
        return result

    import matplotlib
    if args.no_plots:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import plots

    if not (args.live_only and args.animate) or folder:
        ax = plots.plot_path(result, zoom=args.zoom)
        path_fig = ax.figure
        signals_fig = plots.plot_signals(result)
        if folder:
            path_fig.savefig(folder / "path.png", dpi=150, bbox_inches="tight")
            signals_fig.savefig(folder / "signals.png", dpi=150, bbox_inches="tight")
        if args.live_only and args.animate:
            plt.close(path_fig)
            plt.close(signals_fig)
    anim = None
    if args.video:
        path, writer = plots.video_writer(folder / "video", args.video_fps)
        print("  rendering real-time video ({:.0f} s of driving)...".format(result["summary"]["sim_time_s"]))
        video_fig, _ = plots.animate(result, speed=1.0, zoom=args.zoom, save_path=path,
                                     fps=args.video_fps, writer=writer, figsize=(12, 4.8), dpi=90,
                                     progress=True)
        plt.close(video_fig)
        print("  video saved to", path)
    if args.animate or args.save_gif:
        gif = folder / "animation.gif" if args.save_gif else None
        _, anim = plots.animate(result, speed=args.anim_speed, zoom=args.zoom, save_path=gif)
    if not args.no_plots:
        plt.show()
    return result


if __name__ == "__main__":
    main()
