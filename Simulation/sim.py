"""The three simulator commands you need. Run from the repository folder:

    python Simulation/sim.py video   # save a real-time video of the full track
    python Simulation/sim.py live    # watch the full track live in a window
    python Simulation/sim.py tune    # find the fastest safe CP5->CP6 speed and gains

video and live use the values tune saved in Simulation/best_settings.json
(if that file exists). Any extra options are passed on, for example
    python Simulation/sim.py video --realism ideal
    python Simulation/sim.py tune --trials 5
"""

import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

BEST_FILE = HERE / "best_settings.json"


def tuned_arguments():
    """run_sim.py options that apply best_settings.json, if present."""
    if not BEST_FILE.exists():
        print("No best_settings.json yet; using sim_config.py values. Run 'sim.py tune' to create it.")
        return []
    import sim_config
    best = json.loads(BEST_FILE.read_text(encoding="utf-8"))
    gains = dict(sim_config.GAINS)
    gains.update(best.get("gains", {}))
    argv = ["--gains"] + [str(gains[k]) for k in ("velocity_kp", "velocity_ki", "line_kp", "line_ki")]
    for name, value in best.get("full_track_args", {}).items():
        argv += ["--arg", "{}={}".format(name, value)]
    print("Using tuned settings from best_settings.json: {}, velocity_kp={}, velocity_ki={}".format(
        ", ".join("{}={}".format(k, v) for k, v in best.get("full_track_args", {}).items()),
        gains["velocity_kp"], gains["velocity_ki"]))
    return argv


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if not argv or argv[0] not in ("video", "live", "tune"):
        print(__doc__)
        return
    command, extra = argv[0], argv[1:]
    if command == "tune":
        import tune
        return tune.main(extra)
    import run_sim
    base = ["--mission", "full_track", "--quiet"] + tuned_arguments()
    if command == "video":
        return run_sim.main(base + ["--video", "--no-plots"] + extra)
    return run_sim.main(base + ["--animate", "--live-only"] + extra)


if __name__ == "__main__":
    main()
