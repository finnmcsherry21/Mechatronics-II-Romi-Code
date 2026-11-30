"""Simulator-only experiment: curve compensation inside YOUR LineController.

Nothing in "Python Source Code Files" is changed. This script builds patched
copies of NEWlinecontrol.py and NEWfinaltrack.py in memory, runs them in the
simulator, and reports what happens on the wave.

The proposed real-code change (shown in PATCHED_UPDATE_SETPOINTS below):
  * LineController keeps the IMU and gets three settings:
        curve_gain         0 = off (normal line following, as today)
        curve_offset_limit cap on the compensation, in sensor positions
        correction_limit   steering limit as a fraction of speed (yours: 0.9)
  * update_setpoints adds curve_gain * curvature to the line error, where
    curvature = gyro yaw rate / forward speed. That aims the sensor bar at the
    outside of each turn so the robot's centre follows the tape.
  * FinalTrack state 18 turns the compensation on and line-follows the whole
    wave and return to CP7 (until all white); state 27 turns it off.
    States 19-26 are no longer used.

Run from the repository folder:
    python Simulation/experiments/wave_curve_compensation.py
"""

import itertools
import math
import re
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

SIM_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SIM_DIR))

PATCHED_INIT_LINES = '''        self.line_sensor_array = line_sensor_array
        self.imu_sensor = imu_sensor
        self.curve_gain = 0.0            # 0 = off; sensor positions x metres
        self.curve_offset_limit = 3.0    # max compensation, sensor positions
        self.correction_limit = 0.9      # steering limit, fraction of speed
        self.wheel_radius = 0.035
'''

PATCHED_UPDATE_SETPOINTS = '''    def update_setpoints(self):
        current_time = time.ticks_us()
        elapsed_time = time.ticks_diff(current_time, self.previous_time) / 1_000_000
        self.previous_time = current_time

        # Curve compensation: aim the sensor bar at the outside of a turn so
        # the robot's centre (75 mm behind the bar) stays on the tape.
        error = self.line_error
        if self.curve_gain and self.imu_sensor is not None:
            left_velocity = self.left_motor_task.wheel_encoder.get_velocity()
            right_velocity = self.right_motor_task.wheel_encoder.get_velocity()
            forward_speed = max(0.05, self.wheel_radius * (left_velocity + right_velocity) / 2)
            curvature = self.imu_sensor.yaw_rate() / forward_speed
            offset = self.curve_gain * curvature
            offset = max(-self.curve_offset_limit, min(self.curve_offset_limit, offset))
            error += offset

        if self.line_integral_gain and elapsed_time > 0:
            self.line_integral += error * elapsed_time

        correction = self.line_proportional_gain * error + \\
            self.line_integral_gain * self.line_integral
        maximum_correction = self.correction_limit * abs(self.velocity_setpoint)
        correction = max(-maximum_correction, min(maximum_correction, correction))

        if self.line_integral_gain and abs(correction) >= maximum_correction:
            if (correction > 0 and error > 0) or \\
                    (correction < 0 and error < 0):
                self.line_integral -= error * elapsed_time

        self.left_velocity_setpoint = self.velocity_setpoint + correction
        self.right_velocity_setpoint = self.velocity_setpoint - correction

'''


def patched_linecontrol(source):
    old_init = "        self.line_sensor_array = line_sensor_array\n"
    if source.count(old_init) != 1:
        raise SystemExit("LineController.__init__ line not found")
    source = source.replace(old_init, PATCHED_INIT_LINES)
    start = source.index("    def update_setpoints(self):\n")
    end = source.index("    def run(self):", start)
    return source[:start] + PATCHED_UPDATE_SETPOINTS + source[end:]


def patched_finaltrack(source, speed, kp_line, curve_gain, offset_limit, wave_limit, samples):
    blocks = re.split(r"(?m)(^\s*elif self\.state == [0-9.]+:\n)", source)
    out = [blocks[0]]
    for header, body in zip(blocks[1::2], blocks[2::2]):
        number = re.search(r"== ([0-9.]+):", header).group(1)
        if number == "18":
            body = '''                # Wave and return to CP7: line follow with curve compensation
                # until all sensors detect white at the end of the CP7 line.
                speed = {speed}
                kp = 0.1875
                ki = 3.75
                kp_line = {kp_line}
                ki_line = 0.0
                threshold = 0.50
                consecutive_samples = {samples}
                self.line_controller.curve_gain = {curve_gain}
                self.line_controller.curve_offset_limit = {offset_limit}
                self.line_controller.correction_limit = {wave_limit}
                self.line_follow(speed, kp, ki, kp_line, ki_line)
                self.advance_if_complete(self.all_white(threshold, consecutive_samples), 27)

'''.format(speed=speed, kp_line=kp_line, curve_gain=curve_gain, offset_limit=offset_limit,
           wave_limit=wave_limit, samples=samples)
        elif number == "27":
            body = '''                self.line_controller.curve_gain = 0.0
                self.line_controller.correction_limit = 0.9
''' + body
        out += [header, body]
    return "".join(out)


def run_variant(case):
    speed, kp_line, curve_gain, offset_limit, wave_limit, samples, seed = case
    import importlib.machinery as machinery
    import sim_config
    import simulator
    from track import PEG_CENTERS_MM
    lc = patched_linecontrol((simulator.SOURCE_DIR / "NEWlinecontrol.py").read_text(encoding="utf-8"))
    ft = patched_finaltrack((simulator.SOURCE_DIR / "NEWfinaltrack.py").read_text(encoding="utf-8"),
                            speed, kp_line, curve_gain, offset_limit, wave_limit, samples)
    real_get_data = machinery.SourceFileLoader.get_data

    def get_data(loader, path):
        if path.endswith("NEWlinecontrol.py"):
            return lc.encode("utf-8")
        if path.endswith("NEWfinaltrack.py"):
            return ft.encode("utf-8")
        return real_get_data(loader, path)

    machinery.SourceFileLoader.get_data = get_data
    try:
        config = sim_config.build(SEED=seed, SIM={"include_user_task": False, "record_period_s": 0.02})
        result = simulator.Simulation("final_track", config=config, echo=False).run(150)
    finally:
        machinery.SourceFileLoader.get_data = real_get_data
    data = result["data"]
    states = data["final_track_state"]
    wave = [i for i in range(len(states)) if states[i] == 18]
    body = config["ROBOT"]["body_radius"]
    tower = config["TRACK"]["peg_radius"]
    gap = None
    if wave:
        gap = min(min(math.hypot(data["x"][i] - px / 1000, data["y"][i] - py / 1000) for i in wave)
                  for px, py in PEG_CENTERS_MM) - body - tower
    bar_error = max((data["cross_track"][i] for i in wave), default=0.0)
    summary = result["summary"]
    finished = summary["outcome"] == "mission finished" and summary["collision"] is None
    ended_well = finished and states[-1] == 28 and \
        math.hypot(summary["final_pose"]["x"] - 0.1, summary["final_pose"]["y"] - 0.8) < 0.04 and \
        abs(summary["final_pose"]["heading_deg"]) < 5
    return {"case": case, "outcome": summary["outcome"], "last_state": states[-1],
            "tower_mm": None if gap is None else round(gap * 1000, 1),
            "bar_error_mm": round(bar_error * 1000, 1), "time": round(summary["sim_time_s"], 1),
            "end": summary["final_pose"], "ended_well": ended_well,
            "cup": (summary.get("cup") or {}).get("in_target_circle")}


def main():
    seeds = (1, 2, 3, 4, 5)
    grid = list(itertools.product([8.8], [3.0], [0.3, 0.35], [3.0], [1.2], [3, 6, 10]))
    cases = [combo + (seed,) for combo in grid for seed in seeds]
    print("Simulating {} variants x {} robots...".format(len(grid), len(seeds)))
    with ProcessPoolExecutor(16) as pool:
        results = list(pool.map(run_variant, cases))
    rows = []
    for k, combo in enumerate(grid):
        group = results[k * len(seeds):(k + 1) * len(seeds)]
        through = [r for r in group if r["last_state"] > 18 or r["ended_well"]]
        gaps = [r["tower_mm"] for r in group if r["tower_mm"] is not None]
        rows.append((len(through), min(gaps) if gaps else -99, combo, group))
    rows.sort(key=lambda r: (-r[0], -r[1]))
    print("\nBest variants (wave = states 18, towers measured from the chassis edge):")
    for passed, gap, combo, group in rows[:10]:
        speed, kp_line, curve_gain, offset_limit, wave_limit, samples = combo
        print("  wave passed {}/{}  closest tower {:5.1f} mm  speed {} kp_line {} curve_gain {} "
              "offset_limit {} correction_limit {}".format(passed, len(seeds), gap, speed, kp_line,
                                                          curve_gain, offset_limit, wave_limit))
        for r in group:
            print("      robot {}: {:<26} last state {:<5} tower {} mm  bar off tape {} mm  {} s  "
                  "back at start facing right: {}".format(r["case"][-1], r["outcome"], r["last_state"],
                                                          r["tower_mm"], r["bar_error_mm"], r["time"],
                                                          r["ended_well"]))


if __name__ == "__main__":
    main()
