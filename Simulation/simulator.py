"""Software-in-the-loop Romi simulator.

The simulator runs your unmodified ``Python Source Code Files/main.py`` with
fake MicroPython hardware. main.py builds the motors, encoders, line sensor,
IMU, controllers, user interface and cotask task list exactly as it does on
the Romi; the simulator stops it right where it would enter the scheduler
loop and then runs that same task list against a physics model.

Nothing in ``Python Source Code Files`` is changed or written.
"""

import contextlib
import importlib
import io
import json
import math
import os
import random
import re
import sys
from pathlib import Path

import numpy as np

import sim_config
from fake_hardware import Board, SimUltrasonic, fake_modules, FAKE_MODULE_NAMES
from physics import RomiPhysics, Cup
from track import get_track
import missions as mission_library


SIM_DIR = Path(__file__).resolve().parent
PROJECT_DIR = SIM_DIR.parent
SOURCE_DIR = PROJECT_DIR / "Python Source Code Files"
MAIN_FILE = SOURCE_DIR / "main.py"
OUTPUT_DIR = SIM_DIR / "output"

_MISSING = object()


class _MainReachedScheduler(BaseException):
    """Raised in place of main.py's first pri_sched() call."""


def load_line_calibration():
    path = SOURCE_DIR / "NEWline_calibration.json"
    try:
        with open(path) as file:
            data = json.load(file)
        return {"black": data["black"], "white": data["white"]}
    except (OSError, KeyError, ValueError):
        return {"black": [2200.0] * 13, "white": [250.0] * 13}


def load_gains_file(path):
    with open(path) as file:
        return json.load(file)


class Simulation:

    def __init__(self, mission="line_follow", mission_args=None, config=None,
                 start=None, echo=True):
        self.config = config or sim_config.build()
        cfg = self.config
        if mission not in mission_library.MISSIONS:
            raise ValueError("Unknown mission {!r}. Choose from: {}".format(
                mission, ", ".join(mission_library.MISSIONS)))
        self.mission_name = mission
        self.mission_info = mission_library.MISSIONS[mission]
        self.mission_args = dict(mission_args or {})

        self.rng = random.Random(cfg["SEED"])
        self.start_pose = self._resolve_start(start or self.mission_info["start"])
        self.track = get_track(cfg["TRACK"], cfg["ROBOT"]["sensor_spot_sigma"])

        self.main = None
        self.modules = {}
        self.board = None
        self.physics = None
        self.samples = []
        self.stop_reason = None
        self.done_time = None
        self._notes = []
        self._build(echo)

    # ------------------------------------------------------------------ setup
    def _resolve_start(self, start):
        if isinstance(start, str):
            poses = self.config["START_POSES"]
            if start not in poses:
                raise ValueError("Unknown start {!r}. Choose from: {}".format(start, ", ".join(poses)))
            return poses[start]
        return tuple(start)

    def _plant_from_observer(self, observer_module):
        motor = self.config["MOTOR"]
        pole = motor["pole"] if motor["pole"] is not None else float(observer_module.Ao[0, 0])
        gain = motor["gain"] if motor["gain"] is not None else float(observer_module.Bo[0, 0])
        period = float(getattr(observer_module, "SAMPLE_PERIOD_S", 0.020))
        return pole, gain, period

    def _build(self, echo):
        cfg = self.config
        # The physics needs the motor plant, which lives in NEWobserver.py, so
        # build the board with a placeholder physics object first.
        self.physics = RomiPhysics(cfg["ROBOT"], cfg["MOTOR"], cfg["NOISE"], self.rng,
                                   self.start_pose, pole=0.6, gain=1.0)
        self.board = Board(cfg, self.track, self.physics, self.rng, load_line_calibration())
        self.board.echo_prints = False
        self._exec_main()

        pole, gain, period = self._plant_from_observer(self.modules["NEWobserver"])
        self.physics.__init__(cfg["ROBOT"], cfg["MOTOR"], cfg["NOISE"], self.rng,
                              self.start_pose, pole=pole, gain=gain, sample_period=period)
        # Zero the IMU heading at the start pose ("zero header at the very start").
        self.board.imu_boot_theta = self.physics.theta
        self.board.imu_boot_time = self.board.clock.seconds
        self.plant = {"pole": pole, "gain": gain, "period": period,
                      "time_constant_s": self.physics.motors["left"].time_constant,
                      "rad_s_per_volt": gain / (1 - pole)}

        ns = self.main
        ns["user_interface"].apply_gains(cfg["GAINS"])
        ns["user_interface"].set_observer_mode(cfg["CONTROL_MODE"])
        switch = ns["line_controller"].lane_switch_controller
        for name, value in cfg["LANE_SWITCH"].items():
            if value is not None and switch is not None:
                setattr(switch, name, value)
        self.ultrasonic = SimUltrasonic(self.board)
        self._map_ultrasonic_pins()
        cup = cfg["CUP"]
        self.cup = Cup(cup["x"], cup["y"], cup["radius"], cup.get("chassis_friction", 0.4)) \
            if cup["enabled"] else None
        if self.cup is not None:
            self.board.moving_circles.append(self.cup)

        if self.mission_name == "final_track":
            self._prepare_final_track()

        self._prepare_tasks()
        self.board.clock.listeners.append(self._watch)
        self.board.echo_prints = echo
        self.start_us = self.board.clock.now_us
        self.board.time_origin_us = self.start_us
        offset = self.start_us / 1_000_000
        self.board.events = [(t - offset, source, text) for t, source, text in self.board.events]
        self._next_record_us = self.start_us
        self.board.log("Simulation ready: mission '{}', start pose {}".format(
            self.mission_name, self.start_pose), source="sim")
        for note in self._notes:
            self.board.log(note, source="sim")

    def _exec_main(self):
        """Run main.py up to its scheduler loop with every hardware module faked."""
        robot_names = {path.stem for path in SOURCE_DIR.glob("*.py")} | {"cotask"}
        isolated = set(FAKE_MODULE_NAMES) | robot_names
        saved = {name: sys.modules.get(name, _MISSING) for name in isolated}
        old_cwd = os.getcwd()
        old_path = list(sys.path)
        old_bytecode = sys.dont_write_bytecode
        board = self.board
        try:
            for name in robot_names:
                sys.modules.pop(name, None)
            sys.modules.update(fake_modules(board))
            sys.path.insert(0, str(SOURCE_DIR))
            os.chdir(SOURCE_DIR)
            sys.dont_write_bytecode = True

            cotask = importlib.import_module("NEWcotask")
            sys.modules["cotask"] = cotask

            def stop_main_here():
                raise _MainReachedScheduler()
            cotask.task_list.pri_sched = stop_main_here

            source = MAIN_FILE.read_text(encoding="utf-8")
            if self.mission_name == "final_track":
                source, count = re.subn(r"^ENABLE_FINAL_TRACK\s*=\s*\w+", "ENABLE_FINAL_TRACK = True",
                                        source, flags=re.M)
                self._final_track_flag_found = bool(count)
                # main.py still has placeholder ultrasonic pins; give the
                # in-memory copy stand-in pins so FinalTrack can use the sensor.
                if 'trigger_pin="PINHERE"' in source or 'echo_pin="PINHERE"' in source:
                    source = source.replace('trigger_pin="PINHERE"', 'trigger_pin="SIM_TRIG"')
                    source = source.replace('echo_pin="PINHERE"', 'echo_pin="SIM_ECHO"')
                    self._notes.append("Sim note: main.py still has PINHERE for the ultrasonic pins; "
                                       "the simulator used stand-in pins. Set real pins before running on the Romi.")
            namespace = {"__name__": "__romi_main__", "__file__": str(MAIN_FILE),
                         "print": board.robot_print}
            captured = io.StringIO()
            try:
                with contextlib.redirect_stdout(captured):
                    exec(compile(source, str(MAIN_FILE), "exec"), namespace)
            except _MainReachedScheduler:
                pass
            else:
                raise RuntimeError("main.py ended without starting the cotask scheduler")
            for line in captured.getvalue().splitlines():
                if line.strip():
                    board.log(line, source="setup")
            del cotask.task_list.pri_sched
            self.modules = {name: sys.modules[name] for name in robot_names
                            if name in sys.modules and name != "cotask"}
            self.modules["cotask"] = cotask
            self.main = namespace
        finally:
            for name, module in saved.items():
                if module is _MISSING:
                    sys.modules.pop(name, None)
                else:
                    sys.modules[name] = module
            sys.path[:] = old_path
            os.chdir(old_cwd)
            sys.dont_write_bytecode = old_bytecode
        for module in self.modules.values():
            module.print = board.robot_print

    def _map_ultrasonic_pins(self):
        """Use the trigger/echo pins main.py gives its ultrasonic sensor, if any."""
        sensor = self.main.get("ultrasonic_sensor")
        wiring = self.board.wiring
        for key, attribute in (("ultrasonic_trig_pin", "trigger_pin"), ("ultrasonic_echo_pin", "echo_pin")):
            pin = getattr(sensor, attribute, None)
            if wiring.get(key) is None and pin is not None:
                wiring[key] = pin if isinstance(pin, str) else getattr(pin, "name", str(pin))

    def _prepare_final_track(self):
        ns = self.main
        ft = ns.get("final_track")
        cotask = self.modules["cotask"]
        if ft is None:
            ft = self.modules["NEWfinaltrack"].FinalTrack()
            ns["final_track"] = ft
            cotask.task_list.append(cotask.Task(ft.run(), name="Final Track Task",
                                                priority=1, period=20, profile=True))
        attached = []
        for name in ("line_controller", "left_motor_task", "right_motor_task",
                     "line_sensor_array", "imu_sensor"):
            if getattr(ft, name, None) is None:
                setattr(ft, name, ns[name])
                attached.append(name)
        if attached:
            self._notes.append("Sim note: FinalTrack() has no {} of its own, so the simulator attached "
                           "main.py's objects to it. On the Romi you must pass these in yourself."
                           .format(", ".join(attached)))
        self.board.press_button(self.board.clock.seconds + self.config["SIM"]["button_press_s"])

    def _prepare_tasks(self):
        cotask = self.modules["cotask"]
        self.task_list = cotask.task_list
        self.mission_robot = mission_library.MissionRobot(self)
        mission_gen = self.mission_info["function"](self.mission_robot, **self.mission_args)
        self.task_list.append(cotask.Task(mission_gen, name="Mission", priority=1,
                                          period=20, profile=True))
        costs = self.config["NOISE"].get("task_cost_us", {})
        include_user = self.config["SIM"]["include_user_task"]
        for bucket in self.task_list.pri_list:
            tasks = bucket[2:]
            if not include_user:
                tasks = [t for t in tasks if t.name != "User Input Task"]
            for task in tasks:
                task._run_gen = self._charged(task._run_gen, costs.get(task.name, 0))
            bucket[2:] = tasks
            bucket[1] = 2
        self.task_list.pri_list = [b for b in self.task_list.pri_list if len(b) > 2]
        self.tasks = [t for b in self.task_list.pri_list for t in b[2:]]

    def _charged(self, generator, cost_us):
        clock = self.board.clock
        while True:
            next(generator)
            self._ran = True
            if cost_us:
                clock.advance_us(cost_us)
            yield

    # ------------------------------------------------------------------ running
    def _watch(self, dt):
        physics = self.physics
        if self.cup is not None:
            self.cup.push_from(physics.x, physics.y, physics.body_radius)
        if physics.blocked_by is None:
            hit = self.track.collision(physics.x, physics.y, physics.body_radius)
            if hit:
                physics.blocked_by = hit
                note = " (knocked over a tower)" if hit == "peg" else ""
                self.board.log("COLLISION with {} at x={:.3f}, y={:.3f}{}".format(
                    hit, physics.x, physics.y, note), source="sim")
                if self.config["SIM"]["stop_on_collision"]:
                    self.stop_reason = self.stop_reason or "collision with " + hit
        if not self.track.on_mat(physics.x, physics.y) and self.stop_reason is None:
            self.board.log("Robot centre left the mat at x={:.3f}, y={:.3f}".format(
                physics.x, physics.y), source="sim")
            self.stop_reason = "left the mat"
        if self.board.clock.now_us >= self._next_record_us:
            self._next_record_us += int(self.config["SIM"]["record_period_s"] * 1_000_000)
            self._record()

    def _record(self):
        ns = self.main
        p = self.physics
        board = self.board
        lc = ns["line_controller"]
        lm, rm = ns["left_motor_task"], ns["right_motor_task"]
        switch = lc.lane_switch_controller
        bar = p.body_point(self.config["ROBOT"]["sensor_forward"], 0.0)
        cross, tape = self.track.nearest_tape(bar)
        darkness = board.sensor_darkness()
        sample = {
            "t": (board.clock.now_us - self.start_us) / 1e6,
            "x": p.x, "y": p.y, "theta": p.theta, "v": p.v, "yaw_rate": p.yaw_rate,
            "omega_left": p.motors["left"].omega, "omega_right": p.motors["right"].omega,
            "meas_left": lm.wheel_encoder.get_velocity(), "meas_right": rm.wheel_encoder.get_velocity(),
            "setpoint_left": lm.velocity_setpoint, "setpoint_right": rm.velocity_setpoint,
            "volt_left": lm.input_voltage if lm.running else 0.0,
            "volt_right": rm.input_voltage if rm.running else 0.0,
            "line_enabled": float(lc.enabled), "line_error": lc.line_error,
            "lane_switch_active": float(lc.lane_switch_active),
            "lane_lateral_estimate": abs(switch.lateral_position) if switch else 0.0,
            "imu_heading": board.imu_heading(),
            "cross_track": cross, "max_darkness": float(np.max(darkness)),
            "bar_x": bar[0], "bar_y": bar[1],
        }
        for i, value in enumerate(darkness):
            sample["sensor_{}".format(i + 1)] = float(value)
        if len(self.samples) % 5 == 0:
            d = board.ultrasonic_distance(with_noise=False)
            sample["ultrasonic"] = float("nan") if d is None else d
        else:
            sample["ultrasonic"] = self.samples[-1]["ultrasonic"] if self.samples else float("nan")
        sample["mission_state"] = self.mission_robot.state
        ft = ns.get("final_track")
        sample["final_track_state"] = getattr(ft, "state", -1) if ft is not None else -1
        sample["cup_x"] = self.cup.x if self.cup is not None else float("nan")
        sample["cup_y"] = self.cup.y if self.cup is not None else float("nan")
        sample["_tape"] = tape
        self.samples.append(sample)

    def run(self, duration_s=None):
        duration_s = duration_s or self.mission_info["duration"]
        if self.stop_reason and self.stop_reason.startswith("time limit"):
            self.stop_reason = None   # run() can be called again to continue
        clock = self.board.clock
        end_us = clock.now_us + int(duration_s * 1_000_000)
        settle_us = int(self.config["SIM"]["settle_after_done_s"] * 1_000_000)
        periodic = [t for t in self.tasks if t.period is not None]
        while clock.now_us < end_us and self.stop_reason is None:
            self._ran = False
            try:
                self.task_list.pri_sched()
            except Exception as error:   # the Romi would crash here; main.py stops the motors
                self.board.log("Robot code raised {}: {}".format(type(error).__name__, error), source="sim")
                self.stop_reason = "robot code error: {}: {}".format(type(error).__name__, error)
                break
            if not self._ran:
                next_due = min(t._next_run for t in periodic)
                clock.advance_us(max(1, next_due - clock.now_us))
            if self.mission_robot.done:
                if self.done_time is None:
                    self.done_time = clock.now_us
                elif clock.now_us - self.done_time >= settle_us:
                    self.stop_reason = "mission finished"
        if self.stop_reason is None:
            self.stop_reason = "time limit ({:.0f} s)".format(duration_s)
        self.board.log("Simulation stopped: " + self.stop_reason, source="sim")
        return self.result()

    # ------------------------------------------------------------------ results
    def arrays(self):
        if not self.samples:
            return {}
        keys = [k for k in self.samples[0] if not k.startswith("_") and k != "mission_state"]
        data = {k: np.array([s[k] for s in self.samples], dtype=float) for k in keys}
        data["mission_state"] = [s["mission_state"] for s in self.samples]
        return data

    def result(self):
        data = self.arrays()
        summary = {
            "mission": self.mission_name,
            "outcome": self.stop_reason,
            "mission_result": dict(self.mission_robot.result),
            "seed": self.config["SEED"],
            "realism": self.config["REALISM"],
            "gains": dict(self.config["GAINS"]),
            "plant": self.plant,
        }
        if data:
            following = (data["line_enabled"] > 0) & (data["lane_switch_active"] == 0)
            near = following & (data["cross_track"] < 0.05)
            summary.update({
                "sim_time_s": float(data["t"][-1]),
                "distance_m": float(self.physics.distance),
                "final_pose": {"x": float(data["x"][-1]), "y": float(data["y"][-1]),
                               "heading_deg": float((math.degrees(data["theta"][-1]) + 180) % 360 - 180)},
                "line_rms_error_mm": float(np.sqrt(np.mean(data["cross_track"][near] ** 2)) * 1000)
                if np.any(near) else None,
                "line_max_error_mm": float(np.max(data["cross_track"][near]) * 1000)
                if np.any(near) else None,
                "time_off_line_s": float(np.sum(following & (data["max_darkness"] < 0.3)) *
                                         self.config["SIM"]["record_period_s"]),
                "max_voltage_v": float(max(np.max(np.abs(data["volt_left"])),
                                           np.max(np.abs(data["volt_right"])))),
            })
        summary["collision"] = self.physics.blocked_by
        if self.cup is not None and self.cup.touched:
            cup = self.config["CUP"]
            miss = math.hypot(self.cup.x - cup["target_x"], self.cup.y - cup["target_y"])
            summary["cup"] = {"x": round(self.cup.x, 4), "y": round(self.cup.y, 4),
                              "from_target_mm": round(miss * 1000, 1),
                              "in_target_circle": miss <= cup["target_radius"]}
        return {"summary": summary, "data": data, "events": list(self.board.events),
                "track": self.track, "config": self.config, "start_pose": self.start_pose}


def save_result(result, folder):
    """Write samples.csv, events.txt and summary.json into *folder*."""
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    data = result["data"]
    keys = [k for k in data if k != "mission_state"]
    with open(folder / "samples.csv", "w", encoding="utf-8") as file:
        file.write(",".join(keys + ["mission_state"]) + "\n")
        for i in range(len(data["t"])):
            row = ["{:.6g}".format(data[k][i]) for k in keys]
            file.write(",".join(row + ['"{}"'.format(data["mission_state"][i])]) + "\n")
    with open(folder / "events.txt", "w", encoding="utf-8") as file:
        for t, source, text in result["events"]:
            file.write("{:8.3f}  {:<7} {}\n".format(t, source, text))
    with open(folder / "summary.json", "w", encoding="utf-8") as file:
        json.dump(result["summary"], file, indent=2, default=str)
    return folder
