"""Desktop tests for the Romi simulator in Simulation/.

Run with the rest of the tests from the project folder:
    python -B -m unittest discover -s tests
"""

import hashlib
import math
import os
import sys
import unittest


PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SIM_ROOT = os.path.join(PROJECT_ROOT, "Simulation")
SOURCE_ROOT = os.path.join(PROJECT_ROOT, "Python Source Code Files")
if SIM_ROOT not in sys.path:
    sys.path.insert(0, SIM_ROOT)

import sim_config  # noqa: E402
import simulator  # noqa: E402
from track import get_track  # noqa: E402


def source_hashes():
    hashes = {}
    for name in sorted(os.listdir(SOURCE_ROOT)):
        path = os.path.join(SOURCE_ROOT, name)
        if os.path.isfile(path):
            with open(path, "rb") as file:
                hashes[name] = hashlib.sha256(file.read()).hexdigest()
    return hashes


class SimulationTests(unittest.TestCase):

    def test_track_matches_pdf_dimensions(self):
        track = get_track()
        self.assertAlmostEqual(track.width, 2.4)
        self.assertAlmostEqual(track.height, 0.9)
        darkness = track.darkness_at([(0.6, 0.8), (0.6, 0.6), (0.6, 0.7)])
        self.assertGreater(darkness[0], 0.9)   # top lane
        self.assertGreater(darkness[1], 0.9)   # lower lane, 200 mm below
        self.assertLess(darkness[2], 0.05)     # white between the lanes

    def test_motor_plant_comes_from_observer_matrices(self):
        sim = simulator.Simulation("straight", config=sim_config.build(REALISM="ideal"), echo=False)
        self.assertAlmostEqual(sim.plant["rad_s_per_volt"], 3.52, places=2)
        self.assertAlmostEqual(sim.plant["time_constant_s"], 0.0428, places=3)

    def test_main_py_tasks_are_scheduled_like_on_the_romi(self):
        sim = simulator.Simulation("line_follow", config=sim_config.build(REALISM="ideal"), echo=False)
        names = {task.name: (task.priority, task.period) for task in sim.tasks}
        self.assertEqual(names["Line/Outer Control"], (3, 20000))
        self.assertEqual(names["Left Motor Task"], (2, 20000))
        self.assertEqual(names["Right Motor Task"], (2, 20000))
        self.assertEqual(names["User Input Task"], (0, 1000))

    def test_ideal_line_follow_stays_on_the_tape(self):
        config = sim_config.build(REALISM="ideal")
        sim = simulator.Simulation("line_follow", {"distance": 0.8}, config=config, echo=False)
        summary = sim.run()["summary"]
        self.assertEqual(summary["outcome"], "mission finished")
        self.assertIsNone(summary["collision"])
        self.assertLess(summary["line_max_error_mm"], 5.0)
        self.assertAlmostEqual(summary["final_pose"]["y"], 0.8, delta=0.005)

    def test_ideal_straight_drive_has_no_drift(self):
        config = sim_config.build(REALISM="ideal")
        sim = simulator.Simulation("straight", {"distance": 0.5}, config=config, echo=False)
        result = sim.run()["summary"]["mission_result"]
        self.assertLess(abs(result["lateral_drift_mm"]), 1.0)
        self.assertLess(abs(result["heading_drift_deg"]), 0.5)

    def test_robot_heading_and_imu_agree(self):
        config = sim_config.build(REALISM="ideal")
        sim = simulator.Simulation("straight", config=config, echo=False)
        sim.run(0.1)                        # mission starts both wheels
        sim.mission_robot.drive(4.0, 8.0)   # then turn left (counter-clockwise)
        sim.run(1.0)
        heading_ccw = sim.physics.theta
        imu = sim.main["imu_sensor"]
        bno_heading, _, _ = imu.euler()     # BNO055 heading grows clockwise
        self.assertGreater(heading_ccw, 0.1)
        self.assertAlmostEqual(-heading_ccw % (2 * math.pi), bno_heading, delta=0.01)
        self.assertGreater(imu.yaw_rate(), 0.0)

    def test_ideal_full_track_returns_to_start_with_cup_in_circle(self):
        best_file = os.path.join(SIM_ROOT, "best_settings.json")
        if not os.path.exists(best_file):
            self.skipTest("no best_settings.json; run python Simulation/sim.py tune")
        import json
        with open(best_file, encoding="utf-8") as file:
            states = json.load(file)["states"]
        config = sim_config.build(REALISM="ideal")
        sim = simulator.Simulation("full_track", {"settings": states}, config=config, echo=False)
        summary = sim.run()["summary"]
        self.assertEqual(summary["outcome"], "mission finished")
        self.assertNotIn("FAILED", summary["mission_result"]["message"])
        self.assertLess(summary["mission_result"]["end_error_mm"], 40)
        self.assertLess(abs(summary["final_pose"]["heading_deg"]), 5)
        self.assertTrue(summary["cup"]["in_target_circle"])

    def test_wave_section_reaches_cp6(self):
        args = {"wave_speed": 8.0, "wave_kp": 3.0, "curve_gain": 0.35, "offset_limit": 3.0,
                "wave_turn_limit": 2.0}
        sim = simulator.Simulation("wave_section", args, config=sim_config.build(REALISM="ideal"),
                                   echo=False)
        summary = sim.run()["summary"]
        self.assertEqual(summary["outcome"], "mission finished")
        self.assertGreater(summary["mission_result"]["section_time_s"], 1.0)

    def test_towers_on_the_wave_are_solid(self):
        args = {"wave_speed": 6.0, "wave_kp": 2.0, "curve_gain": 0.0}   # cuts inside the peaks
        sim = simulator.Simulation("wave_section", args, config=sim_config.build(REALISM="ideal"),
                                   echo=False)
        summary = sim.run()["summary"]
        self.assertEqual(summary["collision"], "peg")

    def test_simulation_leaves_robot_code_and_modules_alone(self):
        before = source_hashes()
        saved = {name: sys.modules.get(name) for name in ("pyb", "utime", "time", "gc", "micropython")}
        sim = simulator.Simulation("line_follow", {"distance": 0.2},
                                   config=sim_config.build(REALISM="ideal"), echo=False)
        sim.run()
        self.assertEqual(before, source_hashes())
        for name, module in saved.items():
            self.assertIs(sys.modules.get(name), module)
        import time
        self.assertTrue(hasattr(time, "perf_counter"))


if __name__ == "__main__":
    unittest.main()
