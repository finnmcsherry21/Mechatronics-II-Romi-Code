"""Scripted test drives for the simulator.

Each mission is a generator that runs as its own cotask task (priority 1,
20 ms, the same slot main.py gives FinalTrack). Missions only use the
objects your robot code already has (line_controller, the motor tasks, the
line sensor array, the IMU), so a sequence that works here can be moved
into NEWfinaltrack.py almost line for line.

Write a new mission by adding a generator function and listing it in
MISSIONS at the bottom. Use ``yield`` to give the other tasks a turn and
``yield from robot.wait(seconds)`` to pause.
"""

import math


class MissionRobot:
    """What a mission can reach. Mirrors the objects created in main.py."""

    def __init__(self, sim):
        self._sim = sim
        ns = sim.main
        self.line_controller = ns["line_controller"]
        self.left_motor_task = ns["left_motor_task"]
        self.right_motor_task = ns["right_motor_task"]
        self.line_sensor_array = ns["line_sensor_array"]
        self.imu_sensor = ns["imu_sensor"]
        self.user_interface = ns["user_interface"]
        self.ultrasonic = sim.ultrasonic
        self.wheel_radius = sim.config["ROBOT"]["wheel_radius"]
        self.time = sim.board.time
        self.state = "start"
        self.done = False
        self.result = {}

    # ---- robot-side helpers (all of these exist on the real Romi) ----------
    def distance(self):
        """Distance driven since the motor tasks were last started, from the encoders."""
        left = self.left_motor_task.wheel_encoder.get_position()
        right = self.right_motor_task.wheel_encoder.get_position()
        return self.wheel_radius * (left + right) / 2.0

    def start_line_following(self, speed):
        """Same calls TaskUser makes when you press L."""
        self.line_controller.enable(speed)
        self.left_motor_task.set_logging_enabled(False)
        self.right_motor_task.set_logging_enabled(False)
        self.left_motor_task.start(speed, continuous=True)
        self.right_motor_task.start(speed, continuous=True)

    def drive(self, left_speed, right_speed):
        """Open wheel-speed command without line following (rad/s)."""
        for task, speed in ((self.left_motor_task, left_speed), (self.right_motor_task, right_speed)):
            if task.running:
                task.set_setpoint(speed)
            else:
                task.set_logging_enabled(False)
                task.start(speed, continuous=True)

    def stop(self):
        self.line_controller.stop()

    def wait(self, seconds):
        start = self.time.ticks_ms()
        while self.time.ticks_diff(self.time.ticks_ms(), start) < seconds * 1000:
            yield

    def log(self, text):
        self._sim.board.log(text, source="mission")

    def finish(self, message, **results):
        self.result.update(results)
        self.result["message"] = message
        self.done = True
        self.state = "done"
        self.log("Mission finished: " + message)

    # ---- ground truth for reporting only (does not exist on the robot) -----
    def true_pose(self):
        p = self._sim.physics
        return p.x, p.y, p.theta


def _idle_forever():
    while True:
        yield


# =============================================================================
# Missions
# =============================================================================
def straight(robot, speed=10.0, distance=1.0):
    """Both wheels at the same setpoint, no line following. Shows drift."""
    robot.state = "drive straight"
    _, y0, th0 = robot.true_pose()
    robot.drive(speed, speed)
    while robot.distance() < distance:
        yield
    robot.stop()
    _, y1, th1 = robot.true_pose()
    robot.finish("drove {:.2f} m".format(robot.distance()),
                 lateral_drift_mm=(y1 - y0) * 1000,
                 heading_drift_deg=math.degrees(th1 - th0))
    yield from _idle_forever()


def line_follow(robot, speed=10.0, distance=1.0, lost_time=0.3):
    """Follow the line until a distance is reached or the line is lost."""
    robot.state = "line follow"
    robot.start_line_following(speed)
    lost_since = None
    while True:
        yield
        if not robot.line_controller.enabled:
            robot.finish("line controller stopped itself at {:.2f} m".format(robot.distance()))
            break
        if robot.distance() >= distance:
            robot.stop()
            robot.finish("reached {:.2f} m".format(distance))
            break
        if robot.line_sensor_array.line_detected():
            lost_since = None
        elif lost_since is None:
            lost_since = robot.time.ticks_ms()
        elif robot.time.ticks_diff(robot.time.ticks_ms(), lost_since) >= lost_time * 1000:
            robot.stop()
            robot.finish("line lost at {:.2f} m".format(robot.distance()))
            break
    yield from _idle_forever()


def lane_change(robot, speed=10.0, before=0.55, direction="right", after=0.6):
    """Follow the top lane, switch lanes with LaneSwitchController, keep following."""
    robot.state = "line follow (before switch)"
    robot.start_line_following(speed)
    while robot.distance() < before:
        yield
    turn = -1 if direction == "right" else 1
    robot.state = "lane switch"
    if not robot.line_controller.request_lane_switch(turn):
        robot.finish("lane switch request was refused")
        yield from _idle_forever()
    while robot.line_controller.lane_switch_active:
        yield
    switch = robot.line_controller.lane_switch_controller
    x, y, _ = robot.true_pose()
    robot.result["switch_estimate_m"] = abs(switch.lateral_position)
    robot.result["true_y_after_switch_m"] = y
    if not robot.line_controller.enabled:
        robot.finish("lane switch ended with the line controller stopped")
        yield from _idle_forever()
    robot.state = "line follow (after switch)"
    target = robot.distance() + after
    while robot.distance() < target and robot.line_controller.enabled:
        yield
    robot.stop()
    x, y, _ = robot.true_pose()
    robot.finish("finished at x={:.3f} m, y={:.3f} m".format(x, y), final_y_m=y)
    yield from _idle_forever()


def course_start(robot, speed=10.0, before=0.55, lost_time=0.25):
    """States 1-3 of your plan: follow, lane change right, follow until all white."""
    robot.state = "1 line follow"
    robot.start_line_following(speed)
    while robot.distance() < before:
        yield
    robot.state = "2 lane change"
    robot.line_controller.request_lane_switch(-1)
    while robot.line_controller.lane_switch_active:
        yield
    if not robot.line_controller.enabled:
        robot.finish("lane switch ended with the line controller stopped")
        yield from _idle_forever()
    robot.state = "3 line follow until white"
    lost_since = None
    while robot.line_controller.enabled:
        yield
        if robot.line_sensor_array.line_detected():
            lost_since = None
        elif lost_since is None:
            lost_since = robot.time.ticks_ms()
        elif robot.time.ticks_diff(robot.time.ticks_ms(), lost_since) >= lost_time * 1000:
            break
    robot.stop()
    x, y, th = robot.true_pose()
    robot.finish("stopped on white at x={:.3f} m, y={:.3f} m, heading {:.0f} deg".format(
        x, y, math.degrees(th)), final_x_m=x, final_y_m=y)
    yield from _idle_forever()


def final_track(robot):
    """Runs nothing itself: main.py's FinalTrack task drives the robot.

    This task only reports FinalTrack state changes and ends the mission
    when FinalTrack reaches state 20.
    """
    ft = robot._sim.main.get("final_track")
    last = None
    while True:
        state = getattr(ft, "state", None)
        robot.state = "FinalTrack state {}".format(state)
        if state != last:
            robot.log("FinalTrack state -> {}".format(state))
            last = state
        if state == 20 and not robot.done:
            robot.finish("FinalTrack reached state 20")
        yield


MISSIONS = {
    "straight": {"function": straight, "start": "CP0", "duration": 10.0},
    "line_follow": {"function": line_follow, "start": "CP0", "duration": 15.0},
    "lane_change": {"function": lane_change, "start": "CP0", "duration": 20.0},
    "course_start": {"function": course_start, "start": "CP0", "duration": 30.0},
    "final_track": {"function": final_track, "start": "CP0", "duration": 60.0},
}
