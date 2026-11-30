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

    # ---- heading and sensing (robot-side) --------------------------------
    def zero_heading(self):
        """Remember the current BNO055 heading as 0 (the start direction, facing right)."""
        self._heading_zero = self.imu_sensor.euler()[0]

    def heading(self):
        """Clockwise heading in radians since zero_heading(), wrapped to -pi..pi.

        0 = right (+x), 90 deg = down the page, 180 = left, -90 = up the page.
        """
        return _wrap(self.imu_sensor.euler()[0] - getattr(self, "_heading_zero", 0.0))

    def heading_error(self, target_deg):
        """Clockwise turn (rad) still needed to face *target_deg*."""
        return _wrap(math.radians(target_deg) - self.heading())

    def tape_strength(self):
        """Darkest normalized line-sensor reading (0 white .. 1 black tape).

        Thin printed lines (the 1 mm garage grid) only reach about 0.25, so a
        threshold of 0.5 separates real tape from the grid.
        """
        if not self.line_sensor_array.emitters_enabled:
            self.line_sensor_array.enable_emitters()
        values = self.line_sensor_array.normalize_values(self.line_sensor_array.read_sensors())
        return 0.0 if values is None else max(values)

    def tape_ahead(self, strength=0.6, max_offset=2.5):
        """True if tape is under the middle of the bar (centroid within *max_offset* sensors)."""
        if not self.line_sensor_array.emitters_enabled:
            self.line_sensor_array.enable_emitters()
        sensors = self.line_sensor_array
        values = sensors.normalize_values(sensors.read_sensors())
        if values is None or max(values) < strength:
            return False
        centroid = sensors.find_centroid(values)
        return centroid is not None and abs(centroid - sensors.center_sensor) <= max_offset

    def black_count(self, threshold=0.5):
        """How many of the 13 sensors see tape (normalized reading above *threshold*)."""
        if not self.line_sensor_array.emitters_enabled:
            self.line_sensor_array.enable_emitters()
        values = self.line_sensor_array.normalize_values(self.line_sensor_array.read_sensors())
        return 0 if values is None else sum(1 for v in values if v > threshold)

    # ---- motion primitives (robot-side) ----------------------------------
    def tight_line_step(self, speed, kp, max_ratio=1.2, curve_gain=0.0, offset_limit=5.0):
        """One update of a line follower that can turn harder than LineController.

        LineController limits its correction to 0.5 * speed, which caps the
        turn radius at about 14 cm. This uses the same centroid from
        LineSensorArray but allows up to *max_ratio* * speed, and keeps
        turning toward the last known line position if the line is lost.
        curve_gain aims the bar at the outside of a turn so the robot's centre,
        not just the bar, follows the tape. The bar sits L ahead of the axle,
        so on a curve of curvature k the centre cuts inside by about L^2 k / 2.
        The offset is curve_gain * k sensor positions, with k = yaw rate /
        forward speed from the gyro and encoders (L^2 / 2 / pitch = 0.7 for
        this robot cancels the cut exactly). It is capped at offset_limit
        positions so the outer sensors keep seeing the tape.
        Returns the darkest normalized reading (same meaning as tape_strength).
        """
        self.line_controller.disable()
        sensors = self.line_sensor_array
        if not sensors.emitters_enabled:
            sensors.enable_emitters()
        values = sensors.normalize_values(sensors.read_sensors())
        if values is None:
            return 0.0
        centroid = sensors.find_centroid(values)
        if centroid is not None:
            self._tight_error = centroid - sensors.center_sensor
        error = getattr(self, "_tight_error", 0.0)
        if curve_gain:
            left = self.left_motor_task.wheel_encoder.get_velocity()
            right = self.right_motor_task.wheel_encoder.get_velocity()
            forward = max(0.05, self.wheel_radius * (left + right) / 2.0)   # m/s
            curvature = self.imu_sensor.yaw_rate() / forward                  # 1/m, + = left
            error += _clamp(curve_gain * curvature, offset_limit)
        turn = _clamp(kp * error, max_ratio * abs(speed))
        self.drive(speed + turn, speed - turn)
        return max(values)

    def use_gains(self, settings):
        """Apply a state's motor PI and line gains (only when they change,
        because set_gains also clears the integrators)."""
        kp, ki = settings.get("velocity_kp"), settings.get("velocity_ki")
        if kp is not None and ki is not None:
            for task in (self.left_motor_task, self.right_motor_task):
                vc = task.velocity_controller
                if vc.proportional_gain != float(kp) or vc.integral_gain != float(ki):
                    task.set_gains(kp, ki)
        lkp, lki = settings.get("line_kp"), settings.get("line_ki")
        if lkp is not None and lki is not None:
            lc = self.line_controller
            if lc.line_proportional_gain != float(lkp) or lc.line_integral_gain != float(lki):
                lc.set_gains(lkp, lki)

    def follow_line(self, speed):
        """Start or resume line following without restarting running motors."""
        if self.left_motor_task.running and self.right_motor_task.running:
            self.line_controller.enable(speed)
        else:
            self.start_line_following(speed)

    def halt(self, settle_s=0.25):
        """Stop line following, command 0 rad/s, and let the robot settle."""
        self.line_controller.disable()
        self.drive(0.0, 0.0)
        yield from self.wait(settle_s)

    def drive_straight(self, distance, speed, heading_deg, heading_gain=6.0, until=None):
        """Drive *distance* m (negative = reverse) while holding an IMU heading."""
        self.line_controller.disable()
        start = self.distance()
        direction = 1.0 if distance >= 0 else -1.0
        limit = 0.5 * abs(speed)
        while direction * (self.distance() - start) < abs(distance):
            turn = _clamp(heading_gain * self.heading_error(heading_deg), limit)
            forward = direction * abs(speed)
            self.drive(forward + turn, forward - turn)
            yield
            if until is not None and until():
                break

    def rotate_to(self, heading_deg, max_speed=4.0, min_speed=1.2, gain=8.0, tolerance_deg=1.0):
        """Spin in place (wheels opposite) to an IMU heading."""
        self.line_controller.disable()
        settled = 0
        while settled < 5:
            error = self.heading_error(heading_deg)
            if abs(error) < math.radians(tolerance_deg):
                settled += 1
                self.drive(0.0, 0.0)
            else:
                settled = 0
                spin = _clamp(gain * error, max_speed)
                if abs(spin) < min_speed:
                    spin = math.copysign(min_speed, spin)
                self.drive(spin, -spin)          # positive spin = clockwise
            yield

    def reverse_arc(self, radius, speed, end_heading_deg, center_on_left=True):
        """Back up along an arc of *radius* m until the IMU heading reaches *end_heading_deg*."""
        self.line_controller.disable()
        half_track = self._sim.config["ROBOT"]["track_width"] / 2.0
        inner = -abs(speed) * (radius - half_track) / radius
        outer = -abs(speed) * (radius + half_track) / radius
        left, right = (inner, outer) if center_on_left else (outer, inner)
        start_sign = math.copysign(1.0, self.heading_error(end_heading_deg))
        while True:
            error = self.heading_error(end_heading_deg)
            if abs(error) < math.radians(1.0) or math.copysign(1.0, error) != start_sign:
                break
            self.drive(left, right)
            yield

    def approach_wall(self, stop_distance, speed, heading_deg, slow_zone=0.15,
                      min_speed=1.5, heading_gain=6.0):
        """Drive toward a wall, slowing down, until the ultrasonic reads *stop_distance* m."""
        self.line_controller.disable()
        while True:
            reading = self.ultrasonic.distance_m()
            if reading is not None and reading <= stop_distance:
                break
            if reading is None:
                forward = speed
            else:
                forward = max(min_speed, min(speed, speed * (reading - stop_distance) / slow_zone))
            turn = _clamp(heading_gain * self.heading_error(heading_deg), 0.5 * forward)
            self.drive(forward + turn, forward - turn)
            yield
        self.result["ultrasonic_at_stop_m"] = reading

    def abort(self, message):
        self.stop()
        self.finish("FAILED: " + message)
        yield from _idle_forever()

    # ---- ground truth for reporting only (does not exist on the robot) -----
    def true_pose(self):
        p = self._sim.physics
        return p.x, p.y, p.theta


def _wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def _clamp(value, limit):
    return max(-limit, min(limit, value))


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


END_STATES = (20, 28)   # the original plan ended at 20; the current NEWfinaltrack.py ends at 28


def final_track(robot):
    """Runs nothing itself: main.py's FinalTrack task drives the robot.

    This task only reports FinalTrack state changes and ends the mission
    when FinalTrack reaches an end state (END_STATES).
    """
    ft = robot._sim.main.get("final_track")
    last = None
    while True:
        state = getattr(ft, "state", None)
        robot.state = "FinalTrack state {}".format(state)
        if state != last:
            robot.log("FinalTrack state -> {}".format(state))
            last = state
        if state in END_STATES and not robot.done:
            robot.finish("FinalTrack reached its end state {}".format(state))
        yield


_VEL = {"velocity_kp": 0.1875, "velocity_ki": 3.75}

# Speed and gains for every full_track state. tune.py finds better values and
# saves them in best_settings.json; sim.py video/live pass them in as
# full_track(settings=...). Units:
#   speed, creep_speed, spin_speed  wheel speed in rad/s (x 0.035 = m/s)
#   velocity_kp / velocity_ki       motor PI gains, V per rad/s and V per rad
#   line_kp / line_ki               LineController gains, rad/s per sensor index
#   yaw_rate_gain                   LaneSwitchController yaw-rate gain
#   departure_yaw_rate              lane-switch turn rate, rad/s
#   heading_gain                    IMU heading-hold gain, rad/s per rad
#   wave_kp / turn_limit            tight wave follower gain and steering limit
#   curve_gain / offset_limit       wave curve compensation (sensor index x m) and its cap (sensor indices)
FULL_TRACK_STATES = {
    "1 follow top lane": dict(_VEL, speed=10.0, line_kp=1.0, line_ki=0.0),
    "2 lane switch right": dict(_VEL, speed=10.0, yaw_rate_gain=8.0, departure_yaw_rate=0.35),
    "3 follow to the garage": dict(_VEL, speed=10.0, line_kp=1.0, line_ki=0.0),
    "4 drive into garage": dict(_VEL, speed=6.0, heading_gain=6.0),
    "5 turn toward wall": dict(_VEL, spin_speed=4.0),
    "6 ultrasonic approach": dict(_VEL, speed=6.0, heading_gain=6.0),
    "7 turn down": dict(_VEL, spin_speed=4.0),
    "8 follow down to the cross": dict(_VEL, speed=6.0, creep_speed=3.6, line_kp=1.0, line_ki=0.0),
    "9 turn right, push cup": dict(_VEL, spin_speed=4.0, speed=5.0, heading_gain=6.0),
    "10 back up to the cross": dict(_VEL, speed=5.0, spin_speed=4.0, heading_gain=6.0),
    "11 follow down to CP3": dict(_VEL, speed=6.0, line_kp=1.0, line_ki=0.0),
    "12 bottom line + one loop": dict(_VEL, speed=10.0, line_kp=1.0, line_ki=0.0, spin_speed=4.0),
    "13 cross the gap to CP5": dict(_VEL, speed=6.0, heading_gain=6.0),
    "14 wave and return to CP7": dict(_VEL, speed=5.0, wave_kp=3.0, turn_limit=2.0,
                                      curve_gain=0.4, offset_limit=5.0),
    "15 reverse to the cusp": dict(_VEL, speed=5.0, heading_gain=6.0),
    "16 reverse up the spur": dict(_VEL, speed=5.0),
    "17 reverse into the start box": dict(_VEL, speed=5.0, heading_gain=6.0),
    "18 face right": dict(_VEL, spin_speed=4.0),
}


def full_track_settings(overrides=None):
    """FULL_TRACK_STATES with any per-state overrides merged in."""
    settings = {name: dict(values) for name, values in FULL_TRACK_STATES.items()}
    for name, values in (overrides or {}).items():
        if name not in settings:
            raise ValueError("Unknown full_track state {!r}".format(name))
        settings[name].update(values)
    return settings


def full_track(robot, settings=None, lane_before=0.2, garage_entry=0.17, wall_stop=0.05,
               cross_follow=0.08, sensor_forward=0.075, cup_push=0.36, cp3_distance=0.10,
               loop_turn_deg=355.0, gap_max=0.3, cusp_back=0.05, spur_radius=0.2,
               final_back=0.10, wave_with_line_controller=False):
    """The whole course, starting at CP0 facing right.

    *settings* maps state name -> speed/gains (see FULL_TRACK_STATES). The
    other arguments are track distances. Headings are clockwise degrees from
    the start direction: 0 = right, 90 = down, 180 = left, -90 = up.
    """
    lc = robot.line_controller
    states = full_track_settings(settings)

    def enter(name):
        robot.state = name
        p = states[name]
        robot.use_gains(p)
        return p

    robot.zero_heading()

    p = enter("1 follow top lane")
    robot.start_line_following(p["speed"])
    start = robot.distance()
    while robot.distance() - start < lane_before:
        yield

    p = enter("2 lane switch right")
    lc.lane_switch_controller.yaw_rate_gain = p["yaw_rate_gain"]
    lc.lane_switch_controller.departure_yaw_rate = p["departure_yaw_rate"]
    lc.set_velocity_setpoint(p["speed"])
    if not lc.request_lane_switch(-1):
        yield from robot.abort("lane switch request refused")
    while lc.lane_switch_active:
        yield
    if not lc.enabled:
        yield from robot.abort("lane switch did not reach the lower lane")

    p = enter("3 follow to the garage")
    robot.follow_line(p["speed"])
    lost = 0
    while True:
        yield
        if not lc.enabled:
            yield from robot.abort("line controller stopped before the garage")
        if math.degrees(robot.heading()) > 60:          # on the arc heading down
            lost = lost + 1 if robot.tape_strength() < 0.5 else 0
            if lost >= 2:
                break

    p = enter("4 drive into garage")
    yield from robot.drive_straight(garage_entry, p["speed"], 90, p["heading_gain"])
    yield from robot.halt()
    p = enter("5 turn toward wall")
    yield from robot.rotate_to(180, max_speed=p["spin_speed"])

    p = enter("6 ultrasonic approach")
    yield from robot.approach_wall(wall_stop, p["speed"], 180, heading_gain=p["heading_gain"])
    yield from robot.halt()
    x, _, _ = robot.true_pose()
    robot.result["wall_gap_mm"] = round((x - robot._sim.config["ROBOT"]["body_radius"] - 1.6625) * 1000, 1)

    p = enter("7 turn down")
    yield from robot.rotate_to(90, max_speed=p["spin_speed"])
    p = enter("8 follow down to the cross")
    robot.follow_line(p["speed"])
    start = robot.distance()
    while robot.distance() - start < cross_follow:
        yield
        if not lc.enabled:
            yield from robot.abort("line controller stopped on the vertical line")
    # Finish on heading hold so the solid-black stop in LineSensorArray does
    # not fire. When the whole bar sees the cross line, the bar is on it;
    # then roll the axle forward onto it.
    yield from robot.drive_straight(0.4, p["creep_speed"], 90, until=lambda: robot.black_count() >= 11)
    yield from robot.drive_straight(sensor_forward, p["creep_speed"], 90)
    yield from robot.halt()

    p = enter("9 turn right, push cup")
    yield from robot.rotate_to(0, max_speed=p["spin_speed"])
    yield from robot.drive_straight(cup_push, p["speed"], 0, p["heading_gain"])
    yield from robot.halt()
    p = enter("10 back up to the cross")
    yield from robot.drive_straight(-cup_push, p["speed"], 0, p["heading_gain"])
    yield from robot.halt()
    yield from robot.rotate_to(90, max_speed=p["spin_speed"])

    p = enter("11 follow down to CP3")
    robot.follow_line(p["speed"])
    start = robot.distance()
    while robot.distance() - start < cp3_distance:
        yield
    yield from robot.halt()

    p = enter("12 bottom line + one loop")
    yield from robot.rotate_to(180, max_speed=p["spin_speed"])
    robot.follow_line(p["speed"])
    turned, previous = 0.0, robot.heading()
    while turned < math.radians(loop_turn_deg):
        yield
        if not lc.enabled:
            yield from robot.abort("line controller stopped on the loop")
        heading = robot.heading()
        turned += _wrap(heading - previous)
        previous = heading

    p = enter("13 cross the gap to CP5")
    start = robot.distance()
    yield from robot.drive_straight(
        gap_max, p["speed"], 180, p["heading_gain"],
        until=lambda: robot.distance() - start > 0.05 and robot.tape_ahead())

    p = enter("14 wave and return to CP7")
    # wave_with_line_controller=True uses your LineController here. Its 50 %
    # correction limit cannot make the wave's ~8 cm radius peaks.
    if wave_with_line_controller:
        robot.follow_line(p["speed"])
    lost = 0
    turned, previous = 0.0, robot.heading()
    while True:
        yield
        heading = robot.heading()
        turned += _wrap(heading - previous)
        previous = heading
        if abs(turned) > math.radians(540):
            yield from robot.abort("spun more than 1.5 turns on the wave/return (picked up the wrong line?)")
        if wave_with_line_controller:
            if not lc.enabled:
                yield from robot.abort("line controller stopped on the wave/return")
            strength = robot.tape_strength() if abs(math.degrees(robot.heading())) < 30 else 1.0
        else:
            strength = robot.tight_line_step(p["speed"], p["wave_kp"], p["turn_limit"],
                                             p["curve_gain"], p["offset_limit"])
        if abs(math.degrees(robot.heading())) < 30:       # final straight, facing right
            lost = lost + 1 if strength < 0.5 else 0
            if lost >= 2:
                break
    yield from robot.halt()

    p = enter("15 reverse to the cusp")
    yield from robot.drive_straight(-cusp_back, p["speed"], 0, p["heading_gain"])
    p = enter("16 reverse up the spur")
    yield from robot.reverse_arc(spur_radius, p["speed"], 90, center_on_left=True)
    p = enter("17 reverse into the start box")
    yield from robot.drive_straight(-final_back, p["speed"], 90, p["heading_gain"])
    yield from robot.halt()
    p = enter("18 face right")
    yield from robot.rotate_to(0, max_speed=p["spin_speed"])
    yield from robot.halt()
    x, y, th = robot.true_pose()
    start_x, start_y = robot._sim.config["START_POSES"]["CP0"][:2]
    robot.finish("back at start: {:.0f} mm from CP0, facing {:.1f} deg".format(
        math.hypot(x - start_x, y - start_y) * 1000, math.degrees(_wrap(th))),
        end_error_mm=round(math.hypot(x - start_x, y - start_y) * 1000, 1))
    yield from _idle_forever()


def wave_section(robot, wave_speed=6.0, wave_kp=2.0, wave_turn_limit=1.2, curve_gain=0.0,
                 offset_limit=5.0, finish_x=0.2):
    """CP5 to CP6 only (the wave), timed. Used by tune.py to pick speeds and gains.

    Starts at CP5 facing left and uses the same line follower full_track uses
    on the wave. Finishes when the robot centre passes CP6 (x <= finish_x).
    """
    robot.zero_heading()
    robot.state = "wave CP5 -> CP6"
    start_ms = robot.time.ticks_ms()
    while True:
        robot.tight_line_step(wave_speed, wave_kp, wave_turn_limit, curve_gain, offset_limit)
        yield
        x, _, _ = robot.true_pose()
        if x <= finish_x:
            elapsed = robot.time.ticks_diff(robot.time.ticks_ms(), start_ms) / 1000.0
            robot.stop()
            robot.finish("reached CP6 in {:.2f} s".format(elapsed), section_time_s=elapsed)
            break
    yield from _idle_forever()


MISSIONS = {
    "wave_section": {"function": wave_section, "start": "CP5", "duration": 30.0},
    "full_track": {"function": full_track, "start": "CP0", "duration": 150.0},
    "straight": {"function": straight, "start": "CP0", "duration": 10.0},
    "line_follow": {"function": line_follow, "start": "CP0", "duration": 15.0},
    "lane_change": {"function": lane_change, "start": "CP0", "duration": 20.0},
    "course_start": {"function": course_start, "start": "CP0", "duration": 30.0},
    "final_track": {"function": final_track, "start": "CP0", "duration": 60.0},
}
