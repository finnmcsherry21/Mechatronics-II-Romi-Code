"""Motion types and end conditions used by FinalTrack (NEWfinaltrack.py).

Kept in its own file so the Romi compiles two smaller files instead of
one big one (one big file ran out of memory at startup).
"""

from pyb import Pin
import math
import time


class UltrasonicSensor:
    def __init__(self, trigger_pin, echo_pin, timeout_us=30000):
        self.trigger_pin = trigger_pin
        self.echo_pin = echo_pin
        self.timeout_us = timeout_us
        self.trigger = None
        self.echo = None

    def initialize_pins(self):
        if self.trigger_pin == "PINHERE" or self.echo_pin == "PINHERE":
            raise ValueError("Replace both ultrasonic PINHERE values in main.py")
        if self.trigger is None:
            self.trigger = Pin(self.trigger_pin, mode=Pin.OUT_PP)
            self.echo = Pin(self.echo_pin, mode=Pin.IN)
            self.trigger.low()

    def read_distance_m(self):
        self.initialize_pins()
        self.trigger.low()
        time.sleep_us(2)
        self.trigger.high()
        time.sleep_us(10)
        self.trigger.low()

        start_time = time.ticks_us()
        while self.echo.value() == 0:
            if time.ticks_diff(time.ticks_us(), start_time) > self.timeout_us:
                raise OSError("Ultrasonic echo start timed out")

        pulse_start = time.ticks_us()
        while self.echo.value() == 1:
            if time.ticks_diff(time.ticks_us(), pulse_start) > self.timeout_us:
                raise OSError("Ultrasonic echo end timed out")

        pulse_width_us = time.ticks_diff(time.ticks_us(), pulse_start)
        return pulse_width_us * 343.0 / 2000000.0


class TrackMoves:

    def __init__(self, left_motor_task=None, right_motor_task=None,
                 line_sensor_array=None, imu_sensor=None,
                 ultrasonic_sensor=None, line_controller=None):
        self.state = 0
        self.button_pin = Pin(Pin.cpu.C13, mode=Pin.IN, pull=Pin.PULL_UP)
        self.left_motor_task = left_motor_task
        self.right_motor_task = right_motor_task
        self.line_sensor_array = line_sensor_array
        self.imu_sensor = imu_sensor
        self.ultrasonic_sensor = ultrasonic_sensor
        self.line_controller = line_controller

        self.white_sample_count = 0
        self.black_sample_count = 0
        self.current_distance_m = 0.0
        self.current_turn_angle_rad = 0.0
        self.heading_reference = 0.0
        self._profile_state = None
        self._lane_change_started = False
        self._distance_start_left_rad = 0.0
        self._distance_start_right_rad = 0.0
        self.wheel_radius_m = 0.035
        self.countdown_number = 0
        self.countdown_next_ms = 0
        self._turn_state = None
        self.wave_part = 0
        self._last_heading = 0.0


    def all_white(self, threshold, consecutive_samples):
        sensor_readings = self.line_sensor_array.read_sensors()
        normalized_values = self.line_sensor_array.normalize_values(sensor_readings)

        if normalized_values is None:
            return False

        if all(value <= threshold for value in normalized_values):
            self.white_sample_count += 1
        else:
            self.white_sample_count = 0

        if self.white_sample_count >= consecutive_samples:
            return True
        return False

    def all_black(self, threshold, consecutive_samples):
        sensor_readings = self.line_sensor_array.read_sensors()
        normalized_values = self.line_sensor_array.normalize_values(sensor_readings)

        if normalized_values is None:
            return False

        if all(value >= threshold for value in normalized_values):
            self.black_sample_count += 1
        else:
            self.black_sample_count = 0

        if self.black_sample_count >= consecutive_samples:
            return True
        return False

    def distance_traveled(self, distance_m, tolerance_m):
        left_position = self.left_motor_task.wheel_encoder.get_position()
        right_position = self.right_motor_task.wheel_encoder.get_position()
        left_distance = (left_position - self._distance_start_left_rad) * \
            self.wheel_radius_m
        right_distance = (right_position - self._distance_start_right_rad) * \
            self.wheel_radius_m
        self.current_distance_m = (left_distance + right_distance) / 2

        if distance_m >= 0:
            if self.current_distance_m >= distance_m - tolerance_m:
                return True
        elif self.current_distance_m <= distance_m + tolerance_m:
            return True
        return False

    def heading_reached(self, target_heading_rad, tolerance_rad):
        current_heading_rad, _, _ = self.imu_sensor.euler()
        heading_error = (current_heading_rad - target_heading_rad + math.pi) % \
            (2 * math.pi) - math.pi
        if abs(heading_error) <= tolerance_rad:
            return True
        return False

    def wall_distance(self, target_distance_m, tolerance_m):
        measured_distance_m = self.ultrasonic_sensor.read_distance_m()
        if measured_distance_m <= target_distance_m + tolerance_m:
            return True
        return False

    def turn_angle(self, angle_rad, tolerance_rad):
        # Add up the heading change since this state started (clockwise positive).
        heading, _, _ = self.imu_sensor.euler()
        if self._turn_state != self.state:
            self._turn_state = self.state
            self._last_heading = heading
            self.current_turn_angle_rad = 0.0
        change = (heading - self._last_heading + math.pi) % (2 * math.pi) - math.pi
        self.current_turn_angle_rad += change
        self._last_heading = heading
        if abs(self.current_turn_angle_rad - angle_rad) <= tolerance_rad:
            return True
        return False

    def line_found(self):
        self.line_sensor_array.enable_emitters()
        return self.line_sensor_array.line_detected()

    # Motion profiles with required parameters
    def line_follow(self, speed, kp, ki, kp_line, ki_line, center=6.0):
        # center: which sensor the line is held under (6 = middle,
        # lower = toward sensor 1 on the left, higher = toward sensor 13).
        self.line_sensor_array.stop_on_solid_black = False
        self.line_sensor_array.center_sensor = center
        if self._profile_state != self.state:
            print("State {}: Line following at {:.2f} rad/s".format(self.state, speed))
            self.left_motor_task.set_gains(kp, ki)
            self.right_motor_task.set_gains(kp, ki)
            self.left_motor_task.start(speed, continuous=True)
            self.right_motor_task.start(speed, continuous=True)
            self._distance_start_left_rad = self.left_motor_task.wheel_encoder.get_position()
            self._distance_start_right_rad = self.right_motor_task.wheel_encoder.get_position()
            self._profile_state = self.state
        self.line_controller.set_gains(kp_line, ki_line)
        if not self.line_controller.enabled:
            self.line_controller.enable(speed)

    def lane_change(self, speed, kp, ki, kp_line, ki_line, direction, yaw_rate_gain):
        started = self._profile_state != self.state
        if started:
            print("State {}: Lane changing {} at {:.2f} rad/s".format(self.state, direction, speed))
            self.left_motor_task.set_gains(kp, ki)
            self.right_motor_task.set_gains(kp, ki)
            self.left_motor_task.start(speed, continuous=True)
            self.right_motor_task.start(speed, continuous=True)
            self._profile_state = self.state
            self._lane_change_started = False
        self.line_controller.set_gains(kp_line, ki_line)
        if not self.line_controller.enabled:
            self.line_controller.enable(speed)
        if started:
            self.line_controller.lane_switch_controller.yaw_rate_gain = yaw_rate_gain
            self._lane_change_started = self.line_controller.request_lane_switch(
                -1 if direction == "right" else 1)
            if not self._lane_change_started:
                print("State {}: Lane change did NOT start, still line following".format(self.state))


    def dead_reckon(self, left_speed, right_speed, kp, ki):
        if self._profile_state != self.state:
            print("State {}: Driving {} (left {:.2f}, right {:.2f} rad/s)".format(
                self.state, "backward" if left_speed + right_speed < 0 else "forward",
                left_speed, right_speed))
            if self.line_controller is not None and self.line_controller.enabled:
                self.line_controller.disable()
            self.left_motor_task.set_gains(kp, ki)
            self.right_motor_task.set_gains(kp, ki)
            self.left_motor_task.start(left_speed, continuous=True)
            self.right_motor_task.start(right_speed, continuous=True)
            self._distance_start_left_rad = self.left_motor_task.wheel_encoder.get_position()
            self._distance_start_right_rad = self.right_motor_task.wheel_encoder.get_position()
            self._profile_state = self.state


    def rotate(self, left_speed, right_speed, kp, ki, direction):
        if self._profile_state != self.state:
            print("State {}: Rotating {} (left {:.2f}, right {:.2f} rad/s)".format(
                self.state, direction, left_speed, right_speed))
            if self.line_controller is not None and self.line_controller.enabled:
                self.line_controller.disable()
            self.left_motor_task.set_gains(kp, ki)
            self.right_motor_task.set_gains(kp, ki)
            self.left_motor_task.start(left_speed, continuous=True)
            self.right_motor_task.start(right_speed, continuous=True)
            self._profile_state = self.state
        self.left_motor_task.set_setpoint(left_speed)
        self.right_motor_task.set_setpoint(right_speed)


    def ultrasonic_approach(self, left_speed, right_speed, kp, ki):
        if self._profile_state != self.state:
            print("State {}: Driving toward the wall (ultrasonic)".format(self.state))
            if self.line_controller is not None and self.line_controller.enabled:
                self.line_controller.disable()
            self.left_motor_task.set_gains(kp, ki)
            self.right_motor_task.set_gains(kp, ki)
            self.left_motor_task.start(left_speed, continuous=True)
            self.right_motor_task.start(right_speed, continuous=True)
            self._profile_state = self.state

    def stop(self):
        self.line_sensor_array.stop_on_solid_black = True
        if self.line_controller is not None:
            self.line_controller.stop()
        else:
            self.left_motor_task.stop()
            self.right_motor_task.stop()
        self._profile_state = None
        self._lane_change_started = False
        self.white_sample_count = 0
        self.black_sample_count = 0

    def advance_if_complete(self, complete, next_state):
        if complete:
            self.stop()
            print(f"State {self.state} complete. Advancing to state {next_state}.")
            self.state = next_state
