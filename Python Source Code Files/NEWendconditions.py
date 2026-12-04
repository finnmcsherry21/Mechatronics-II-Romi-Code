# End conditions for FinalTrack, plus the HC-SR04 ultrasonic sensor.
# Each end condition returns True when the current state is done.

from pyb import Pin
import math
import time


class UltrasonicSensor:
    def __init__(self, trigger_pin, echo_pin, timeout_us=12000):
        self.trigger = Pin(trigger_pin, mode=Pin.OUT_PP)
        self.echo = Pin(echo_pin, mode=Pin.IN)
        self.timeout_us = timeout_us
        self.trigger.low()
        self.distance_m = None      # latest reading; None = no echo yet

    def read_distance_m(self):
        # One ping. Returns metres, or None if no echo came back in time.
        self.trigger.high()
        time.sleep_us(10)
        self.trigger.low()

        start_time = time.ticks_us()
        while self.echo.value() == 0:
            if time.ticks_diff(time.ticks_us(), start_time) > self.timeout_us:
                return None
        pulse_start = time.ticks_us()
        while self.echo.value() == 1:
            if time.ticks_diff(time.ticks_us(), pulse_start) > self.timeout_us:
                return None
        return time.ticks_diff(time.ticks_us(), pulse_start) * 343.0 / 2000000.0

    def run(self):
        # Task: ping every period (80 ms in main.py), keep the latest reading.
        while True:
            self.distance_m = self.read_distance_m()
            yield
        


def wrap_angle(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


class EndConditions:

    def all_white(self, threshold, consecutive_samples):
        values = self.line_sensor_array.normalize_values(self.line_sensor_array.read_sensors())
        if values is None:
            return False
        if all(value <= threshold for value in values):
            self.white_sample_count += 1
        else:
            self.white_sample_count = 0
        return self.white_sample_count >= consecutive_samples

    def all_black(self, threshold, consecutive_samples):
        values = self.line_sensor_array.normalize_values(self.line_sensor_array.read_sensors())
        if values is None:
            return False
        if all(value >= threshold for value in values):
            self.black_sample_count += 1
        else:
            self.black_sample_count = 0
        return self.black_sample_count >= consecutive_samples

    def distance_traveled(self, distance_m, tolerance_m):
        left = self.left_motor_task.wheel_encoder.get_position() - self._distance_start_left_rad
        right = self.right_motor_task.wheel_encoder.get_position() - self._distance_start_right_rad
        self.current_distance_m = (left + right) / 2 * self.wheel_radius_m
        if distance_m >= 0:
            return self.current_distance_m >= distance_m - tolerance_m
        return self.current_distance_m <= distance_m + tolerance_m

    def heading_reached(self, target_heading_rad, initial_heading_rad, tolerance_rad):
        heading, _, _ = self.imu_sensor.euler()
        abs_heading = heading - initial_heading_rad
        return abs(wrap_angle(abs_heading - target_heading_rad)) <= tolerance_rad

    def wall_distance(self, target_distance_m, tolerance_m):
        distance = self.ultrasonic_sensor.distance_m
        print("Ultrasonic distance:", distance)
        return distance is not None and distance <= target_distance_m + tolerance_m    

    def turn_angle(self, angle_rad, tolerance_rad):
        # Add up the heading change since this state started (clockwise positive).
        heading, _, _ = self.imu_sensor.euler()
        if self._turn_state != self.state:
            self._turn_state = self.state
            self._last_heading = heading
            self.current_turn_angle_rad = 0.0
        self.current_turn_angle_rad += wrap_angle(heading - self._last_heading)
        self._last_heading = heading
        return abs(self.current_turn_angle_rad - angle_rad) <= tolerance_rad

    def line_found(self):
        self.line_sensor_array.enable_emitters()
        return self.line_sensor_array.line_detected()
