
from pyb import Pin, Timer, I2C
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


class FinalTrack:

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
    def line_follow(self, speed, kp, ki, kp_line, ki_line):
        self.line_sensor_array.stop_on_solid_black = False
        if self._profile_state != self.state:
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


    def dead_reckon(self, left_speed, right_speed, kp, ki):
        if self._profile_state != self.state:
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
            self.state = next_state

    def abort_track(self, reason):
        print("Final track stopped:", reason)
        self.stop()
        self.state = 28


    def run(self):
        while True:
            if self.state == 0:
                # CP #0: Set the heading reference to absolute 0.
                heading_reference = 0.0
                self.heading_reference = heading_reference
                # Wait for blue button to be pressed.
                if self.button_pin.value() == 0:
                    print("Blue button pressed. Starting final track sequence.")
                    self.countdown_number = 3
                    self.countdown_next_ms = time.ticks_ms()
                    self.state = 0.5

            elif self.state == 0.5:
                # Count down without blocking the cooperative scheduler.
                current_time = time.ticks_ms()
                if time.ticks_diff(current_time, self.countdown_next_ms) >= 0:
                    print(self.countdown_number)
                    self.countdown_number -= 1
                    self.countdown_next_ms = time.ticks_add(current_time, 1000)
                    if self.countdown_number == 0:
                        self.state = 1

            elif self.state == 1:
                # CP #0: Line follow for 200 mm.
                speed = 16.9
                kp = 0.1875
                ki = 3.75
                kp_line = 1.0
                ki_line = 0.0
                self.line_follow(speed, kp, ki, kp_line, ki_line)
                self.advance_if_complete(self.distance_traveled(0.200, 0.010), 2)

            elif self.state == 2:
                # CP #0: Change to the right lane.
                speed = 14.3
                kp = 0.1875
                ki = 3.75
                kp_line = 1.0
                ki_line = 0.0
                direction = "right"
                yaw_rate_gain = 8.0
                self.lane_change(speed, kp, ki, kp_line, ki_line, direction, yaw_rate_gain)
                self.advance_if_complete(
                    self._lane_change_started and not self.line_controller.lane_switch_active, 3)

            elif self.state == 3:
                # CP #1 and CP #2: High-gain, low-speed line follow to white.
                speed = 11.0
                kp = 0.1875
                ki = 3.75
                kp_line = 1.6
                ki_line = 0.0
                threshold = 0.50
                consecutive_samples = 3
                self.line_follow(speed, kp, ki, kp_line, ki_line)
                self.advance_if_complete(self.all_white(threshold, consecutive_samples), 4)

            elif self.state == 4:
                # Rotate about the center to absolute heading 90 degrees.
                left_speed = 4.0
                right_speed = -4.0
                kp = 0.1875
                ki = 3.75
                direction = "CW"
                final_heading = math.pi / 2
                heading_tolerance = math.radians(2)
                self.rotate(left_speed, right_speed, kp, ki, direction)
                self.advance_if_complete(
                    self.heading_reached(final_heading, heading_tolerance), 5)

            elif self.state == 5:
                # Drive forward 175 mm using dead reckoning.
                left_speed = 6.0
                right_speed = 6.0
                kp = 0.1875
                ki = 3.75
                self.dead_reckon(left_speed, right_speed, kp, ki)
                self.advance_if_complete(self.distance_traveled(0.175, 0.010), 6)

            elif self.state == 6:
                # Rotate about the center to absolute heading 180 degrees.
                left_speed = 4.0
                right_speed = -4.0
                kp = 0.1875
                ki = 3.75
                direction = "CW"
                final_heading = math.pi
                heading_tolerance = math.radians(2)
                self.rotate(left_speed, right_speed, kp, ki, direction)
                self.advance_if_complete(
                    self.heading_reached(final_heading, heading_tolerance), 7)

            elif self.state == 7:
                # Drive forward until ultrasonic range is 50 mm.
                if self.ultrasonic_sensor is None or \
                        getattr(self.ultrasonic_sensor, "trigger_pin", None) == "PINHERE" or \
                        getattr(self.ultrasonic_sensor, "echo_pin", None) == "PINHERE":
                    self.abort_track("ultrasonic sensor is not configured")
                    yield
                    continue
                left_speed = 6.0
                right_speed = 6.0
                kp = 0.1875
                ki = 3.75
                self.ultrasonic_approach(left_speed, right_speed, kp, ki)
                try:
                    wall_reached = self.wall_distance(0.050, 0.005)
                except (OSError, ValueError) as error:
                    self.abort_track(error)
                    yield
                    continue
                self.advance_if_complete(wall_reached, 8)

            elif self.state == 8:
                # Rotate about the center to absolute heading 90 degrees.
                left_speed = -6.76
                right_speed = 6.76
                kp = 0.375
                ki = 4.8
                direction = "CCW"
                final_heading = math.pi / 2
                heading_tolerance = math.radians(2)
                self.rotate(left_speed, right_speed, kp, ki, direction)
                self.advance_if_complete(
                    self.heading_reached(final_heading, heading_tolerance), 9)

            elif self.state == 9:
                # Line follow until all sensors detect black.
                speed = 10.14
                kp = 0.1875
                ki = 3.75
                kp_line = 1.0
                ki_line = 0.0
                threshold = 0.50
                consecutive_samples = 1
                self.line_follow(speed, kp, ki, kp_line, ki_line)
                self.advance_if_complete(self.all_black(threshold, consecutive_samples), 10)

            elif self.state == 10:
                # Rotate about the left wheel to absolute heading 0 degrees.
                left_speed = 0.0
                right_speed = 6.76
                kp = 0.18
                ki = 7.5
                direction = "CCW"
                final_heading = 0.0
                heading_tolerance = math.radians(2)
                self.rotate(left_speed, right_speed, kp, ki, direction)
                self.advance_if_complete(
                    self.heading_reached(final_heading, heading_tolerance), 11)

            elif self.state == 11:
                # Drive forward 300 mm using dead reckoning.
                left_speed = 8.45
                right_speed = 8.45
                kp = 0.18
                ki = 7.5
                self.dead_reckon(left_speed, right_speed, kp, ki)
                self.advance_if_complete(self.distance_traveled(0.300, 0.010), 11.5)

            elif self.state == 11.5:
                # Rotate to absolute heading 0 degrees by the shortest direction.
                current_heading, _, _ = self.imu_sensor.euler()
                heading_error = (0.0 - current_heading + math.pi) % (2 * math.pi) - math.pi
                left_speed = 6.76 if heading_error >= 0 else -6.76
                right_speed = -left_speed
                kp = 0.18
                ki = 7.5
                direction = "shortest"
                final_heading = 0.0
                heading_tolerance = math.radians(2)
                self.rotate(left_speed, right_speed, kp, ki, direction)
                self.advance_if_complete(
                    self.heading_reached(final_heading, heading_tolerance), 12)

            elif self.state == 12:
                # Drive backward 300 mm using dead reckoning.
                left_speed = -8.45
                right_speed = -8.45
                kp = 0.1875
                ki = 7.5
                self.dead_reckon(left_speed, right_speed, kp, ki)
                self.advance_if_complete(self.distance_traveled(-0.300, 0.010), 13)

            elif self.state == 13:
                # Rotate about the left wheel to absolute heading 90 degrees.
                left_speed = 0.0
                right_speed = -6.76
                kp = 0.1875
                ki = 7.5
                direction = "CW"
                final_heading = math.pi / 2
                heading_tolerance = math.radians(2)
                self.rotate(left_speed, right_speed, kp, ki, direction)
                self.advance_if_complete(
                    self.heading_reached(final_heading, heading_tolerance), 13.5)

            elif self.state == 13.5:
                # Drive forward 40 mm so the sensors are off the cross line
                # (LineSensorArray stops the motors on solid black).
                left_speed = 6.0
                right_speed = 6.0
                kp = 0.1875
                ki = 7.5
                self.dead_reckon(left_speed, right_speed, kp, ki)
                self.advance_if_complete(self.distance_traveled(0.040, 0.005), 14)

            elif self.state == 14:
                # Line follow until all sensors detect white.
                speed = 10.14
                kp = 0.1875
                ki = 7.5
                kp_line = 2.0
                ki_line = 0.0
                threshold = 0.50
                consecutive_samples = 3
                self.line_follow(speed, kp, ki, kp_line, ki_line)
                self.advance_if_complete(self.all_white(threshold, consecutive_samples), 15)

            elif self.state == 15:
                # Rotate about the right wheel to absolute heading 180 degrees.
                left_speed = 6.76
                right_speed = 0.0
                kp = 0.1875
                ki = 3.75
                direction = "CW"
                final_heading = math.pi
                heading_tolerance = math.radians(2)
                self.rotate(left_speed, right_speed, kp, ki, direction)
                self.advance_if_complete(
                    self.heading_reached(final_heading, heading_tolerance), 16)

            elif self.state == 16:
                # Line follow once around the loop (turned 360 degrees).
                speed = 10.0
                kp = 0.1875
                ki = 3.75
                kp_line = 2.56
                ki_line = 0.1
                turn_total = 2 * math.pi
                turn_tolerance = math.radians(5)
                self.line_follow(speed, kp, ki, kp_line, ki_line)
                self.advance_if_complete(self.turn_angle(turn_total, turn_tolerance), 17)

            elif self.state == 17:
                # Drive forward 100 mm using dead reckoning.
                left_speed = 10.14
                right_speed = 10.14
                kp = 0.1875
                ki = 3.75
                self.dead_reckon(left_speed, right_speed, kp, ki)
                self.advance_if_complete(self.distance_traveled(0.100, 0.010), 18)

            elif self.state == 18:
                # Line follow until all sensors detect white.
                speed = 8.8
                kp = 0.1875
                ki = 3.75
                kp_line = 2.56
                ki_line = 0.1
                threshold = 0.50
                consecutive_samples = 3
                self.line_follow(speed, kp, ki, kp_line, ki_line)
                self.advance_if_complete(self.all_white(threshold, consecutive_samples), 19)

            elif self.state == 19:
                # Rotate counterclockwise about center until a line is found.
                left_speed = -6.76
                right_speed = 6.76
                kp = 0.1875
                ki = 3.75
                direction = "CCW"
                self.rotate(left_speed, right_speed, kp, ki, direction)
                self.advance_if_complete(self.line_found(), 20)

            elif self.state == 20:
                # Line follow until all sensors detect white.
                speed = 8.8
                kp = 0.1875
                ki = 3.75
                kp_line = 2.56
                ki_line = 0.1
                threshold = 0.50
                consecutive_samples = 3
                self.line_follow(speed, kp, ki, kp_line, ki_line)
                self.advance_if_complete(self.all_white(threshold, consecutive_samples), 21)

            elif self.state == 21:
                # Rotate clockwise about center until a line is found.
                left_speed = 6.76
                right_speed = -6.76
                kp = 0.1875
                ki = 3.75
                direction = "CW"
                self.rotate(left_speed, right_speed, kp, ki, direction)
                self.advance_if_complete(self.line_found(), 22)

            elif self.state == 22:
                # Line follow until all sensors detect white.
                speed = 8.8
                kp = 0.1875
                ki = 3.75
                kp_line = 2.56
                ki_line = 0.1
                threshold = 0.50
                consecutive_samples = 3
                self.line_follow(speed, kp, ki, kp_line, ki_line)
                self.advance_if_complete(self.all_white(threshold, consecutive_samples), 23)

            elif self.state == 23:
                # Rotate counterclockwise about center until a line is found.
                left_speed = -6.76
                right_speed = 6.76
                kp = 0.1875
                ki = 3.75
                direction = "CCW"
                self.rotate(left_speed, right_speed, kp, ki, direction)
                self.advance_if_complete(self.line_found(), 24)

            elif self.state == 24:
                # Line follow until all sensors detect white.
                speed = 8.8
                kp = 0.1875
                ki = 3.75
                kp_line = 2.56
                ki_line = 0.1
                threshold = 0.50
                consecutive_samples = 3
                self.line_follow(speed, kp, ki, kp_line, ki_line)
                self.advance_if_complete(self.all_white(threshold, consecutive_samples), 25)

            elif self.state == 25:
                # Rotate clockwise about center until a line is found.
                left_speed = 6.76
                right_speed = -6.76
                kp = 0.1875
                ki = 3.75
                direction = "CW"
                self.rotate(left_speed, right_speed, kp, ki, direction)
                self.advance_if_complete(self.line_found(), 26)

            elif self.state == 26:
                # Line follow until all sensors detect white.
                speed = 8.8
                kp = 0.1875
                ki = 3.75
                kp_line = 2.56
                ki_line = 0.1
                threshold = 0.50
                consecutive_samples = 3
                self.line_follow(speed, kp, ki, kp_line, ki_line)
                self.advance_if_complete(self.all_white(threshold, consecutive_samples), 27)

            elif self.state == 27:
                # CP #7: Reverse along a 0.2 m radius arc until facing down (90 degrees).
                left_speed = -4.63
                right_speed = -9.67
                kp = 0.1875
                ki = 3.75
                final_heading = math.pi / 2
                heading_tolerance = math.radians(5)
                self.dead_reckon(left_speed, right_speed, kp, ki)
                self.advance_if_complete(
                    self.heading_reached(final_heading, heading_tolerance), 27.5)

            elif self.state == 27.5:
                # Reverse 100 mm into the start box.
                left_speed = -5.5
                right_speed = -5.5
                kp = 0.1875
                ki = 3.75
                self.dead_reckon(left_speed, right_speed, kp, ki)
                self.advance_if_complete(self.distance_traveled(-0.100, 0.010), 27.75)

            elif self.state == 27.75:
                # Rotate counterclockwise about the center to face right (0 degrees).
                left_speed = -6.76
                right_speed = 6.76
                kp = 0.48
                ki = 4.688
                direction = "CCW"
                final_heading = 0.0
                heading_tolerance = math.radians(2)
                self.rotate(left_speed, right_speed, kp, ki, direction)
                self.advance_if_complete(
                    self.heading_reached(final_heading, heading_tolerance), 28)

            elif self.state == 28:
                # End of track: stop both motors.
                self.stop()
            
            yield
