# Motion types for FinalTrack. End conditions are in NEWendconditions.py.

from pyb import Pin
from NEWendconditions import EndConditions


class TrackMoves(EndConditions):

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
        self._next_distance_report_m = 0.025
        self.wheel_radius_m = 0.035
        self.countdown_number = 0
        self.countdown_next_ms = 0
        self._turn_state = None
        self.wave_part = 0
        self._last_heading = 0.0

    def start_motors(self, left_speed, right_speed, kp, ki, line_off):
        # Runs once when a state starts: set gains, start both wheels and
        # remember the wheel positions for distance_traveled.
        if line_off and self.line_controller.enabled:
            self.line_controller.disable()
        self.left_motor_task.set_gains(kp, ki)
        self.right_motor_task.set_gains(kp, ki)
        self.left_motor_task.start(left_speed, continuous=True)
        self.right_motor_task.start(right_speed, continuous=True)
        self._distance_start_left_rad = self.left_motor_task.wheel_encoder.get_position()
        self._distance_start_right_rad = self.right_motor_task.wheel_encoder.get_position()
        self._next_distance_report_m = 0.025
        print("Bingus 2")
        self._profile_state = self.state

    def report_distance_traveled(self):
        # Report distance milestones relative to the beginning of this state.
        # Use magnitude so reverse dead-reckoning reports positive distance too.
        left = (self.left_motor_task.wheel_encoder.get_position() -
                self._distance_start_left_rad)
        right = (self.right_motor_task.wheel_encoder.get_position() -
                 self._distance_start_right_rad)
        self.current_distance_m = (left + right) / 2 * self.wheel_radius_m

        while abs(self.current_distance_m) >= self._next_distance_report_m:
            print("State {}: Distance traveled: {} mm".format(
                self.state, int(self._next_distance_report_m * 1000)))
            self._next_distance_report_m += 0.025

    def line_follow(self, speed, kp, ki, kp_line, ki_line, center=6.0):
        # center: which sensor the line is held under (6 = middle,
        # lower = toward sensor 1 on the left, higher = toward sensor 13).
        self.line_sensor_array.stop_on_solid_black = False
        self.line_sensor_array.center_sensor = center
        if self._profile_state != self.state:
            print("State", self.state, ": Line following at", speed)
            self.start_motors(speed, speed, kp, ki, False)
        self.line_controller.set_gains(kp_line, ki_line)
        if not self.line_controller.enabled:
            self.line_controller.enable(speed)
        self.report_distance_traveled()

    def lane_change(self, speed, kp, ki, kp_line, ki_line, direction, yaw_rate_gain):
        started = self._profile_state != self.state
        if started:
            print("State", self.state, ": Lane changing", direction, "at", speed)
            self.start_motors(speed, speed, kp, ki, False)
            self._lane_change_started = False
        self.line_controller.set_gains(kp_line, ki_line)
        if not self.line_controller.enabled:
            self.line_controller.enable(speed)
        if started:
            self.line_controller.lane_switch_controller.yaw_rate_gain = yaw_rate_gain
            self._lane_change_started = self.line_controller.request_lane_switch(
                -1 if direction == "right" else 1)
            if not self._lane_change_started:
                print("State", self.state, ": Lane change did NOT start")

    def dead_reckon(self, left_speed, right_speed, kp, ki):
        if self._profile_state != self.state:
            print("State", self.state, ": Driving straight", left_speed, right_speed)
            self.start_motors(left_speed, right_speed, kp, ki, True)
        self.report_distance_traveled()

    def rotate(self, left_speed, right_speed, kp, ki, direction):
        if self._profile_state != self.state:
            print("State", self.state, ": Rotating", direction)
            self.start_motors(left_speed, right_speed, kp, ki, True)
        self.left_motor_task.set_setpoint(left_speed)
        self.right_motor_task.set_setpoint(right_speed)

    def ultrasonic_approach(self, left_speed, right_speed, kp, ki):
        if self._profile_state != self.state:
            print("State", self.state, ": Driving to the wall")
            self.start_motors(left_speed, right_speed, kp, ki, True)

    def stop(self):
        self.line_sensor_array.stop_on_solid_black = True
        self.line_controller.stop()
        self._profile_state = None
        self._lane_change_started = False
        self.white_sample_count = 0
        self.black_sample_count = 0

    def advance_if_complete(self, complete, next_state):
        if complete:
            self.stop()
            print("State", self.state, "complete. Advancing to state", next_state)
            self.state = next_state
