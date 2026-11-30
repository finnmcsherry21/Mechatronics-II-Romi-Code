"""Stand-ins for the MicroPython modules and the Romi's hardware.

Your robot files import ``pyb``, ``utime``, ``time``, ``micropython``,
``ulab`` and ``gc``. The simulator hands them the fake versions built here.
Every fake reads from or writes to the physics model through one ``Board``,
so a PWM write moves a wheel, the wheel turns an encoder timer, and the
robot's position decides what each line sensor and the IMU report.
"""

import gc as _real_gc
import math
import struct
import sys
import time as _real_time
import types

import numpy as np


class SimClock:
    """Virtual microsecond clock. Advancing it steps the physics."""

    def __init__(self, max_step_us=1000):
        self.now_us = 0
        self.max_step_us = int(max_step_us)
        self.listeners = []

    @property
    def seconds(self):
        return self.now_us / 1_000_000

    def advance_us(self, dt_us):
        dt_us = int(round(dt_us))
        while dt_us > 0:
            step = min(dt_us, self.max_step_us)
            self.now_us += step
            dt_us -= step
            for listener in self.listeners:
                listener(step / 1_000_000)


# =============================================================================
# Fake MicroPython modules
# =============================================================================
def make_time_module(board):
    clock = board.clock
    module = types.ModuleType("time")
    module.ticks_us = lambda: clock.now_us
    module.ticks_ms = lambda: clock.now_us // 1000
    module.ticks_cpu = lambda: clock.now_us
    module.ticks_diff = lambda new, old: new - old
    module.ticks_add = lambda value, delta: value + delta
    # Sleeping blocks every task on the Romi, but the motors keep turning,
    # so the clock (and physics) still advance.
    module.sleep = lambda seconds: clock.advance_us(float(seconds) * 1_000_000)
    module.sleep_ms = lambda ms: clock.advance_us(float(ms) * 1000)
    module.sleep_us = lambda us: clock.advance_us(us)
    module.time = lambda: clock.seconds
    module.monotonic = module.time
    module.__getattr__ = lambda name: getattr(_real_time, name)
    return module


def make_micropython_module():
    module = types.ModuleType("micropython")
    module.const = lambda value: value
    module.native = lambda function: function
    module.viper = lambda function: function
    module.alloc_emergency_exception_buf = lambda size: None
    module.schedule = lambda function, argument: function(argument)
    module.mem_info = lambda *args: None
    return module


def make_gc_module():
    module = types.ModuleType("gc")
    module.collect = lambda: 0
    module.mem_free = lambda: 100_000
    module.mem_alloc = lambda: 50_000
    module.__getattr__ = lambda name: getattr(_real_gc, name)
    return module


def make_ulab_module():
    module = types.ModuleType("ulab")
    module.numpy = np
    return module


class FakeUSB:
    """USB_VCP stand-in. Missions can queue keystrokes for TaskUser."""

    def __init__(self):
        self.pending = bytearray()
        self.output = []

    def any(self):
        return len(self.pending)

    def read(self, count=None):
        if not self.pending:
            return None
        count = len(self.pending) if count is None else count
        data = bytes(self.pending[:count])
        del self.pending[:count]
        return data

    def readline(self):
        return self.read()

    def write(self, data):
        self.output.append(data)
        return len(data)

    def type(self, text):
        self.pending.extend(text.encode())


def make_pyb_module(board):
    module = types.ModuleType("pyb")

    class _PinNames:
        def __getattr__(self, name):
            return name

    class Pin:
        IN, OUT, OUT_PP, OUT_OD, AF_PP, AF_OD, ANALOG = 0, 1, 1, 17, 2, 18, 3
        PULL_NONE, PULL_UP, PULL_DOWN = 0, 1, 2
        IRQ_RISING, IRQ_FALLING = 1, 2
        cpu = _PinNames()
        board = _PinNames()

        def __init__(self, name, mode=-1, pull=-1, value=None, **kwargs):
            self.name = name if isinstance(name, str) else getattr(name, "name", str(name))
            self.mode = mode
            self.pull = pull
            self.state = 0 if value is None else int(bool(value))
            board.pins[self.name] = self

        def init(self, mode=-1, pull=-1, value=None, **kwargs):
            self.mode = mode
            if value is not None:
                self.state = int(bool(value))

        def high(self):
            self._write(1)

        def low(self):
            self._write(0)

        on, off = high, low

        def value(self, new_value=None):
            if new_value is not None:
                self._write(int(bool(new_value)))
                return None
            return board.read_pin(self)

        __call__ = value

        def _write(self, level):
            previous = self.state
            self.state = level
            board.pin_written(self, previous, level)

    class TimerChannel:
        def __init__(self, timer, number, mode, pin, percent):
            self.timer = timer
            self.number = number
            self.mode = mode
            self.pin = pin
            self.percent = float(percent)

        def pulse_width_percent(self, value=None):
            if value is None:
                return self.percent
            self.percent = max(0.0, min(100.0, float(value)))

        def pulse_width(self, value=None):
            return 0

    class Timer:
        PWM, PWM_INVERTED, OC_TIMING, OC_ACTIVE, OC_INACTIVE, OC_TOGGLE = 0, 1, 2, 3, 4, 5
        IC, ENC_A, ENC_B, ENC_AB = 8, 9, 10, 11
        UP, DOWN, CENTER = 0, 16, 32

        def __init__(self, number, freq=None, prescaler=None, period=None, **kwargs):
            existing = board.timers.get(number)
            self.number = number
            self.channels = existing.channels if existing else {}
            self._freq = freq if freq is not None else (existing._freq if existing else 1000)
            board.timers[number] = self

        def init(self, freq=None, **kwargs):
            if freq is not None:
                self._freq = freq

        def freq(self, value=None):
            if value is None:
                return self._freq
            self._freq = value

        def channel(self, number, mode=None, pin=None, pulse_width_percent=0, **kwargs):
            channel = TimerChannel(self, number, mode, pin, pulse_width_percent)
            self.channels[number] = channel
            return channel

        def counter(self, value=None):
            return board.encoder_count(self.number)

        def deinit(self):
            pass

    class ADC:
        def __init__(self, pin):
            self.pin = pin if isinstance(pin, str) else getattr(pin, "name", str(pin))

        def read(self):
            return board.read_line_sensors([self.pin])[0]

        @staticmethod
        def read_timed_multi(adcs, buffers, timer):
            pins = [adc.pin for adc in adcs]
            sample_us = 1_000_000 / timer.freq()
            for k in range(len(buffers[0])):
                values = board.read_line_sensors(pins)
                for buffer, value in zip(buffers, values):
                    buffer[k] = value
                board.clock.advance_us(sample_us)
            return True

    class I2C:
        MASTER = CONTROLLER = 0
        SLAVE = PERIPHERAL = 1

        def __init__(self, bus, mode=None, baudrate=None, **kwargs):
            self.bus = bus

        def mem_read(self, data, address, register, **kwargs):
            if isinstance(data, int):
                return bytes(board.i2c_read(address, register, data))
            chunk = board.i2c_read(address, register, len(data))
            data[:] = chunk
            return data

        def mem_write(self, data, address, register, **kwargs):
            if isinstance(data, int):
                data = bytes([data])
            board.i2c_write(address, register, bytes(data))

        def is_ready(self, address):
            return address == board.wiring["imu_address"]

        def scan(self):
            return [board.wiring["imu_address"]]

    module.Pin = Pin
    module.Timer = Timer
    module.ADC = ADC
    module.I2C = I2C
    module.USB_VCP = lambda *args: board.usb
    module.millis = lambda: board.clock.now_us // 1000
    module.micros = lambda: board.clock.now_us
    module.elapsed_millis = lambda start: board.clock.now_us // 1000 - start
    module.elapsed_micros = lambda start: board.clock.now_us - start
    module.delay = lambda ms: board.clock.advance_us(ms * 1000)
    module.udelay = lambda us: board.clock.advance_us(us)
    module.LED = lambda number: types.SimpleNamespace(on=lambda: None, off=lambda: None,
                                                      toggle=lambda: None)
    module.ExtInt = types.SimpleNamespace(IRQ_FALLING=2, IRQ_RISING=1)
    return module


def make_machine_module(board, pyb):
    module = types.ModuleType("machine")
    module.Pin = pyb.Pin
    module.time_pulse_us = board.time_pulse_us
    return module


# =============================================================================
# The board: connects every fake device to the physics model
# =============================================================================
class Board:

    SPEED_OF_SOUND = 343.0

    def __init__(self, config, track, physics, rng, calibration):
        self.config = config
        self.wiring = config["WIRING"]
        self.robot_cfg = config["ROBOT"]
        self.noise = config["NOISE"]
        self.track = track
        self.physics = physics
        self.rng = rng
        self.battery_voltage = config["MOTOR"]["battery_voltage"]
        self.clock = SimClock(config["SIM"]["physics_step_us"])
        self.clock.listeners.append(self._step_physics)
        self.pins = {}
        self.timers = {}
        self.usb = FakeUSB()
        self.events = []
        self.time_origin_us = 0
        self._echo_duration_us = 38_000
        self.echo_prints = True
        self.print_prefix = ""

        self.black = list(calibration["black"])
        self.white = list(calibration["white"])
        self._sensor_index = {name: i for i, name in enumerate(self.wiring["line_sensor_pins"])}
        n = self.robot_cfg["sensor_count"]
        pitch = self.robot_cfg["sensor_pitch"]
        middle = (n - 1) / 2.0
        sign = 1.0 if self.robot_cfg["sensor_index0_on_left"] else -1.0
        self.sensor_offsets = [(self.robot_cfg["sensor_forward"], sign * (middle - i) * pitch)
                               for i in range(n)]

        # IMU state
        self.imu_mode = 0
        self.imu_boot_theta = physics.theta
        self.imu_boot_time = 0.0
        self.imu_registers = bytearray(0x80)
        self.imu_registers[0x00] = 0xA0
        self.imu_registers[0x35] = 0xFF
        self.gyro_bias = rng.uniform(-1, 1) * self.noise.get("imu_rate_bias", 0.0)
        drift = math.radians(self.noise.get("imu_heading_drift_deg_per_min", 0.0)) / 60.0
        self.heading_drift = drift * (1 if rng.random() < 0.5 else -1)

        # Button and ultrasonic trigger state
        self.button_window = None
        self.moving_circles = []   # e.g. the cup: list of objects with .x, .y, .radius
        self.trigger_time_us = None

        self.pyb = make_pyb_module(self)
        self.time = make_time_module(self)
        self.micropython = make_micropython_module()
        self.gc = make_gc_module()
        self.ulab = make_ulab_module()
        self.machine = make_machine_module(self, self.pyb)

    # ------------------------------------------------------------------ logging
    def log(self, text, source="robot"):
        stamp = (self.clock.now_us - self.time_origin_us) / 1_000_000
        self.events.append((stamp, source, text))
        if self.echo_prints:
            line = "[{:7.3f} s] {}{}".format(stamp, self.print_prefix, text)
            encoding = getattr(sys.stdout, "encoding", None) or "utf-8"
            print(line.encode(encoding, errors="replace").decode(encoding, errors="replace"))

    def robot_print(self, *args, sep=" ", end="\n", file=None, flush=False):
        self.log(sep.join(str(a) for a in args))

    # ------------------------------------------------------------------ pins
    def read_pin(self, pin):
        if pin.name == self.wiring["button_pin"]:
            if self.button_window is not None:
                start, stop = self.button_window
                if start <= self.clock.seconds < stop:
                    return 0
            return 1
        if pin.name == self.wiring.get("ultrasonic_echo_pin"):
            self.clock.advance_us(2)
            return self._echo_level()
        if pin.mode == pin.IN:
            # Reading a pin takes real time; this also keeps busy-wait polling
            # loops (while pin.value() == 0: ...) from freezing the clock.
            self.clock.advance_us(1)
        return pin.state

    def pin_written(self, pin, previous, level):
        if pin.name == self.wiring.get("ultrasonic_trig_pin") and previous == 1 and level == 0:
            self.trigger_time_us = self.clock.now_us
            distance = self.ultrasonic_distance()
            self._echo_duration_us = 38_000 if distance is None else \
                2 * distance / self.SPEED_OF_SOUND * 1_000_000

    def press_button(self, at_s, duration_s=0.2):
        self.button_window = (at_s, at_s + duration_s)

    def pin_high(self, name):
        pin = self.pins.get(name)
        return pin is not None and pin.state == 1

    # ------------------------------------------------------------------ motors and encoders
    def wheel_voltage(self, side):
        w = self.wiring[side]
        if not self.pin_high(w["sleep_pin"]):
            return None
        timer = self.timers.get(w["pwm_timer"])
        channel = timer.channels.get(w["pwm_channel"]) if timer else None
        percent = channel.percent if channel else 0.0
        forward = (not self.pin_high(w["dir_pin"])) == self.wiring["dir_low_is_forward"]
        return (1.0 if forward else -1.0) * percent / 100.0 * self.battery_voltage

    def _step_physics(self, dt):
        self.physics.step(dt, {"left": self.wheel_voltage("left"),
                               "right": self.wheel_voltage("right")})

    def encoder_count(self, timer_number):
        for side in ("left", "right"):
            if self.wiring[side]["encoder_timer"] == timer_number:
                cpr = self.wiring["encoder_counts_per_rev"]
                counts = math.floor(self.physics.motors[side].angle * cpr / (2 * math.pi))
                return (self.wiring["encoder_forward_sign"] * counts) % 65536
        return 0

    # ------------------------------------------------------------------ line sensors
    def sensor_positions(self):
        return np.array([self.physics.body_point(f, l) for f, l in self.sensor_offsets])

    def sensor_darkness(self):
        return self.track.darkness_at(self.sensor_positions())

    def read_line_sensors(self, pins):
        emitters_on = all(self.pin_high(name) for name in self.wiring["emitter_pins"])
        darkness = self.sensor_darkness() if emitters_on else None
        noise = self.noise.get("line_adc_noise", 0.0)
        values = []
        for name in pins:
            i = self._sensor_index.get(name)
            if i is None:
                values.append(0)
                continue
            black, white = self.black[i], self.white[i]
            span = black - white
            if emitters_on:
                raw = white + darkness[i] * span
            else:
                raw = black   # no IR light reflected: the QTR output stays high
            if noise:
                raw += self.rng.gauss(0.0, noise * span)
            values.append(int(max(0, min(4095, round(raw)))))
        return values

    # ------------------------------------------------------------------ IMU (BNO055 registers)
    def i2c_write(self, address, register, data):
        if address != self.wiring["imu_address"]:
            return
        for k, byte in enumerate(data):
            if register + k < len(self.imu_registers):
                self.imu_registers[register + k] = byte
        if register == 0x3D and data:
            self.imu_mode = data[0]
            if data[0] != 0:
                # Fusion modes restart heading at 0 for the current orientation.
                self.imu_boot_theta = self.physics.theta
                self.imu_boot_time = self.clock.seconds

    def imu_heading(self):
        """Heading the BNO055 reports, in radians, 0..2pi, clockwise positive."""
        if self.imu_mode == 0:
            return 0.0
        elapsed = self.clock.seconds - self.imu_boot_time
        relative_ccw = self.physics.theta - self.imu_boot_theta
        heading = -relative_ccw + self.heading_drift * elapsed
        return heading % (2 * math.pi)

    def imu_yaw_rate(self):
        """Gyro z the BNO055 reports, rad/s, counter-clockwise positive."""
        rate = self.physics.yaw_rate + self.gyro_bias
        sigma = self.noise.get("imu_rate_noise", 0.0)
        if sigma:
            rate += self.rng.gauss(0.0, sigma)
        return rate

    def i2c_read(self, address, register, length):
        if address != self.wiring["imu_address"]:
            return bytes(length)
        regs = self.imu_registers
        if self.imu_mode != 0:
            heading = int(round(math.degrees(self.imu_heading()) * 16)) % 5760
            gyro_z = int(round(math.degrees(self.imu_yaw_rate()) * 16))
            gyro_z = max(-32768, min(32767, gyro_z))
            struct.pack_into("<hhh", regs, 0x14, 0, 0, gyro_z)
            struct.pack_into("<hhh", regs, 0x1A, heading, 0, 0)
        return bytes(regs[register:register + length]).ljust(length, b"\x00")

    # ------------------------------------------------------------------ ultrasonic
    def ultrasonic_pose(self):
        x, y = self.physics.body_point(self.robot_cfg["ultrasonic_forward"], 0.0)
        return x, y, self.physics.theta

    def ultrasonic_distance(self, with_noise=True):
        """Distance in m from the HC-SR04 face to the nearest echo, or None."""
        x, y, theta = self.ultrasonic_pose()
        half = math.radians(self.robot_cfg["ultrasonic_half_angle_deg"])
        angles = [theta + half * k / 4.0 for k in range(-4, 5)]
        extra = [((c.x, c.y), c.radius) for c in self.moving_circles]
        distance = self.track.raycast((x, y), angles, self.robot_cfg["ultrasonic_max_range"],
                                      math.radians(self.robot_cfg["ultrasonic_max_incidence_deg"]),
                                      extra)
        if distance is None:
            return None
        if with_noise and self.noise.get("ultrasonic_noise", 0.0):
            distance += self.rng.gauss(0.0, self.noise["ultrasonic_noise"])
        return max(self.robot_cfg["ultrasonic_min_range"], distance)

    def _echo_level(self):
        if self.trigger_time_us is None:
            return 0
        start = self.trigger_time_us + 450
        return 1 if start <= self.clock.now_us < start + self._echo_duration_us else 0

    def time_pulse_us(self, pin, level, timeout_us=1_000_000):
        """machine.time_pulse_us for the echo pin (other pins: -2)."""
        name = pin.name if hasattr(pin, "name") else str(pin)
        if name != self.wiring.get("ultrasonic_echo_pin") or self.trigger_time_us is None:
            self.clock.advance_us(timeout_us)
            return -2
        start = self.trigger_time_us + 450
        wait = max(0, start - self.clock.now_us)
        if wait > timeout_us:
            self.clock.advance_us(timeout_us)
            return -2
        self.clock.advance_us(wait)
        duration = int(self._echo_duration_us)
        if duration > timeout_us:
            self.clock.advance_us(timeout_us)
            return -1
        self.clock.advance_us(duration)
        return duration


class SimUltrasonic:
    """Ready-made HC-SR04 object for missions until you write the real driver.

    A reading blocks for the echo time, like a real HC-SR04 driver does.
    """

    def __init__(self, board):
        self.board = board

    def distance_m(self):
        distance = self.board.ultrasonic_distance()
        echo = 0.038 if distance is None else 2 * distance / Board.SPEED_OF_SOUND
        self.board.clock.advance_us(echo * 1_000_000 + 500)
        return distance

    def distance_cm(self):
        distance = self.distance_m()
        return None if distance is None else distance * 100.0

    def distance_mm(self):
        distance = self.distance_m()
        return None if distance is None else distance * 1000.0


FAKE_MODULE_NAMES = ("pyb", "utime", "time", "micropython", "ulab", "gc", "machine")


def fake_modules(board):
    return {
        "pyb": board.pyb,
        "utime": board.time,
        "time": board.time,
        "micropython": board.micropython,
        "ulab": board.ulab,
        "gc": board.gc,
        "machine": board.machine,
    }
