"""Every tunable number the Romi simulator uses.

Edit this file to change gains, robot geometry, or how realistic the
simulation is. Nothing here is uploaded to the Romi.

Units: metres, seconds, radians, volts unless the name says otherwise.
"""

import copy


# ---------------------------------------------------------------------------
# Controller gains (same four values as NEWoptimal_gains.json on the Romi).
# These are PLACEHOLDERS. Replace them with your real gains, or pass
# --gains-file path/to/NEWoptimal_gains.json on the command line.
# ---------------------------------------------------------------------------
GAINS = {
    "velocity_kp": 0.1875,   # V per rad/s   (value from NEWPC_auto_plotter.py)
    "velocity_ki": 3.75,     # V per rad      (value from NEWPC_auto_plotter.py)
    "line_kp": 1.0,          # rad/s per sensor index of centroid error
    "line_ki": 0.0,          # rad/s per (sensor index * s)
}

# Inner-loop mode, same names as TaskUser.set_observer_mode():
# "baseline" (encoder PI), "observer" (PI on observer velocity),
# "observer_pi" (discrete PI on observer velocity).
CONTROL_MODE = "baseline"

# Lane-switch settings that LaneSwitchController exposes as attributes.
# None keeps the value written in NEWlinecontrol.py.
LANE_SWITCH = {
    "yaw_rate_gain": None,
    "departure_yaw_rate": None,
    "timeout_ms": None,
}


# ---------------------------------------------------------------------------
# Robot geometry (Pololu Romi chassis).
# ---------------------------------------------------------------------------
ROBOT = {
    "wheel_radius": 0.035,        # 70 mm wheels
    "track_width": 0.141,         # wheel centre to wheel centre
    "body_radius": 0.0815,        # 163 mm chassis
    # QTR line sensor bar on the front of the chassis.
    "sensor_count": 13,
    "sensor_pitch": 0.004,        # 4 mm between sensors (your best guess)
    "sensor_forward": 0.075,      # sensor row, distance ahead of the axle
    "sensor_index0_on_left": True,  # sensor1 (ADC C2) is the robot's left end
    "sensor_spot_sigma": 0.0015,  # blur of each sensor's view of the floor
    # HC-SR04 ultrasonic sensor, mounted ~2 cm back from the chassis front.
    "ultrasonic_forward": 0.0815 - 0.020,
    "ultrasonic_half_angle_deg": 15.0,
    "ultrasonic_min_range": 0.02,
    "ultrasonic_max_range": 4.0,
    "ultrasonic_max_incidence_deg": 50.0,  # flat walls past this angle give no echo
}


# ---------------------------------------------------------------------------
# Motor model. The wheel dynamics come straight from the plant inside your
# observer matrices in NEWobserver.py (Ao + L*C), so if you re-identify the
# motor and update NEWobserver.py, the simulator follows automatically.
#   omega[k+1] = pole * omega[k] + gain * V[k]   (20 ms step)
# Set either value to a number here to override it.
# ---------------------------------------------------------------------------
MOTOR = {
    "pole": None,           # None = Ao[0, 0] from NEWobserver.py
    "gain": None,           # None = Bo[0, 0] from NEWobserver.py
    "battery_voltage": 7.2,  # actual battery voltage behind 100% PWM
    "coast_decay_factor": 0.4,  # how fast a disabled (coasting) wheel slows vs. powered
}


# ---------------------------------------------------------------------------
# Realism. "ideal" is a perfect robot. "realistic" adds the imperfections a
# real Romi has; each run draws new random values from the seed.
# ---------------------------------------------------------------------------
REALISM = "realistic"
SEED = 1

REALISM_PRESETS = {
    "ideal": {
        "motor_gain_spread": 0.0,        # +/- fraction between the two motors
        "motor_static_friction_v": 0.0,  # volts lost to friction
        "wheel_radius_spread": 0.0,      # +/- fraction per wheel
        "start_position_error": 0.0,     # m, placement error at the start
        "start_heading_error_deg": 0.0,
        "line_adc_noise": 0.0,           # fraction of black-white span
        "imu_rate_noise": 0.0,           # rad/s, standard deviation
        "imu_rate_bias": 0.0,            # rad/s, max constant gyro bias
        "imu_heading_drift_deg_per_min": 0.0,
        "ultrasonic_noise": 0.0,         # m, standard deviation
        "task_cost_us": {},              # CPU time charged per task run
    },
    "realistic": {
        "motor_gain_spread": 0.04,
        "motor_static_friction_v": 0.3,
        "wheel_radius_spread": 0.005,
        "start_position_error": 0.005,
        "start_heading_error_deg": 2.0,
        "line_adc_noise": 0.02,
        "imu_rate_noise": 0.005,
        "imu_rate_bias": 0.003,
        "imu_heading_drift_deg_per_min": 0.5,
        "ultrasonic_noise": 0.003,
        "task_cost_us": {
            "Line/Outer Control": 1200,  # plus 2 ms of ADC sampling, modelled separately
            "Left Motor Task": 600,
            "Right Motor Task": 600,
            "Final Track Task": 300,
            "Mission": 300,
            "User Input Task": 40,
        },
    },
}


# ---------------------------------------------------------------------------
# Hardware wiring. Must match main.py. "left"/"right" mean the PHYSICAL
# wheels: in main.py left_motor_task drives the hardware named
# right_motor_driver (PWM channel 2), and vice versa.
# ---------------------------------------------------------------------------
WIRING = {
    "left": {"pwm_timer": 1, "pwm_channel": 2, "dir_pin": "B2", "sleep_pin": "A10", "encoder_timer": 2},
    "right": {"pwm_timer": 1, "pwm_channel": 1, "dir_pin": "B7", "sleep_pin": "B6", "encoder_timer": 3},
    "dir_low_is_forward": True,     # MotorDriver: positive effort sets the dir pin low
    "encoder_counts_per_rev": 1440,  # 12 CPR x 120:1 gearbox, as in WheelEncoder
    "encoder_forward_sign": -1,     # counts fall when driving forward (WheelEncoder direction=-1)
    "line_sensor_pins": ["C2", "C3", "A0", "A1", "A4", "B0", "C1", "C0", "A6", "C4", "C5", "A7", "B1"],
    "emitter_pins": ["B13", "B14"],
    "button_pin": "C13",
    "imu_address": 0x28,
    # Pin-level HC-SR04 emulation for when you write the real driver.
    # Set these to the pins you wire TRIG and ECHO to.
    "ultrasonic_trig_pin": None,
    "ultrasonic_echo_pin": None,
}


# ---------------------------------------------------------------------------
# Track options.
# ---------------------------------------------------------------------------
TRACK = {
    "raster_mm": 1.0,           # floor image resolution
    "posts_are_physical": True,  # the black squares at the garage corners
    "pegs_are_physical": True,   # the three dotted circles along the wave are towers
    "peg_radius": 0.0275,        # outer edge of the dotted ring (25 mm ring + 2.5 mm dots)
}


# The cup the Romi pushes from the dashed circle to the dotted circle.
# It slides when the chassis touches it (no tipping or spinning).
CUP = {
    "enabled": True,
    "x": 2.025, "y": 0.225,          # starts in the dashed circle
    "radius": 0.040,                 # 8 cm diameter
    "target_x": 2.275, "target_y": 0.225,
    "target_radius": 0.075,          # cup centre must end inside the large dotted circle (R 75 mm)
    "chassis_friction": 0.4,         # cup-to-chassis friction (0 = frictionless, slides off easily)
}


# ---------------------------------------------------------------------------
# Simulation loop.
# ---------------------------------------------------------------------------
SIM = {
    "physics_step_us": 1000,    # longest physics step
    "record_period_s": 0.010,   # logging rate for plots
    "duration_s": 40.0,         # default time limit
    "settle_after_done_s": 0.5,  # keep simulating briefly after a mission ends
    "include_user_task": True,  # run TaskUser's 1 ms task like main.py does
    "stop_on_collision": True,
    "button_press_s": 0.5,      # when the blue button gets pressed (final_track)
}

# Named start poses (x m, y m, heading deg; heading 0 = +x, CCW positive).
START_POSES = {
    "CP0": (0.100, 0.800, 0.0),
    "CP1": (1.300, 0.600, 0.0),
    "CP2": (2.075, 0.800, 0.0),
    "CP3": (1.775, 0.100, 180.0),
    "CP4A": (1.300, 0.100, 180.0),
    "CP5": (1.100, 0.100, 180.0),
    "CP6": (0.200, 0.100, 180.0),
    "CP7": (0.400, 0.500, 180.0),
}


def build(**overrides):
    """Return a deep copy of every setting, with dictionary overrides merged in."""
    config = {
        "GAINS": copy.deepcopy(GAINS),
        "CONTROL_MODE": CONTROL_MODE,
        "LANE_SWITCH": copy.deepcopy(LANE_SWITCH),
        "ROBOT": copy.deepcopy(ROBOT),
        "MOTOR": copy.deepcopy(MOTOR),
        "REALISM": REALISM,
        "SEED": SEED,
        "REALISM_PRESETS": copy.deepcopy(REALISM_PRESETS),
        "WIRING": copy.deepcopy(WIRING),
        "TRACK": copy.deepcopy(TRACK),
        "CUP": copy.deepcopy(CUP),
        "SIM": copy.deepcopy(SIM),
        "START_POSES": copy.deepcopy(START_POSES),
    }
    for key, value in overrides.items():
        if isinstance(config.get(key), dict) and isinstance(value, dict):
            config[key].update(value)
        else:
            config[key] = value
    config["NOISE"] = copy.deepcopy(config["REALISM_PRESETS"][config["REALISM"]])
    return config
