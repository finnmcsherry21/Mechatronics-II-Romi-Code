import gc

gc.collect()
from ulab import numpy as np
gc.collect()

# 24 ms observer matrices retained for comparison only.
# Ao_24_MS = np.array([
#     [0.57078215126492093, -4.7234576999007682, 0.018370523925861384],
#     [0.018370523925861377, 0.24700177289420655, 0.00024094157597313314],
#     [0, -129.33207745709387, 1],
# ])
# Bo_24_MS = np.array([
#     [1.5108468275474782, 4.7234576999007682],
#     [0.019815755780967958, 0.75299822710579345],
#     [0, 129.33207745709387],
# ])

# 20 ms observer matrices. They match SAMPLE_PERIOD_S below.
Ao = np.array([[0.626698497253752, -4.167863320811031, 0.015977304317539],
               [0.015977304317539, 0.341728913873389, 1.721713752093125e-04],
               [0, -1.164044982650401e+02, 1]])

Bo = np.array([[1.314021289666794, 4.167863320811031],
               [0.014159888802261, 0.658271086126611],
               [0, 1.164044982650401e+02]])

Co = np.array([[1, 0, 0],
               [0, 1, 0],
               [0, 0, 1]])

Do = np.array([[0, 0],
               [0, 0],
               [0, 0]])

zeta = 0.9
t_set = 0.3
x_h = .1
w = 4/(zeta * t_set)

SAMPLE_PERIOD_S = 0.020
BATTERY_VOLTAGE_REFERENCE_V = 7.2
MAX_DRIVER_DUTY_PERCENT = 100.0
POSITION_STATE = 1
VELOCITY_STATE = 0
DISTURBANCE_STATE = 2
VOLTAGE_INPUT = 0
POSITION_MEASUREMENT = 1


def clamp(value, minimum, maximum):
    return max(minimum, min(maximum, float(value)))


def duty_to_limited_voltage(duty_percent, battery_voltage=BATTERY_VOLTAGE_REFERENCE_V):
    limited_duty = clamp(duty_percent, -MAX_DRIVER_DUTY_PERCENT, MAX_DRIVER_DUTY_PERCENT)
    return limited_duty * float(battery_voltage) / MAX_DRIVER_DUTY_PERCENT


class WheelObserver:
    def __init__(self, state_matrix=Ao, input_matrix=Bo):
        self.state_matrix = state_matrix
        self.input_matrix = input_matrix
        self.x_hat = np.array([0.0, 0.0, 0.0])
        self.x_next = np.array([0.0, 0.0, 0.0])
        self.input_vector = np.array([0.0, 0.0])

    def reset(self, measured_position_rad):
        measured_position_rad = float(measured_position_rad)
        self.x_hat[POSITION_STATE] = measured_position_rad
        self.x_hat[VELOCITY_STATE] = 0.0
        self.x_hat[DISTURBANCE_STATE] = 0.0
        self.x_next[POSITION_STATE] = measured_position_rad
        self.x_next[VELOCITY_STATE] = 0.0
        self.x_next[DISTURBANCE_STATE] = 0.0
        self.input_vector[VOLTAGE_INPUT] = 0.0
        self.input_vector[POSITION_MEASUREMENT] = measured_position_rad

    def estimated_position(self):
        return self.x_hat[POSITION_STATE]

    def estimated_velocity(self):
        return self.x_hat[VELOCITY_STATE]

    def estimated_disturbance(self):
        return self.x_hat[DISTURBANCE_STATE]

    def update(self, limited_voltage, measured_position_rad):
        limited_voltage = float(limited_voltage)
        measured_position_rad = float(measured_position_rad)
        self.input_vector[VOLTAGE_INPUT] = limited_voltage
        self.input_vector[POSITION_MEASUREMENT] = measured_position_rad

        velocity = self.x_hat[VELOCITY_STATE]
        position = self.x_hat[POSITION_STATE]
        disturbance = self.x_hat[DISTURBANCE_STATE]
        a = self.state_matrix
        b = self.input_matrix

        self.x_next[VELOCITY_STATE] = (
            a[0, 0] * velocity + a[0, 1] * position +
            a[0, 2] * disturbance +
            b[0, 0] * limited_voltage +
            b[0, 1] * measured_position_rad
        )

        self.x_next[POSITION_STATE] = (
            a[1, 0] * velocity + a[1, 1] * position +
            a[1, 2] * disturbance +
            b[1, 0] * limited_voltage +
            b[1, 1] * measured_position_rad
        )

        self.x_next[DISTURBANCE_STATE] = (
            a[2, 0] * velocity + a[2, 1] * position +
            a[2, 2] * disturbance +
            b[2, 0] * limited_voltage +
            b[2, 1] * measured_position_rad
        )

        self.x_hat, self.x_next = self.x_next, self.x_hat
        return self.estimated_velocity()

    def one_step(self, limited_voltage, measured_position_rad):
        current_output = self.estimated_velocity()
        self.update(limited_voltage, measured_position_rad)
        return current_output, (self.estimated_position(), self.estimated_velocity(), self.estimated_disturbance())


class DiscretePIController:
    def __init__(self, proportional_gain, integral_gain,
                 sample_period_s=SAMPLE_PERIOD_S,
                 minimum_voltage=-BATTERY_VOLTAGE_REFERENCE_V,
                 maximum_voltage=BATTERY_VOLTAGE_REFERENCE_V):
        self.proportional_gain = float(proportional_gain)
        self.integral_gain = float(integral_gain)
        self.sample_period_s = float(sample_period_s)
        self.minimum_voltage = float(minimum_voltage)
        self.maximum_voltage = float(maximum_voltage)
        self.integral_error = 0.0

        if self.proportional_gain < 0.0 or self.integral_gain < 0.0:
            raise ValueError("PI gains must be non-negative")
        if self.sample_period_s <= 0.0:
            raise ValueError("Sample period must be positive")
        if self.minimum_voltage >= self.maximum_voltage:
            raise ValueError("Minimum voltage must be less than maximum voltage")

    def reset(self):
        self.integral_error = 0.0

    def update(self, setpoint_rad_s, estimated_velocity_rad_s):
        error = float(setpoint_rad_s) - float(estimated_velocity_rad_s)
        requested_voltage = (
            self.proportional_gain * error +
            self.integral_gain * self.integral_error
        )
        limited_voltage = clamp(requested_voltage,
                                self.minimum_voltage,
                                self.maximum_voltage)
        saturation_residual = limited_voltage - requested_voltage

        if saturation_residual == 0.0 or error * saturation_residual > 0.0:
            self.integral_error += error * self.sample_period_s

        return limited_voltage
