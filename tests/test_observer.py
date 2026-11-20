import importlib.util
import os
import sys
import types
import unittest


PROJECT_ROOT = os.path.dirname(os.path.dirname(__file__))
SOURCE_ROOT = os.path.join(PROJECT_ROOT, "Python Source Code Files")


class FakeArray:

    def __init__(self, values):
        self.values = values

    def __getitem__(self, index):
        if isinstance(index, tuple):
            return self.values[index[0]][index[1]]
        return self.values[index]

    def __setitem__(self, index, value):
        self.values[index] = value


class FakeNumpy:

    @staticmethod
    def array(values):
        return FakeArray(values)


class FakeTime:

    def __init__(self):
        self.microseconds = 0

    def advance(self, milliseconds):
        self.microseconds += milliseconds * 1000

    def ticks_us(self):
        return self.microseconds

    def ticks_diff(self, new, old):
        return new - old


class FakeMotorDriver:

    def __init__(self):
        self.enabled = False
        self.efforts = []

    def enable(self):
        self.enabled = True

    def disable(self):
        self.enabled = False

    def set_effort(self, effort):
        self.efforts.append(effort)


class FakeWheelEncoder:

    def __init__(self):
        self.elapsed_time = 0.02
        self.position = 0.0
        self.velocity = 0.0

    def update(self):
        self.position += 0.01

    def zero(self):
        self.position = 0.0

    def get_position(self):
        return self.position

    def get_velocity(self):
        return self.velocity


def load_module(name):
    path = os.path.join(SOURCE_ROOT, name + ".py")
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


class ObserverTests(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        ulab = types.ModuleType("ulab")
        ulab.numpy = FakeNumpy()
        sys.modules["ulab"] = ulab
        cls.observer_module = load_module("NEWobserver")

    def test_observer_one_step_uses_voltage_and_position(self):
        observer = self.observer_module.WheelObserver()
        observer.reset(0.0)
        observer.update(1.0, 0.2)

        self.assertAlmostEqual(observer.estimated_velocity(), 2.147593953829000)
        self.assertAlmostEqual(observer.estimated_position(), 0.145814106027583)
        self.assertAlmostEqual(observer.estimated_disturbance(), 23.280899653008020)

    def test_observer_matrix_tracks_a_20_ms_position_ramp(self):
        observer = self.observer_module.WheelObserver()
        observer.reset(0.0)
        velocity_rad_s = 2.0
        sample_period_s = 0.020
        position_rad = 0.0

        for _ in range(300):
            position_rad += velocity_rad_s * sample_period_s
            observer.update(0.0, position_rad)

        self.assertAlmostEqual(
            observer.estimated_velocity(), velocity_rad_s, places=3)

    def test_observers_keep_independent_state(self):
        left_observer = self.observer_module.WheelObserver()
        right_observer = self.observer_module.WheelObserver()
        left_observer.reset(0.0)
        right_observer.reset(1.0)
        left_observer.update(1.0, 0.2)

        self.assertEqual(right_observer.estimated_position(), 1.0)
        self.assertEqual(right_observer.estimated_velocity(), 0.0)

    def test_voltage_conversion_clips_to_the_driver_range(self):
        voltage = self.observer_module.duty_to_limited_voltage(150.0, 7.2)
        self.assertEqual(voltage, 7.2)
        voltage = self.observer_module.duty_to_limited_voltage(-50.0, 8.0)
        self.assertEqual(voltage, -4.0)

    def test_discrete_pi_holds_and_unwinds_its_integral(self):
        controller = self.observer_module.DiscretePIController(1.0, 2.0)
        self.assertEqual(controller.update(1.0, 0.0), 1.0)
        self.assertAlmostEqual(controller.integral_error, 0.02)

        controller.integral_error = 10.0
        self.assertEqual(controller.update(0.0, 1.0), 7.2)
        self.assertAlmostEqual(controller.integral_error, 9.98)


class ObserverMotorTaskTests(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        ulab = types.ModuleType("ulab")
        ulab.numpy = FakeNumpy()
        sys.modules["ulab"] = ulab
        pyb = types.ModuleType("pyb")
        pyb.Pin = object
        pyb.Timer = object
        sys.modules["pyb"] = pyb
        cls.drive_module = load_module("NEWdrive")

    def test_motor_task_logs_current_estimate_and_updates_observer(self):
        clock = FakeTime()
        self.drive_module.time = clock
        logs = [[0.0] * 2 for _ in range(6)]
        motor_task = self.drive_module.MotorControlTask(
            FakeMotorDriver(),
            FakeWheelEncoder(),
            *logs
        )
        motor_task.set_gains(1.0, 0.0)
        motor_task.start(5.0)
        runner = motor_task.run()

        clock.advance(20)
        next(runner)

        self.assertEqual(motor_task.log_estimated_velocity[0], 0.0)
        self.assertNotEqual(motor_task.observer.estimated_velocity(), 0.0)
        self.assertAlmostEqual(motor_task.input_voltage, 5.0)

        motor_task.set_observer_feedback(True)
        self.assertTrue(motor_task.observer_feedback_enabled)
        self.assertFalse(motor_task.discrete_pi_enabled)
        motor_task.set_discrete_pi(True)
        self.assertTrue(motor_task.discrete_pi_enabled)
        self.assertFalse(motor_task.observer_feedback_enabled)

        motor_task.set_logging_enabled(False)
        motor_task.start(5.0)
        clock.advance(20)
        next(runner)
        self.assertEqual(motor_task.sample_index, 0)


if __name__ == "__main__":
    unittest.main()
