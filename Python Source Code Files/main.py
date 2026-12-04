
# =============================================================================
# PC SIMULATOR COMMANDS (run these on the PC, in a VS Code terminal opened in
# the Mechatronics-II-Romi-Code folder; they are comments, so the Romi ignores them)
# All simulator code lives in the Simulation/ folder. Never upload it to the Romi.
# =============================================================================
#
# 1. SAVE FULL VIDEO: simulate the whole track (CP0 facing right, lane switch,
#    garage + ultrasonic wall stop, cup push, one loop, wave, reverse into the
#    start box, face right) and save a real-time video plus plots and data in
#    a new folder under Simulation/output/:

#    python Simulation/sim.py video
#
# 2. SEE VIDEO LIVE: same full-track run, played back live in a window:

#    python Simulation/sim.py live
#
# 3. GENERATE BEST GAINS AND SPEEDS: tune the speed, motor PI gains and line
#    gains of EVERY state (1-18) for the fastest full-track time that never
#    loses or sways more than 20 mm off the line, keeps 2 mm from the wave
#    towers, hits nothing, gets the cup in the circle and ends at the start.
#    Prints a table of each state with its best speed and gains and saves it
#    to Simulation/best_settings.json, which commands 1 and 2 then use
#    (takes about 8 minutes on 20 cores; add --quick for a rough 3-minute version):

#    python Simulation/sim.py tune --quick
#
# (First time on a new PC: python -m pip install matplotlib numpy)
# =============================================================================

# Push changes to GitHub from the project folder:
#
# git add .
# git commit -m "Describe your changes"
# git push origin main
#
# Run the test code in the project folder:
# python -B -m unittest discover -s tests



import gc
from time import sleep

gc.collect()
from pyb import Pin, Timer, I2C
gc.collect()
import NEWimu_calibration
gc.collect()
import NEWgains
gc.collect()
import NEWtaskuser
gc.collect()
import cotask
gc.collect()
import array
gc.collect()
import NEWline_calibration
gc.collect()
from NEWimudriver import BNO055
gc.collect()
from NEWdrive import MotorDriver, WheelEncoder, MotorControlTask
gc.collect()
from NEWlinecontrol import LineSensorArray, LineController
gc.collect()
from NEWfinaltrack import FinalTrack, UltrasonicSensor
gc.collect()


def make_float_log(size):
    gc.collect()
    values = array.array('f')
    for _ in range(size):
        values.append(0.0)
    return values




# ----- Motor setup -----
pwm_timer = Timer(1, freq=20_000)
left_motor_driver = MotorDriver(Pin.cpu.A8, Pin.cpu.B7, Pin.cpu.B6, pwm_timer, 1, 1)
right_motor_driver = MotorDriver(Pin.cpu.A9, Pin.cpu.B2, Pin.cpu.A10, pwm_timer, 2, 1)


# ----- Encoder hardware setup -----
left_encoder_timer = Timer(3, prescaler=0, period=65535)
left_encoder_timer.channel(1, pin=Pin.cpu.B4, mode=Timer.ENC_AB)
left_encoder_timer.channel(2, pin=Pin.cpu.B5, mode=Timer.ENC_AB)

right_encoder_timer = Timer(2, prescaler=0, period=65535)
right_encoder_timer.channel(1, pin=Pin.cpu.A15, mode=Timer.ENC_AB)
right_encoder_timer.channel(2, pin=Pin.cpu.B3, mode=Timer.ENC_AB)

# IMU setup
imu_i2c = I2C(2, I2C.MASTER, baudrate=100000)
imu_sensor = BNO055(imu_i2c)
chip_id = imu_sensor.read_chip_id()
if chip_id != 0xA0:
    print("Warning: BNO055 chip ID is incorrect. Check IMU wiring before driving.")

# Ultrasonic sensor setup
ultrasonic_sensor = UltrasonicSensor(trigger_pin=Pin.cpu.C8, echo_pin=Pin.cpu.C9, timeout_us=12000)

gc.collect()
left_wheel_encoder = WheelEncoder(left_encoder_timer, direction=-1)
right_wheel_encoder = WheelEncoder(right_encoder_timer, direction=-1)

# Preallocate arrays for five seconds of 20 ms motor data.
size = 100
motor_log_position = make_float_log(size)
motor_log_velocity = make_float_log(size)
motor_log_time = make_float_log(size)
motor_log_voltage = make_float_log(size)
motor_log_setpoint = make_float_log(size)
motor_log_estimated_velocity = make_float_log(size)
    
gc.collect()  # Run garbage collection to free up memory before starting tasks 

# Create motor, line, outer-controller, and user-interface objects.
left_motor_task = MotorControlTask(right_motor_driver, right_wheel_encoder, motor_log_time, motor_log_position, motor_log_velocity, motor_log_voltage, motor_log_setpoint, motor_log_estimated_velocity)
right_motor_task = MotorControlTask(left_motor_driver, left_wheel_encoder, motor_log_time, motor_log_position, motor_log_velocity, motor_log_voltage, motor_log_setpoint, motor_log_estimated_velocity)
line_sensor_array = LineSensorArray(motor_log_time, motor_log_position, motor_log_velocity)
line_controller = LineController(left_motor_task, right_motor_task, line_sensor_array, imu_sensor)
user_interface = NEWtaskuser.TaskUser(left_motor_task, right_motor_task, line_controller, line_sensor_array, imu_sensor)
final_track = FinalTrack(left_motor_task, right_motor_task, line_sensor_array, imu_sensor, ultrasonic_sensor, line_controller)
gc.collect()



try:
    channels = list(range(1, 14))
    min_span = 50
    line_calibration_data = NEWline_calibration.load_calibration("NEWline_calibration.json", channels, min_span)

    line_sensor_array.black_values = line_calibration_data["black"]
    line_sensor_array.white_values = line_calibration_data["white"]
        
    print("Loaded NEWline_calibration.json.")
    print("Black values:", line_sensor_array.black_values)
    print("White values:", line_sensor_array.white_values)
            

except OSError:
    print("No saved line calibration found. Press C to calibrate.")

except ValueError as error:
    print("Saved line calibration is invalid:", error)
    print("Press C to calibrate.")
    
imu_sensor.operating_mode_configuration()
imu_sensor.wait_for_mode()
imu_sensor.configure_degree_units()

try:
    imu_calibration_data = NEWimu_calibration.load_calibration("NEWimu_calibration.json")
    imu_sensor.calibration_profile_write(imu_calibration_data)
    print("Loaded NEWimu_calibration.json.")
    print("IMU profile:", imu_calibration_data)

except OSError:
    print("No saved IMU calibration found. Press I to calibrate.")

except ValueError as error:
    print("Saved IMU calibration is invalid:", error)
    print("Press I to recalibrate the IMU.")

imu_sensor.operating_mode_imuplus()
imu_sensor.wait_for_mode()

try:
    optimal_gains = NEWgains.load_gains("NEWoptimal_gains.json")
    user_interface.apply_gains(optimal_gains)
    print("Loaded NEWoptimal_gains.json.")

except OSError:
    print("No saved gains found. Press G to enter and save gains.")

except ValueError as error:
    print("Saved gains are invalid:", error)
    print("Press G to enter and save gains.")

user_interface.print_help()

# Multitasking setup
cotask.task_list.append(
cotask.Task(line_controller.run(),
            name="Line/Outer Control",
            priority=3,
            period=20,
            profile=True))

cotask.task_list.append(
cotask.Task(left_motor_task.run(),
            name="Left Motor Task",
            priority=2,
            period=20,
            profile=True))

cotask.task_list.append(
cotask.Task(right_motor_task.run(),
            name="Right Motor Task",
            priority=2,
            period=20,
            profile=True))

cotask.task_list.append(
cotask.Task(user_interface.run(),
            name="User Input Task",
            priority=0,
            period=1,
            profile=True))

cotask.task_list.append(
cotask.Task(final_track.run(),
            name="Final Track Task",
            priority=4,
            period=20,
            profile=True))

cotask.task_list.append(
cotask.Task(ultrasonic_sensor.run(),
            name="Ultrasonic Sensor Task",
            priority=2,
            period=80,
            profile=True))




try:
    while True:
        cotask.task_list.pri_sched()


except KeyboardInterrupt:
    print("KeyboardInterrupt detected. Stopping the motors.")

finally:
    left_motor_driver.set_effort(0)
    right_motor_driver.set_effort(0)
    left_motor_driver.disable()
    right_motor_driver.disable()
    line_sensor_array.disable_emitters()
    print(cotask.task_list.profile())
    

    
