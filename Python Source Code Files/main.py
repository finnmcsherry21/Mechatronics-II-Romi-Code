
# =============================================================================
# PC SIMULATOR COMMANDS (run these on the PC, in a VS Code terminal opened in
# the Mechatronics-II-Romi-Code folder; they are comments, so the Romi ignores them)
# All simulator code lives in the Simulation/ folder. Never upload it to the Romi.
# =============================================================================
#
# Get the latest code before running anything:
# git pull
#
# Install the PC packages the simulator needs (first time only):
# python -m pip install matplotlib numpy
#
# FULL TRACK: start at CP0 facing right, lane switch, garage + ultrasonic wall
# stop, push the cup, one loop, wave, reverse into the start box, face right.
# Saves a real-time video (GIF, or MP4 if ffmpeg is installed) plus plots and
# data to Simulation/output/:
# python Simulation/run_sim.py --mission full_track --video
#
# Same full track, but watch it live in a window instead of saving a video:
# python Simulation/run_sim.py --mission full_track --animate
#
# Full track using your LineController on the wave too (shows its turn limit):
# python Simulation/run_sim.py --mission full_track --arg wave_with_line_controller=true
#
# Run YOUR FinalTrack class from NEWfinaltrack.py (presses the blue button for you):
# python Simulation/run_sim.py --mission final_track --video
#
# Simple line follow from CP0, then show the path and signal plots:
# python Simulation/run_sim.py --mission line_follow
#
# States 1-3 of the plan (follow, lane change right, follow until white), animated:
# python Simulation/run_sim.py --mission course_start --animate
#
# Lane change only; save plots, data and an animated GIF to Simulation/output/:
# python Simulation/run_sim.py --mission lane_change --save-gif
#
# Drive straight with no line to see drift from motor/wheel mismatch:
# python Simulation/run_sim.py --mission straight
#
# Try your own gains (velocity Kp, velocity Ki, line Kp, line Ki):
# python Simulation/run_sim.py --mission course_start --gains 0.2 4 1.5 0.1
#
# Use the gains saved on the Romi (copy NEWoptimal_gains.json to the PC first):
# python Simulation/run_sim.py --mission full_track --gains-file NEWoptimal_gains.json
#
# Perfect robot with no noise or mismatch, for comparison:
# python Simulation/run_sim.py --mission full_track --realism ideal
#
# Compare several values of a setting and rank them:
# python Simulation/sweep.py --mission lane_change --param yaw_rate_gain 2 4 8
#
# Check that the full track still works with 5 different random robots:
# python Simulation/sweep.py --mission full_track --param speed 10 --trials 5
#
# List every simulator option:
# python Simulation/run_sim.py --help
#
# Default gains, robot measurements and realism live in Simulation/sim_config.py.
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
ultrasonic_sensor = UltrasonicSensor(trigger_pin="PINHERE",echo_pin="PINHERE")


gc.collect()
left_wheel_encoder = WheelEncoder(left_encoder_timer, direction=-1)
right_wheel_encoder = WheelEncoder(right_encoder_timer, direction=-1)

# Preallocate arrays for five seconds of 20 ms motor data.
size = 250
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
            priority=1,
            period=20,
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
    

    
