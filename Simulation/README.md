# Romi simulator

Predict what the Romi will do on the game track before you test it on the
real robot. The simulator runs **your real code**, the same `main.py`,
controllers, gains, lane-switch logic and `FinalTrack` state machine, against
a physics model of the robot and the track from `game-track.pdf`.

This folder runs on the PC only. Never upload it to the Romi. Nothing in
`Python Source Code Files/` is changed by the simulator.

## The three commands

```powershell
python Simulation/sim.py video
```
Simulates the full track and saves a real-time video (GIF, or MP4 if ffmpeg
is installed) with plots and data in a new folder under `Simulation/output/`.

```powershell
python Simulation/sim.py live
```
Same run, played back live in a window.

```powershell
python Simulation/sim.py tune
```
Tunes every state of `full_track` (states 1 to 18) for the fastest safe
finish. Each state has its own speed and gains in `FULL_TRACK_STATES` in
`missions.py`: speed, motor PI gains (`velocity_kp`, `velocity_ki`), and, where
the state uses them, `LineController` gains (`line_kp`, `line_ki`),
lane-switch gains, heading-hold gain, spin speed, and the wave follower's
`wave_kp`, `turn_limit` and `curve_gain`.

1. Wave search: the fastest CP5 → CP6 setting that gets past the towers.
2. Coordinate descent: one state and one setting at a time, it tries larger
   and smaller values and keeps a change only if the whole track gets faster
   (or equally fast with tighter line tracking) and stays safe on 2 random
   robots (`--trials`).
3. The final settings are checked on 5 new random robots (`--verify-trials`).
   If any fails, every speed is lowered 7% until all pass.

A run is safe only if all of these hold:
- the sensor bar never loses the tape in a line-following state
- it stays within 20 mm of the tape (`--max-error-mm`)
- the chassis stays at least 2 mm from every wave tower (`--tower-margin-mm`)
- on the wave, the bar stays within 30 mm of the tape (`--wave-max-error-mm`),
  because it has to ride outside the tape to keep the chassis off the towers
- nothing is hit
- the cup ends in the dotted circle
- the wall gap is 10 to 80 mm
- the robot ends within 40 mm and 5° of the start pose

It prints a table of every state with its time, speed and gains, and saves
everything to `Simulation/best_settings.json`, which `video` and `live` use.
A full tune takes about 8 minutes on 20 cores; `--quick` takes about 3.

## More options



From the repository folder:

```powershell
python Simulation/run_sim.py --mission line_follow
```

```powershell
python Simulation/run_sim.py --mission course_start --animate
```

```powershell
python Simulation/sweep.py --mission lane_change --param yaw_rate_gain 2 4 8
```

Each run prints a summary and opens two windows. One shows the path over the
track. The other shows wheel speeds, motor voltages, line error, heading, and
what each of the 13 line sensors saw. Add `--save` to write plots, a CSV of every
sample, the robot's printed messages, and a JSON summary to
`Simulation/output/` (git ignores this folder).

## Missions

| Mission | What it does |
| --- | --- |
| `straight` | Both wheels at one setpoint, no line. Shows drift from motor and wheel mismatch. |
| `line_follow` | Line-follows from CP0 until a distance is reached or the line is lost. |
| `lane_change` | Follows the top lane, calls `request_lane_switch(-1)`, then keeps following. |
| `course_start` | Your states 1 to 3: follow, lane change right, follow until all white. |
| `wave_section` | CP5 to CP6 only, timed. `tune` runs this. |
| `full_track` | The whole course from CP0 facing right: lane switch, garage, ultrasonic wall stop, cup push, one loop, wave, reverse into the start box, face right. |
| `final_track` | Turns on `ENABLE_FINAL_TRACK` (in memory only), presses the blue button, and lets your `FinalTrack` task drive. |

Missions live in `missions.py`. They only use the objects your robot code
has (`line_controller`, the motor tasks, `line_sensor_array`, `imu_sensor`),
so a sequence that works in a mission can be moved into `NEWfinaltrack.py`.

Useful options: `--speed 8`, `--start CP5` or `--start 1.1,0.1,180`,
`--arg before=0.3`, `--duration 20`, `--realism ideal`, `--seed 4`,
`--mode observer`, `--zoom`, `--anim-speed 2`, `--save-gif`, `--quiet`.

## Full track and video

```powershell
python Simulation/run_sim.py --mission full_track --video
```

This saves a real-time video (`video.gif`, or `video.mp4` if ffmpeg is
installed) with plots and data in a new `Simulation/output/` folder. Rendering
the GIF takes a couple of minutes. The mission's distances and speeds are
arguments of `full_track` in `missions.py` (for example
`--arg garage_entry=0.17 --arg wall_stop=0.05`). Its moves (`rotate_to`,
`drive_straight`, `reverse_arc`, `approach_wall`) only use your motor tasks,
IMU and ultrasonic, so you can copy them into `NEWfinaltrack.py`.

Two things the simulation found:
- **The wave is too tight for `LineController`.** `update_setpoints` limits
  the correction to 50% of the speed, so the robot cannot turn tighter than
  about 14 cm radius. The wave peaks are about 8 cm radius. On the wave,
  `full_track` uses `tight_line_step`, which uses the same centroid but
  allows harder steering. Add `--arg wave_with_line_controller=true` to see
  your controller lose the line there.
- **The lane switch needs a higher `yaw_rate_gain`.** At 2.0 the robot only
  reaches about half the target turn rate and runs out of lower lane.
  `full_track` uses 8 (`yaw_rate_gain` in state 2).

The cup is an 8 cm sliding cylinder (`CUP` in `sim_config.py`). The summary
reports where it ended and whether it is inside the dotted circle.

## Gains

The gains in `sim_config.py` (`GAINS`) are placeholders. Change them there,
pass `--gains VEL_KP VEL_KI LINE_KP LINE_KI`, or copy `NEWoptimal_gains.json`
from the Romi and pass `--gains-file path/to/NEWoptimal_gains.json`.
Lane-switch settings (`yaw_rate_gain`, `departure_yaw_rate`, `timeout_ms`) are
in `LANE_SWITCH`.

`sweep.py` tries every combination of the values you list and ranks them.
`--param` accepts gains, lane-switch settings, `ROBOT`/`MOTOR` settings, or
mission arguments. `--trials 5` repeats each combination with 5 random
seeds, so you can see whether a setting still works when the robot is a
little different each time.

## How it works

1. **Fake hardware** (`fake_hardware.py`). `pyb`, `utime`, `time`,
   `micropython`, `ulab` and `gc` are replaced with fakes while `main.py` runs.
   `main.py` itself is executed unchanged. It is stopped at its first
   `pri_sched()` call, and the simulator then runs that same cotask task list.
   The fakes are wired the same way as the Romi:
   - PWM channel, direction pin and sleep pin set each wheel's voltage.
   - The wheels turn the encoder timers (1440 counts/rev, 16-bit wrap).
   - The QTR ADCs read the floor under each sensor and turn it into raw values
     between your saved black and white calibration values. With the emitters
     off (PB13/PB14 low), every sensor reads dark.
   - The BNO055 is emulated at the I2C-register level. Your `BNO055` driver's
     scaling is used as-is: heading grows clockwise, gyro z is positive
     counter-clockwise.
   - The blue button (PC13) is pressed automatically for `final_track`.
   - `time.sleep()` blocks every task but the motors keep turning, just like
     on the Romi.
2. **Motor model** (`physics.py`). Each wheel is the first-order plant inside
   your observer matrices in `NEWobserver.py`: about 3.52 rad/s per volt with a
   43 ms time constant. Re-identify the motor and update `NEWobserver.py`, and
   the simulator follows.
3. **Chassis**. Differential drive with 35 mm wheels and a 141 mm track.
   Hitting the wall, a garage post or a peg stops the run.
4. **Track** (`track.py`). Geometry read from the PDF's vector data: a
   2400 x 900 mm mat, 15 mm tape, 25 mm checkpoint dots, the 1 mm garage grid,
   and the dashed and dotted circles. The sensors see a slightly blurred copy
   of the print.
5. **Timing**. Tasks run at main.py's priorities and periods. ADC sampling
   takes its real 2 ms (5 samples at 2.5 kHz). In `realistic` mode each task
   also uses some CPU time.

## Realism presets

`ideal` is a perfect robot. `realistic` (the default) adds the following,
drawn from the seed:
- ±4% motor gain mismatch
- 0.3 V of static friction
- ±0.5% wheel radius error
- start placement error of ±5 mm and ±2°
- 2% ADC noise
- gyro noise and bias, plus 0.5°/min heading drift
- 3 mm of ultrasonic noise
- task CPU time

Every value is in `sim_config.py`.

## Assumptions to check on the real robot

- **Sensor geometry**: 4 mm pitch and the sensor row 75 mm ahead of the axle
  (`ROBOT["sensor_pitch"]`, `ROBOT["sensor_forward"]`). Line-following
  stability depends heavily on both, so measure them.
- **Sensor order**: sensor1 (ADC on PC2) is on the robot's left. If line
  following goes unstable in the sim but works on the robot, flip
  `sensor_index0_on_left`.
- **Ultrasonic**: the HC-SR04 sits 20 mm back from the chassis front, has a
  ±15° beam, and gets no echo from flat walls hit at more than 50°. Until you
  write a driver, missions can use `robot.ultrasonic.distance_cm()`. To test
  your own pin-level driver, set `WIRING["ultrasonic_trig_pin"]` and
  `["ultrasonic_echo_pin"]`. Polling the echo pin and `machine.time_pulse_us`
  both work.
- **Physical obstacles**: the wall, the eight black garage posts and the three
  towers along the wave (the dotted circles, 27.5 mm radius) are solid.
  Touching a tower counts as knocking it over and ends the run. The cup is the
  only movable object.
- **Curve compensation on the wave**: when following the line, the robot's
  centre cuts inside each curve. That alone hits the towers. The wave follower
  aims the sensor bar toward the outside of the turn by `curve_gain` × gyro
  yaw rate (sensor positions per rad/s), so the chassis stays nearer the tape.
- **Validation**: compare a sim run against a logged real run, such as a
  motor step response or a straight drive, and adjust `MOTOR` and the realism
  values until they match.

## Tests

`tests/test_simulation.py` runs with the other tests:

```powershell
python -B -m unittest discover -s tests
```
