# Autonomous Romi: Real-Time Control on a Microcontroller

**Finn McSherry · ME 4305 Mechatronics II · Cal Poly, Fall 2026**
<!-- TODO: add partner credit, e.g. "with <partner name>" -->

A Pololu Romi differential-drive robot that runs a timed obstacle course on its own: line following, an IMU-guided lane change, a garage, an ultrasonic stop at a wall, a cup push, a full loop, and a wave section between towers, then back into the start box. All firmware is MicroPython on an STM32L476RG (Nucleo-64), written from the register and timer level up. There is no RTOS and no robotics library.

**[Project portfolio page](https://finnmcsherry21.github.io/Mechatronics-II-Romi-Code/)** · **[Interactive full-course replay](https://finnmcsherry21.github.io/Mechatronics-II-Romi-Code/interactive/replay.html)** · **[Lane-change playground](https://finnmcsherry21.github.io/Mechatronics-II-Romi-Code/interactive/lane-change.html)** · **[Source code (this repo)](https://github.com/finnmcsherry21/Mechatronics-II-Romi-Code)**

<!-- TODO: official full-course run video goes here -->

### Demonstration videos (hardware)

| Official Run | IMU testing | IR line-sensor testing | Line following |
| :---: | :---: | :---: | :---: |
| [![Official Run](https://youtube.com/shorts/SVuECWp1M2g?is=YAa1N_ut3Q_EZ4dI)]https://www.youtube.com/shorts/SVuECWp1M2g)
[![IMU testing](https://img.youtube.com/vi/m9fV6bM_3O8/hqdefault.jpg)](https://youtube.com/shorts/m9fV6bM_3O8) | [![IR sensor testing](https://img.youtube.com/vi/RjccSYLo_Yk/hqdefault.jpg)](https://youtube.com/shorts/RjccSYLo_Yk) | [![Line following](https://img.youtube.com/vi/WKRN5IU0Hq8/hqdefault.jpg)](https://youtube.com/shorts/WKRN5IU0Hq8) |

| Area | What I built |
| --- | --- |
| Embedded I/O | 20 kHz PWM motor drive, hardware quadrature decoding with 16-bit rollover handling, timed multi-channel ADC sampling, I²C IMU driver, ultrasonic time-of-flight |
| Control | Cascaded loops: wheel-velocity PI with anti-windup, line-position PI, IMU yaw-rate loop |
| Estimation | Discrete Luenberger observer with a disturbance state; encoder + IMU dead reckoning |
| Real-time software | Cooperative multitasking with generator tasks, a priority scheduler, and a profiler |
| Autonomy | A 26-state finite state machine. Each state ends on a sensor event (distance, heading, line pattern, range, accumulated turn angle) |
| Modelling & tools | Measured a motor model; built a PC simulator that runs the unmodified firmware to get a first guess at speeds and gains; unit tests |

---

## 1. Strategy: the course as a sequence of sensor-triggered moves

![Track plan](docs/images/track_plan.jpeg)
*Our planned route over the game track (numbers are maneuvers in order).*

The strategy uses a small set of reusable **motion types** and a small set of **end conditions**. Each course segment is one pairing of the two, so every segment is a single line of logic and can be tuned on its own.

| Motion type | What drives the wheels | Typical end condition (sensor) |
| --- | --- | --- |
| `line_follow` | Line PI → differential wheel setpoints | `distance_traveled` (encoders), `all_white` / `all_black` (QTR array), `turn_angle` (IMU) |
| `lane_change` | IMU yaw-rate loop, line sensors off | Dead-reckoned lateral offset reaches 0.20 m |
| `dead_reckon` | Fixed left/right wheel speeds | `distance_traveled` or `heading_reached` |
| `rotate` | Opposite wheel speeds (spin) or one wheel stopped (pivot) | `heading_reached` (IMU, ±2°) |
| `ultrasonic_approach` | Fixed wheel speeds toward the wall | `wall_distance` (HC-SR04) |

```mermaid
stateDiagram-v2
    direction TB
    [*] --> S0
    S0: 0 · Wait (record IMU heading reference)
    S0 --> S05: blue button (PC13)
    S05: 0.5 · 3-2-1 countdown (non-blocking)
    S05 --> S1: countdown done
    S1: 1 · Line follow
    S1 --> S2: encoders, distance reached
    S2: 2 · Lane change right
    S2 --> S25: dead-reckoned lateral offset = 0.20 m
    S25: 2.5 · Rotate to 0°
    S25 --> S3: IMU heading
    S3: 3 · Line follow to garage
    S3 --> S4: all sensors white (10 samples)
    S4: 4–6 · Rotate / drive / rotate into garage
    S4 --> S7: IMU heading, encoder distance
    S7: 7 · Ultrasonic approach
    S7 --> S8: range ≤ 55 mm
    S8: 8–9 · Rotate, line follow to cross line
    S8 --> S10: all sensors black
    S10: 10–15 · Pivot, push cup, reverse, pivot back onto line
    S10 --> S16: heading / distance checkpoints
    S16: 16 · Line follow the loop
    S16 --> S17: IMU accumulated turn = 360°
    S17: 17–18 · Exit loop, wave (4 heading-switched substates)
    S17 --> S27: all sensors white
    S27: 27–27.75 · Reverse arc, back into start box, face 0°
    S27 --> S28: IMU heading
    S28: 28 · Stop
    S28 --> S0
```

The wave (state 18) is a single state with substates. The towers sit on the inside of every curve, so each substate moves the line's **target sensor** off center (sensor 8 on right-hand curves, sensor 4 on left-hand curves). The sensor bar then rides toward the outside of the curve, which keeps the chassis off the towers. The substate advances each time the IMU heading reaches the steepest point of the next slope.

<details><summary>Early hand-drawn state-transition sketch (planning stage, before implementation)</summary>

![Early state diagram](docs/images/early_state_diagram_sketch.jpg)
</details>

---

## 2. Hardware and wiring

| Subsystem | Part | MCU interface (pins) |
| --- | --- | --- |
| Drive motors (×2) | Romi gearmotors on the Romi power-distribution board's MOSFET H-bridge drivers | **TIM1 PWM at 20 kHz** (PA8 / PA9), DIR (PB7 / PB2), SLEEP enable (PB6 / PA10) |
| Wheel encoders (×2) | Magnetic quadrature, 1440 counts per wheel rev | **TIM3 / TIM2 in `ENC_AB` mode** (PB4-PB5, PA15-PB3) |
| Line sensor | Pololu QTR-HD-13A, 13 analog reflectance channels | 13 ADC inputs; IR emitter enable lines on PB13 / PB14 |
| IMU | Bosch BNO055, IMUPLUS (accel + gyro fusion) mode | I²C2 (PB10 / PB11) at 100 kHz |
| Range | HC-SR04 ultrasonic | TRIG PC8, ECHO PC9 (5 V-tolerant pins, since the sensor runs on 5 V) |
| Start | Nucleo blue user button | PC13 with pull-up |

Wiring choices:

- **20 kHz PWM.** This is above hearing range and much faster than the motor's electrical time constant, so the H-bridge sees a smooth average voltage. Each driver's SLEEP pin stays low (outputs off) until a motion actually starts, and the `finally:` block in `main.py` forces both drivers and the IR emitters off on any exit, including Ctrl-C.
- **Line-sensor emitters off unless needed.** Driving the emitter-control lines from GPIO saves power and makes calibration repeatable.
- **ECHO on a 5 V-tolerant pin.** The ultrasonic ECHO output is a 5 V signal, so it had to go to a 5 V-tolerant (FT) pin. I chose PC8/PC9 from the board's pin table after excluding pins already used by timers, ADCs and I²C.
- **Sensor mount.** I designed the ultrasonic sensor mount in SolidWorks.

<!-- TODO: photo of the robot (top + side), close-up of the wiring / pin header, CAD render of the ultrasonic mount -->

---

## 3. Motor model from measured data

Before tuning any controller, I characterized the motor and wheel on the real hardware with an open-loop voltage step. The plots below are **measured data**.

| Steady-state speed vs voltage | Time-constant fit |
| --- | --- |
| ![Km](docs/images/real_steady_state_velocity_vs_voltage.png) | ![tau](docs/images/real_time_constant_fit.png) |

Linear fit: **K<sub>m</sub> = 3.52 rad/(s·V)**. Log-linear fit of the step response: **τ = 42.8 ms**. That gives the first-order plant

$$\tau\dot\omega + \omega = K_m V \quad\Longrightarrow\quad \omega_{k+1} = a\,\omega_k + b\,V_k,\qquad a = e^{-T/\tau} = 0.627,\ \ b = K_m(1-a) = 1.31$$

at the T = 20 ms control period. Those two discrete numbers appear directly in the first row of the observer matrices in [`NEWobserver.py`](Python%20Source%20Code%20Files/NEWobserver.py) and in the simulator's plant model, so the code, the model and the measurements tie together.

![Open-loop step](docs/images/real_open_loop_step_50pct.png)
*Measured open-loop step at 50 % duty, logged on the robot and plotted by my PC auto-plotter over USB serial ([`NEWPC_auto_plotter.py`](PC%20Tools/NEWPC_auto_plotter.py)).*

---

## 4. Control architecture

```mermaid
flowchart LR
    subgraph Outer["Outer loop · Line/Outer Control task (20 ms)"]
        QTR["QTR-HD-13A<br/>13 ADC channels"] --> N["normalize<br/>(black/white cal)"] --> C["centroid<br/>x̄ = Σ i·sᵢ / Σ sᵢ"]
        C --> E(("e = x̄ − x_ref"))
        E --> LPI["Line PI<br/>clamp ±0.9·v"]
        IMU["BNO055<br/>yaw rate"] -. lane change .-> YAW["Yaw-rate P loop"]
    end
    LPI -- "+Δ / −Δ" --> SP["ω_L* = v + Δ<br/>ω_R* = v − Δ"]
    YAW -.-> SP
    subgraph Inner["Inner loop · Motor tasks (20 ms, ×2)"]
        SP --> VE(("ω* − ω")) --> VPI["Velocity PI<br/>anti-windup, ±7.2 V"]
        VPI --> PWM["V → duty %<br/>TIM1 PWM 20 kHz"] --> HB["H-bridge + motor"]
        HB --> ENC["Quadrature encoder<br/>TIM ENC_AB"]
        ENC --> VE
        ENC --> OBS["Observer<br/>[ω̂, θ̂, d̂]"]
        VPI --> OBS
        OBS -. "optional feedback (modes O / P)" .-> VE
    end
```

### Inner loop: wheel-velocity PI with anti-windup

Each wheel has its own task that reads the encoder, computes velocity, and runs a PI controller that outputs a motor **voltage**. The voltage is converted to PWM duty against a 7.2 V reference. The integrator only accumulates when doing so would not push the output further into saturation (conditional integration):

```python
# NEWdrive.py: VelocityController.update
candidate_error   = self.integral_error + error * elapsed_time
candidate_voltage = proportional_voltage + self.integral_gain * candidate_error
if candidate_voltage > self.maximum_voltage:   allow_integration = error < 0
elif candidate_voltage < self.minimum_voltage: allow_integration = error > 0
else:                                          allow_integration = True
```

Encoder deltas are taken on the 16-bit hardware counter with wrap correction (±32768), so position stays continuous indefinitely.

### Observer with a disturbance state

A 3-state discrete Luenberger observer runs on every control pass. Its state is wheel speed ω̂, position θ̂, and a lumped **disturbance** d̂ (friction, load, battery sag). Its inputs are the applied voltage and the measured encoder angle:

$$\hat x_{k+1} = A_o\,\hat x_k + B_o\begin{bmatrix}V_k\\ \theta_k\end{bmatrix},\qquad \hat x = [\hat\omega,\ \hat\theta,\ \hat d]^T$$

**Design, in MATLAB.** I started from the measured motor model augmented with a constant-disturbance state, where only the encoder angle is measured:

$$\dot\omega = -\tfrac{1}{\tau}\omega + \tfrac{K_m}{\tau}V + d,\qquad \dot\theta = \omega,\qquad \dot d = 0,\qquad y = \theta$$

I discretized it with a zero-order hold at T = 20 ms (augment first, then discretize), checked observability, and placed the observer error poles with `place`. For the poles I used a dominant pair with ζ = 0.9 and a 0.3 s settling time (ω<sub>n</sub> = 14.8 rad/s), plus a third pole at −40 s⁻¹. Mapped through z = e<sup>sT</sup>, they land at z = 0.76 ± 0.10j and 0.45, all well inside the unit circle. MATLAB prints A<sub>o</sub> = A<sub>d</sub> − LC<sub>d</sub> and B<sub>o</sub> = [B<sub>d</sub>, L] at full precision, and I pasted them into the firmware. Re-running the script today reproduces the matrices in `NEWobserver.py` exactly.

The disturbance row of A<sub>o</sub> is [0, −116.4, 1] and of B<sub>o</sub> is [0, 116.4], so d̂ integrates the position innovation (θ − θ̂). This is integral action inside the estimator, so a constant unmodeled torque gets absorbed instead of biasing ω̂.

![Simulink plant and observer subsystem](docs/images/simulink_plant_and_observer.png)
*Simulink plant and observer subsystem: the motor model, then the integrator and encoder quantization, then the discrete observer (A<sub>o</sub>, B<sub>o</sub>).*

**Checking it in Simulink.** I used the course's Simulink template with my parameters. It runs three identical PI loops on the motor model, including encoder (2π/1440 rad) and PWM quantization, and each loop uses a different speed estimate: a finite difference, a 5-sample moving average, or the observer. After the 0.3 s transient, the RMS velocity-estimate error was **0.073 rad/s** for the finite difference, **0.050 rad/s** for the moving average, and **0.006 rad/s** for the observer. The moving average also lags badly during the step, with errors up to 1.07 rad/s. These numbers are from simulation; the model does not include static friction.

![Simulink estimator errors](docs/images/simulink_estimator_errors.png)
*Simulink Data Inspector: true minus estimated wheel speed (rad/s) over 1 s, all three panels on the same scale. From the top: finite difference, 5-sample moving average, observer.*

![Simulink observer loop](docs/images/simulink_observer_loop.png)
*Simulink Data Inspector: a 2 rad/s step with the PI loop closed on the observer estimate. Top: setpoint, true speed and observer estimate (rad/s). Bottom: limited motor command (V).*

<details><summary>Top-level Simulink model (three estimators side by side)</summary>

![Simulink model](docs/images/simulink_estimator_comparison_model.png)
</details>

The same Kp = 0.1875 V·s/rad and Ki = 3.75 V/rad used in Simulink are the starting motor gains on the robot. From the serial menu the robot can switch live between encoder feedback (`B`), observer feedback (`O`), and observer feedback with a discrete PI (`P`), for direct comparison on hardware.

### Outer loop: line following

`pyb.ADC.read_timed_multi` samples all 13 channels together, 5 samples each at 2.5 kHz paced by hardware timer TIM4, and averages them. Each channel is normalized to [0, 1] with stored black/white calibration (saved to flash as JSON), and the weighted centroid gives the line position as a continuous sensor index. A PI controller converts the error into a **differential** wheel-speed correction Δ:

```python
# NEWlinecontrol.py: LineController.update_setpoints
correction = kp * line_error + ki * line_integral
correction = max(-0.9*abs(v), min(0.9*abs(v), correction))   # never reverse a wheel
self.left_velocity_setpoint  = v + correction
self.right_velocity_setpoint = v - correction
```

This is how a steering decision becomes wheel-speed requests. The forward speed v and the steering Δ are separable, and the clamp at 0.9·v keeps both wheels driving forward. An anti-windup back-off stops the integral from growing while the correction is clamped.

### Lane change: IMU yaw-rate control with dead reckoning

With no line between lanes, the line sensors are switched off and the robot flies an **S-curve**. It first holds a commanded yaw rate of +0.35 rad/s, measured by the BNO055 gyro, then −0.35 rad/s. Lateral displacement is integrated from the encoder speed and the IMU heading:

$$y \mathrel{+}= \tfrac{r}{2}(\omega_L+\omega_R)\,\sin(\psi-\psi_0)\,\Delta t$$

The curve flips direction at half the lane width (0.10 m) and finishes at 0.20 m, then line following resumes. An **8 s timeout** stops the motors if the target is never reached. The robot fails safe rather than wandering off.

---

## 5. Real-time software: cooperative multitasking

Each subsystem is a Python **generator**: it does one short slice of work, then `yield`s control back. A priority scheduler (`cotask`) runs the highest-priority task whose period has elapsed. This gives deterministic timing without threads or an RTOS.

| Task | Priority | Period | Job |
| --- | ---: | ---: | --- |
| Final Track | 4 | 20 ms | State machine: picks the motion type and checks the end condition |
| Line / Outer Control | 3 | 20 ms | Line sensing → line PI or lane-change yaw loop → wheel setpoints |
| Left / Right Motor | 2 | 20 ms | Encoder, velocity PI, PWM, observer update, logging |
| Ultrasonic | 2 | 80 ms | One HC-SR04 ping; stores the latest range (the sensor needs ≥ 60 ms between pings) |
| User Input | 0 | 1 ms | Non-blocking USB-serial command menu (tuning, calibration, tests) |

```mermaid
flowchart TB
    UI["User Input<br/>P0 · 1 ms"] -- "start / gains / calibrate" --> FT
    FT["Final Track FSM<br/>P4 · 20 ms"] -- "enable, speed, gains,<br/>line target, lane request" --> LC
    US["Ultrasonic<br/>P2 · 80 ms"] -- "distance_m" --> FT
    LC["Line / Outer Control<br/>P3 · 20 ms"] -- "ω_L*, ω_R*" --> ML["Left Motor<br/>P2 · 20 ms"]
    LC -- "ω_L*, ω_R*" --> MR["Right Motor<br/>P2 · 20 ms"]
    FT -- "start/stop, speeds (rotate, dead-reckon)" --> ML
    FT -- "start/stop, speeds" --> MR
    ML -- "wheel position" --> FT
    MR -- "wheel position" --> FT
```

Data moves between tasks through shared object attributes rather than queues. Each value has exactly one writer task, which keeps the design simple and free of races in a cooperative system.

Even the countdown before the run is non-blocking. Instead of `sleep(1)`, it compares `ticks_ms()` against a deadline, so the control loops keep running.

**A lesson from the real robot.** On the bench, the first line-follow segment never ended even though the motors were running. Tracing it showed **task starvation**: with real CPU cost per task, the higher-priority control tasks kept the scheduler busy, so the low-priority state machine never got a turn to check its end condition. The simulator had missed this because it gives code zero execution time. I reproduced the failure in the simulator by adding a per-task CPU cost, then fixed it on the robot by raising the state machine's priority. The scheduler's built-in profiler (run count, average and max duration per task, printed on exit) is the tool for checking timing margins.

<!-- TODO: add a profiler snapshot captured DURING a run (not idle), e.g. docs/images/profiler_run.png, with one sentence on worst-case task duration vs the 20 ms period -->

**Memory on a microcontroller.** The full firmware first hit `MemoryError` at import time on the STM32. I fixed it by splitting the state machine into three modules (states / motion types / end conditions), calling `gc.collect()` between imports, preallocating fixed-size `array('f')` logs, and using the scheduler already frozen into the firmware image instead of a second copy in RAM.

---

## 6. Simulator: a first guess at speeds and gains

Testing on the real track costs time and batteries, so I built a **software-in-the-loop simulator** ([`Simulation/`](Simulation/README.md)). It runs the **unmodified firmware** (`main.py`, the scheduler, all controllers and the state-machine code) against fake `pyb` hardware. The fake hardware includes:

- a kinematic robot driven by the measured first-order motor model (a = 0.627, b = 1.31 per 20 ms);
- randomized wheel-radius and motor-gain mismatch, static friction, and start-pose error;
- an IMU model;
- 13 simulated reflectance sensors over a track rasterized from the official `game-track.pdf`;
- a cup to push and a wall for the ultrasonic.

A coordinate-descent tuner searched speeds and gains per course segment. It kept a change only if the whole run got faster **and** stayed safe on several randomized robots, meaning:

- the line was never lost, and the robot stayed within 20 mm of it;
- the chassis kept a 2 mm margin from the towers;
- the cup ended in the target circle;
- the robot finished within 40 mm and 5° of the start pose.

| Simulated full course (path coloured by time) |
| --- |
| ![Simulated path](docs/images/sim_full_track_path.png) |
| ![Simulated run](docs/images/sim_full_track.gif) |

*Simulation, not hardware.* The simulated course finished in 34.1 s, with 6.6 mm RMS line error, the cup 6.7 mm from target, and the robot ending 21 mm from the start point.

<details><summary>Simulated signals: wheel setpoints vs encoders, motor voltage, line error, heading, and the 13-sensor image over time</summary>

![Simulated signals](docs/images/sim_full_track_signals.png)
</details>

**Will it work on a robot that isn't perfect?** The figure above is one robot. To see how sensitive the plan is, I ran the same firmware and settings on 30 randomized robots; each had its own motor-gain and wheel-radius mismatch, friction and start-pose error. 26 of 30 finished, taking 33.5–34.3 s and ending a median 24 mm (at most 35 mm) from the start point. All four failures happened at the same place: the robot came out of the lane change too far right and hit the garage wall. That points to the lane change as the weakest step, so it got the most attention on the real robot.

![Robustness over 30 randomized robots](docs/images/sim_robustness_30_robots.png)

**Why the lane-change gain matters.** On the real robot the lane change once did nothing at all, and the cause was a yaw-rate gain left at 0.1. The simulator shows the same failure, and why a higher gain is needed. With a proportional-only yaw-rate loop the measured rate settles short of the commanded ±0.35 rad/s, because a P loop with no integrator always leaves a steady-state error. At gain 2 the S-curve is too lazy: the robot overshoots the lower lane and hits the garage. At gain 8 the robot lands on the lane.

![Lane change gain comparison](docs/images/sim_lane_change_gains.png)

**Why the wave holds the line off center.** Eight simulated robots run the wave state at once, each with different settings, and towers fall over when hit. The legend tracks each robot's outcome. Holding the line under the center sensor ("Dead centre") clips a tower, because the chassis cuts inside each curve. Only two robots reach CP6, "Tuned" and "Speed demon". Both hold the line under sensor 4 or 8 instead of the center, so the chassis stays on the outside of each curve. A wider offset, a too-high line gain, or switching curves late all clip a tower.

![Wave race](docs/images/sim_wave_race.gif)

**Try it yourself.** The [full-course replay](https://finnmcsherry21.github.io/Mechatronics-II-Romi-Code/interactive/replay.html) steps through the simulated run above, showing every signal and all 13 line sensors over time. The [lane-change playground](https://finnmcsherry21.github.io/Mechatronics-II-Romi-Code/interactive/lane-change.html) re-runs the firmware's lane-change logic in your browser using the measured motor model, so you can change the gain, speed and turn rate and see the result.

*All figures in this section are simulation output, not hardware. The robustness and gain figures were run on the firmware as of Nov 30, 2026, the same version as the full-course run above.*

**How I used it, and its limits.** The simulator gave a starting point (gain ratios, which segments could go fast, how to get through the wave) and it caught logic bugs before any hardware run. The real robot still needed hand tuning. Final speeds are substantially lower than the simulator's optimum: several states scale speed by ⅓, and line gains were retuned on the track. The main gaps are CPU timing (see the starvation lesson above), carpet and tape reflectance, and real sensor noise. I treated simulator numbers as a first guess and never as the answer.

---

## 7. Testing and tooling

- **Unit tests** (`tests/`, desktop Python with fake hardware) cover the control math, calibration validation, observer, scheduler priority and missed-period behaviour, lane-change fail-safes, and the serial user interface:
  ```powershell
  python -B -m unittest discover -s tests
  ```
- **PuTTY command menu** for in-the-field work:
  - gains (saved to flash);
  - line and IMU calibration (BNO055 calibration profile saved and restored);
  - single-wheel step tests;
  - manual WASD driving;
  - data dumps.
- **PC auto-plotter.** It sends gains and setpoints over serial, captures the robot's log, and saves response plots. Every step-response test is reproducible.
- **Status prints.** Each state prints its name and progress (distance every 25 mm, lane-change lateral estimate) to the serial terminal, so the cause of a failed run is visible immediately.

---

## 8. Results

Hardware demonstrations so far: [IMU testing](https://youtube.com/shorts/m9fV6bM_3O8), [IR line-sensor testing](https://youtube.com/shorts/RjccSYLo_Yk), [line following](https://youtube.com/shorts/WKRN5IU0Hq8). A video of the full course run is coming.

<!-- TODO: fill in from the official run and other trials. Keep it factual:
| Trial | Video | Checkpoints completed | Time | Notes / limitation |
| Official run | link | ... | ... | ... |
| Trial 2 | link | ... | ... | ... |
-->

---

## 9. Where these skills go next

The Romi is small, but almost nothing on it is specific to a two-wheeled robot. Each layer is a building block that shows up again in bigger machines. These are projects I would like to build with what I learned here. They are plans, not finished work.

| Skill from this project | Where it carries over | What transfers directly |
| --- | --- | --- |
| Motor drivers, 20 kHz PWM, quadrature encoders, wheel-speed PI | **Robotic arm joints**, camera gimbals, conveyor drives | Each arm joint is the same loop: a driver, an encoder, and a PI controller with anti-windup and voltage limits, with a position loop on top. |
| First-order motor model from step tests (Km, τ) | Sizing motors and gearboxes for an arm or a cart | Measure the plant first, then design the controller from numbers instead of guessing gains on the hardware. |
| Observer with a disturbance state | **Payload and collision detection on an arm**, sensorless load estimation | The disturbance estimate is a measure of "unexpected torque". On an arm it can show a picked-up load or contact with a person, without a force sensor. |
| Cascaded loops (heading or line, then wheel speed) | **Drone attitude and rate loops**, CNC and 3D-printer axes | Fast inner loop, slower outer loop, each tuned on its own. Quadcopters and machine axes are built the same way. |
| IMU yaw-rate control and dead reckoning | **Self-balancing robot**, drone stabilization, gait tracking in wearables | Reading a BNO055 over I²C, handling heading wrap, and integrating rate into position, with a clear sense of how fast drift builds up. |
| Calibrated 13-channel reflectance array and centroid | Agricultural row following, warehouse AGVs, web and edge guiding in manufacturing | Per-sensor white/black calibration and a weighted centroid are the standard way to turn an array into one position signal. |
| Ultrasonic ranging inside a state machine | Obstacle stops on mobile robots, tank and bin level sensing | Timing echoes without blocking the other tasks, and treating "no echo" as its own case. |
| Cooperative multitasking with priorities and periods | Battery management systems, IoT sensor nodes, wearable firmware | Splitting work into short, non-blocking tasks with fixed periods, and profiling them when a high-priority task starves the rest. |
| A 26-state course sequencer | **Pick-and-place cells**, automated test fixtures, lab automation | Each step is a motion type plus an end condition, and every state prints its name and progress, so a failed run shows exactly where it stopped. |
| Software-in-the-loop simulator running the real firmware | **Digital twins**, hardware-in-the-loop test rigs | Running the actual code against a model to test gains and logic before the hardware exists, then checking where the model and reality disagree. |
| Fixing `MemoryError` on the STM32 (split modules, `gc.collect()`, preallocated `array` logs) | Low-cost embedded products | Planning RAM use up front and keeping logs fixed-size, which matters on any small microcontroller. |

### Three projects I'd build next

**Desktop robotic arm (4 to 6 DOF).** Each joint gets the Romi motor stack: driver, encoder, a PI velocity loop and a position loop on top. A disturbance observer on each joint would watch for unexpected torque, which could flag a dropped part or a collision and stop the arm. A state machine like the course sequencer would run pick-and-place jobs, and I would tune the joint gains in a simulator before running the real arm.

**Self-balancing two-wheeled robot.** The same chassis idea with an unstable plant. The IMU pitch angle and rate feed a balance loop, which commands the wheel-speed loops I already have. It is a direct step up from this project: the cascaded structure stays the same, and the outer loop has to be much faster and more robust.

**Autonomous crop-row rover.** Line following grows into row following: an array of sensors (or a camera) finds the row, the IMU holds heading across gaps, and ultrasonic or ToF sensors stop the rover for obstacles. The cooperative scheduler and the state machine would handle the field routine: follow the row, turn at the end, and switch to the next row, much like the lane change on the course.

---

## Repository layout

| Path | Contents |
| --- | --- |
| [`Python Source Code Files/`](Python%20Source%20Code%20Files) | Firmware uploaded to the STM32 (`main.py` is the entry point) |
| ┣ `NEWdrive.py` | Motor driver, encoder, velocity PI, motor task |
| ┣ `NEWobserver.py` | Discrete observer and discrete PI |
| ┣ `NEWlinecontrol.py` | QTR array, line PI, IMU lane change |
| ┣ `NEWfinaltrack.py`, `NEWtrackmoves.py`, `NEWendconditions.py` | Course state machine, motion types, end conditions + HC-SR04 |
| ┣ `NEWimudriver.py` | BNO055 I²C register driver |
| ┗ `NEWtaskuser.py` | Serial command interface |
| [`Simulation/`](Simulation/README.md) | PC software-in-the-loop simulator and tuner |
| `PC Tools/` | Serial auto-plotter, IMU 3-D visualizer |
| `tests/` | Desktop unit tests |
| [`CODE_REFERENCE.md`](CODE_REFERENCE.md) | Class-by-class reference |

To run: upload every file in `Python Source Code Files/` to the board, reset, and press the blue button.

Built on the ME 4305 course firmware (MicroPython with the frozen `cotask` scheduler). `NEWcotask.py` keeps its original GPLv3 header.
