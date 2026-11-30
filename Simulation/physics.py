"""Physical Romi: two DC gearmotors driving a differential-drive chassis."""

import math


class WheelMotor:
    """First-order gearmotor model.

    The continuous model d(omega)/dt = a*omega + b*V is recovered from the
    20 ms discrete model omega[k+1] = pole*omega[k] + gain*V[k] that sits
    inside the NEWobserver.py matrices, then stepped exactly with any dt.
    """

    def __init__(self, pole, gain, sample_period, gain_scale=1.0,
                 static_friction_v=0.0, coast_decay_factor=0.4):
        if not 0.0 < pole < 1.0:
            raise ValueError("Motor pole must be between 0 and 1")
        self.a = math.log(pole) / sample_period                # 1/s (negative)
        self.dc_gain = gain / (1.0 - pole) * gain_scale        # rad/s per volt
        self.static_friction_v = float(static_friction_v)
        self.coast_a = self.a * coast_decay_factor
        self.omega = 0.0                                       # rad/s
        self.angle = 0.0                                       # rad

    @property
    def time_constant(self):
        return -1.0 / self.a

    def step(self, dt, voltage):
        """Advance *dt* seconds. voltage=None means the driver is asleep (coasting)."""
        start = self.omega
        if voltage is None:
            self.omega *= math.exp(self.coast_a * dt)
            if abs(self.omega) < 0.05:
                self.omega = 0.0
        else:
            friction = self.static_friction_v
            moving = abs(start) > 1e-3
            if not moving and abs(voltage) <= friction:
                self.omega = 0.0
            else:
                direction = math.copysign(1.0, start if moving else voltage)
                effective = voltage - friction * direction
                decay = math.exp(self.a * dt)
                self.omega = start * decay + self.dc_gain * (1.0 - decay) * effective
                # Friction can stop a wheel but never reverse it on its own.
                if moving and abs(voltage) <= friction and self.omega * start < 0:
                    self.omega = 0.0
        self.angle += 0.5 * (start + self.omega) * dt


class RomiPhysics:
    """Robot pose and wheel states in the mat frame (x right, y up, theta CCW)."""

    def __init__(self, robot_cfg, motor_cfg, noise, rng, start_pose, pole, gain,
                 sample_period=0.020):
        self.robot_cfg = robot_cfg
        self.track_width = robot_cfg["track_width"]
        self.body_radius = robot_cfg["body_radius"]
        nominal_r = robot_cfg["wheel_radius"]
        spread_r = noise.get("wheel_radius_spread", 0.0)
        spread_k = noise.get("motor_gain_spread", 0.0)
        self.wheel_radius = {
            "left": nominal_r * (1.0 + rng.uniform(-spread_r, spread_r)),
            "right": nominal_r * (1.0 + rng.uniform(-spread_r, spread_r)),
        }
        self.motors = {
            side: WheelMotor(pole, gain, sample_period,
                             gain_scale=1.0 + rng.uniform(-spread_k, spread_k),
                             static_friction_v=noise.get("motor_static_friction_v", 0.0),
                             coast_decay_factor=motor_cfg.get("coast_decay_factor", 0.4))
            for side in ("left", "right")
        }
        x, y, heading_deg = start_pose
        pos_err = noise.get("start_position_error", 0.0)
        head_err = math.radians(noise.get("start_heading_error_deg", 0.0))
        self.x = x + rng.uniform(-pos_err, pos_err)
        self.y = y + rng.uniform(-pos_err, pos_err)
        self.theta = math.radians(heading_deg) + rng.uniform(-head_err, head_err)
        self.v = 0.0
        self.yaw_rate = 0.0
        self.distance = 0.0
        self.blocked_by = None

    def step(self, dt, voltages):
        for side in ("left", "right"):
            self.motors[side].step(dt, voltages[side])
        if self.blocked_by is not None:
            self.v = 0.0
            self.yaw_rate = 0.0
            return
        vl = self.motors["left"].omega * self.wheel_radius["left"]
        vr = self.motors["right"].omega * self.wheel_radius["right"]
        v = 0.5 * (vl + vr)
        w = (vr - vl) / self.track_width
        if abs(w) < 1e-9:
            self.x += v * math.cos(self.theta) * dt
            self.y += v * math.sin(self.theta) * dt
        else:
            new_theta = self.theta + w * dt
            self.x += v / w * (math.sin(new_theta) - math.sin(self.theta))
            self.y -= v / w * (math.cos(new_theta) - math.cos(self.theta))
            self.theta = new_theta
        self.v = v
        self.yaw_rate = w
        self.distance += abs(v) * dt

    def body_point(self, forward, left):
        """Mat coordinates of a point given in the robot frame (x forward, y left)."""
        c, s = math.cos(self.theta), math.sin(self.theta)
        return (self.x + c * forward - s * left, self.y + s * forward + c * left)


class Cup:
    """A cylinder pushed by the round chassis, with friction at the contact.

    While the robot's motion is inside the contact friction cone (its
    sideways part is at most friction * its push part), the cup grips the
    chassis and moves with it. Outside the cone it slides off along the
    contact normal, as a cup does when pushed well off-centre.
    """

    def __init__(self, x, y, radius, friction=0.4):
        self.x = float(x)
        self.y = float(y)
        self.radius = float(radius)
        self.friction = float(friction)
        self.touched = False
        self._robot = None

    def push_from(self, robot_x, robot_y, robot_radius):
        previous = self._robot
        self._robot = (robot_x, robot_y)
        dx, dy = self.x - robot_x, self.y - robot_y
        distance = math.hypot(dx, dy)
        overlap = robot_radius + self.radius - distance
        if overlap <= 0 or distance <= 1e-9:
            return
        self.touched = True
        nx, ny = dx / distance, dy / distance
        if previous is not None:
            mx, my = robot_x - previous[0], robot_y - previous[1]
            push = mx * nx + my * ny
            sideways = abs(-mx * ny + my * nx)
            if push > 0 and sideways <= self.friction * push:
                # Sticks: undo the penetration by carrying the cup with the robot.
                self.x += mx
                self.y += my
                dx, dy = self.x - robot_x, self.y - robot_y
                distance = math.hypot(dx, dy)
                overlap = robot_radius + self.radius - distance
                if overlap <= 0:
                    return
                nx, ny = dx / distance, dy / distance
        self.x += nx * overlap
        self.y += ny * overlap
