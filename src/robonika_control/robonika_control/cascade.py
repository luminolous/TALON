"""ROS-independent velocity, attitude and body-rate loops for Gazebo."""

from dataclasses import dataclass
import math

from .pid import PID, clamp


@dataclass(frozen=True)
class State:
    position: tuple  # x, y, z in odom
    velocity: tuple  # expressed in odom, not base_link
    angles: tuple    # roll, pitch, yaw
    rates: tuple     # body angular velocity

    def valid(self):
        return all(map(math.isfinite, self.position + self.velocity + self.angles + self.rates))

    @property
    def yaw_rate(self):
        roll, pitch, _ = self.angles
        return (self.rates[1]*math.sin(roll) + self.rates[2]*math.cos(roll)) / max(1e-6, math.cos(pitch))


def quaternion_state(q, velocity):
    """Convert normalized base_link orientation and body velocity to RPY and ENU."""
    norm = math.hypot(*q)
    if not math.isfinite(norm) or norm < 1e-6:
        raise ValueError("Invalid attitude quaternion")
    x, y, z, w = (v / norm for v in q)
    r00, r01, r02 = 1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)
    r10, r11, r12 = 2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)
    r20, r21, r22 = 2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)
    angles = math.atan2(r21, r22), math.asin(clamp(-r20, 1.0)), math.atan2(r10, r00)
    u, v, h = velocity
    return angles, (r00*u+r01*v+r02*h, r10*u+r11*v+r12*h, r20*u+r21*v+r22*h)


def limit_xy(x, y, limit):
    scale = limit / max(limit, math.hypot(x, y))
    return x * scale, y * scale


class Cascade:
    def __init__(self, cfg, allocator):
        self.cfg = cfg
        self.allocator = allocator
        self.velocity = [PID(cfg.velocity_xy, 4.0), PID(cfg.velocity_xy, 4.0),
                         PID(cfg.velocity_z, 3.5)]
        self.rate = [PID(cfg.rate_roll, 6.0), PID(cfg.rate_pitch, 5.0), PID(cfg.rate_yaw, 2.5)]
        self.reset()

    def reset(self):
        for loop in self.velocity + self.rate:
            loop.reset()
        self.saturated = False
        self.tilt_limited = False

    def step(self, state, reference, dt):
        """Track world velocity and yaw rate. Output is rad/s for each simulated rotor."""
        roll, pitch, yaw = state.angles
        cy, sy = math.cos(yaw), math.sin(yaw)
        ax, ay, az = [
            loop.step(reference[i], state.velocity[i], dt,
                      self.saturated or (i < 2 and self.tilt_limited))
            for i, loop in enumerate(self.velocity)
        ]
        up = 9.81 + az
        max_xy = up * math.tan(self.cfg.max_tilt)
        self.tilt_limited = math.hypot(ax, ay) > max_xy
        ax, ay = limit_xy(ax, ay, max_xy)
        forward, left = cy*ax + sy*ay, -sy*ax + cy*ay
        roll_ref = math.atan2(-left, math.hypot(up, forward))
        pitch_ref = math.atan2(forward, up)
        # Transform desired Euler rates to body rates, including while yawing.
        dr = clamp(self.cfg.attitude_gain * (roll_ref - roll), 1.8)
        dp = clamp(self.cfg.attitude_gain * (pitch_ref - pitch), 1.8)
        dy = reference[3]
        cr, sr, cp = math.cos(roll), math.sin(roll), math.cos(pitch)
        rates = dr - dy*math.sin(pitch), dp*cr + dy*sr*cp, -dp*sr + dy*cr*cp
        torque = [loop.step(target, measured, dt, self.saturated)
                  for loop, target, measured in zip(self.rate, rates, state.rates)]
        lift = self.allocator.mass * up / max(0.5, cp * cr)
        forward_speed = max(0.0, cy * reference[0] + sy * reference[1])
        speeds, self.saturated = self.allocator.allocate(lift, torque, forward_speed)
        return speeds
