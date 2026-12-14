"""Scalar feedback block. Derivative is on measurement to avoid setpoint kick."""

import math


def clamp(value, limit):
    return max(-limit, min(limit, value))


class PID:
    def __init__(self, gains, limit):
        self.kp, self.ki, self.kd = gains
        if not all(math.isfinite(k) and k >= 0 for k in gains) or not math.isfinite(limit) or limit <= 0:
            raise ValueError("Expected nonnegative PID gains and positive output limit")
        self.limit = limit
        self.reset()

    def reset(self):
        self.previous = None
        self.integral = 0.0
        self.derivative = 0.0

    def step(self, reference, measurement, dt, freeze=False):
        if dt <= 0 or not all(map(math.isfinite, (reference, measurement, dt))):
            raise ValueError("Invalid sample or time step")
        error = reference - measurement
        if self.previous is not None:
            rate = (measurement - self.previous) / dt
            self.derivative += dt / (0.03 + dt) * (rate - self.derivative)
        self.previous = measurement
        candidate = self.integral + self.ki * dt * error
        pd = self.kp * error - self.kd * self.derivative
        raw = pd + candidate
        # Conditional integration, also accounting for downstream saturation.
        if not freeze and (abs(raw) <= self.limit or raw * error < 0):
            self.integral = clamp(candidate, self.limit)
        return clamp(pd + self.integral, self.limit)
