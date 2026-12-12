"""Mode transitions and setpoints for the multicopter simulation."""

import math

from .cascade import limit_xy
from .pid import clamp


ZERO = (0.0,) * 4
STOPPED = (0.0,) * 5


class Flight:
    def __init__(self, cfg, cascade, autonomous=False):
        self.cfg = cfg
        self.cascade = cascade
        self.tracking_mode = "AUTONOMOUS" if autonomous else "MANUAL"
        self.mode = "DISARMED"
        self.reason = ""
        self.enabled = False
        self.locked = False
        self.last_command = -math.inf
        self.command = ZERO
        self.reference = ZERO
        self.ground = None
        self.touchdown = 0.0
        self.settled = 0.0
        self.xy = self.height = self.heading = None

    @property
    def airborne(self):
        return self.mode in {"TAKEOFF", "HOVER", "MANUAL", "AUTONOMOUS", "LANDING"}

    def fault(self, reason):
        self.mode, self.reason = "FAULT", reason
        self.reference = ZERO
        self.cascade.reset()
        return STOPPED

    def enable(self, value):
        if self.mode == "FAULT":
            return
        if not value:
            self.locked = False
            if self.airborne:
                self.land()
            else:
                self.mode = "DISARMED"
            self.last_command = -math.inf
        self.enabled = value

    def receive(self, command, now):
        if not all(map(math.isfinite, command)):
            self.fault("Non-finite velocity command")
            return
        if self.mode not in ("LANDING", "FAULT"):
            self.command = command
            self.last_command = now

    def _start(self, state):
        self.cascade.reset()
        self.xy = state.position[:2]
        self.height = state.position[2]
        self.heading = state.angles[2]
        self.enabled = True
        self.locked = False

    def takeoff(self, state):
        if not state.valid() or self.ground is None or self.mode not in ("DISARMED", "READY"):
            return False
        self._start(state)
        self.mode = "TAKEOFF"
        self.height = self.ground + self.cfg.takeoff_height
        self.last_command = -math.inf
        return True

    def land(self):
        if not self.airborne:
            return False
        if self.mode != "LANDING":
            self.mode = "LANDING"
            self.xy = self.heading = None
            self.touchdown = 0.0
        return True

    def step(self, state, now, dt):
        if self.mode == "FAULT":
            return STOPPED
        if not state.valid() or not math.isfinite(now) or not math.isfinite(dt) or dt <= 0:
            return self.fault("Invalid state or time increment")
        if max(map(abs, state.angles[:2])) > 1.05:
            return self.fault("Excessive tilt")
        cmd = self.command if 0 <= now - self.last_command <= self.cfg.command_timeout else ZERO
        if not self.airborne:
            # Initial spawn is above the floor. Wait for the vehicle to settle.
            if abs(state.velocity[2]) < 0.05:
                self.settled += dt
                if self.settled >= 0.15:
                    self.ground = state.position[2]
            else:
                self.settled = 0
                self.ground = None
            if not self.enabled or self.locked or self.ground is None:
                return STOPPED
            self.mode = "READY"
            if cmd[2] <= 0:
                return STOPPED
            # Navigation already has an altitude loop. Follow its climb rate.
            self._start(state)
            self.mode = self.tracking_mode

        if self.mode == "TAKEOFF":
            cmd = ZERO
            if abs(self.height - state.position[2]) < 0.04 and abs(state.velocity[2]) < 0.1:
                self.mode = "HOVER"
        elif self.mode == "LANDING":
            remaining = state.position[2] - self.ground
            if remaining < 0.045 and abs(state.velocity[2]) < 0.08:
                self.touchdown += dt
            else:
                self.touchdown = 0.0
            if self.touchdown >= 0.25:
                self.mode, self.locked, self.enabled = "DISARMED", True, False
                self.reference, self.last_command = ZERO, -math.inf
                self.cascade.reset()
                return STOPPED
            cmd = (0.0, 0.0, -min(self.cfg.landing_speed, max(0.12, remaining)), 0.0)
        else:
            self.mode = self.tracking_mode if any(cmd) else "HOVER"

        self.reference = self._setpoint(state, cmd)
        return self.cascade.step(state, self.reference, dt)

    def _setpoint(self, state, command):
        # Capture horizontal position, height and heading separately on release.
        forward, left, vz, wz = command
        x, y, z = state.position
        yaw = state.angles[2]
        forward, left = limit_xy(forward, left, self.cfg.max_horizontal_speed)
        if forward or left:
            self.xy = None
            c, s = math.cos(yaw), math.sin(yaw)
            vx, vy = forward*c - left*s, forward*s + left*c
        else:
            if self.xy is None:
                self.xy = x, y
            vx = (self.xy[0] - x) * self.cfg.position_gain
            vy = (self.xy[1] - y) * self.cfg.position_gain
        if vz:
            self.height = None
        else:
            if self.height is None:
                self.height = z
            vz = (self.height - z) * self.cfg.height_gain
        if wz:
            self.heading = None
        else:
            if self.heading is None:
                self.heading = yaw
            wz = self.cfg.yaw_gain * math.remainder(self.heading - yaw, math.tau)
        return (*limit_xy(vx, vy, self.cfg.max_horizontal_speed),
                clamp(vz, self.cfg.max_vertical_speed), clamp(wz, self.cfg.max_yaw_rate))
