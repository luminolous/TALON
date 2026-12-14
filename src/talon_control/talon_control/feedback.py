"""Select fresh simulation feedback and latch one source for a recovery landing."""

from dataclasses import replace
import math

from .cascade import State, quaternion_state


def xyz(vector):
    return vector.x, vector.y, vector.z


def sample_time(message):
    stamp = message.header.stamp
    return stamp.sec + stamp.nanosec * 1e-9


def fresh(message, now, timeout):
    return message is not None and abs(now - sample_time(message)) <= timeout


def odometry(message, enu):
    """Gazebo reports body velocity, the local GPS estimator reports ENU."""
    q = message.pose.pose.orientation
    v = xyz(message.twist.twist.linear)
    try:
        angles, world_velocity = quaternion_state((*xyz(q), q.w), v)
    except ValueError:
        return None
    state = State(xyz(message.pose.pose.position), v if enu else world_velocity,
                  angles, xyz(message.twist.twist.angular))
    return state if state.valid() else None


class Feedback:
    def __init__(self, fused, timeout, gyro_timeout=0.04):
        self.fused = fused
        self.timeout = timeout
        self.gyro_timeout = gyro_timeout
        self.rate_backup = False
        self.odom = self.estimate = self.imu = None
        self.offset = None
        self.landing_source = None
        self.use_alternate = False

    def _state(self, fused, now):
        message = self.estimate if fused else self.odom
        if fresh(message, now, self.timeout):
            return odometry(message, fused)
        return None

    def sample(self, now, airborne, settled):
        """Never take off on backup data or switch back midway through landing."""
        self.rate_backup = False
        rates = xyz(self.imu.angular_velocity) if fresh(self.imu, now, self.timeout) else None
        gyro_ok = rates is not None and all(map(math.isfinite, rates))
        gyro_fresh = gyro_ok and now - sample_time(self.imu) <= self.gyro_timeout
        primary = self._state(self.fused, now)
        if not airborne:
            self.landing_source = None
            self.use_alternate = False
            self.offset = None
            if not gyro_fresh or primary is None:
                return None
            # The first GPS fix may be at a different height from the floor.
            if settled:
                alternate = self._state(not self.fused, now)
                if alternate is not None and abs(alternate.velocity[2]) < 0.05:
                    self.offset = tuple(a - b for a, b in zip(primary.position, alternate.position))
        if self.landing_source is None:
            if gyro_fresh and primary is not None:
                return replace(primary, rates=rates)
            if gyro_ok and primary is not None:
                # A brief delay is recoverable. Use the newer attitude sample
                # until the gyro catches up or the full sensor timeout expires.
                if self.odom is not None and sample_time(self.odom) > sample_time(self.imu):
                    raw = self._state(False, now) if self.fused else primary
                    if raw is not None:
                        self.rate_backup = True
                        return replace(primary, angles=raw.angles, rates=raw.rates)
                return replace(primary, rates=rates)
            if not self.fused and primary is not None:
                self.landing_source = "/odom (IMU unavailable)"
            elif self.offset is not None and (self.fused or gyro_fresh):
                self.use_alternate = True
                self.landing_source = "/odom" if self.fused else "/gps_imu/odom"
            else:
                return None

        # Gazebo odometry includes body angular rates independent of /imu.
        if not self.use_alternate:
            return primary
        alternate = self._state(not self.fused, now)
        if alternate is None or (not self.fused and not gyro_ok):
            return None
        position = tuple(a + b for a, b in zip(alternate.position, self.offset))
        return replace(alternate, position=position)
