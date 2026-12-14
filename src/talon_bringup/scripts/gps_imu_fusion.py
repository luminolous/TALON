#!/usr/bin/env python3
"""Custom GPS and IMU sensor fusion node for local ENU state estimation.

Subscribes to:
  - /gps/fix (sensor_msgs/msg/NavSatFix): global WGS84 position
  - /imu (sensor_msgs/msg/Imu): orientation, angular velocity, linear acceleration

Publishes:
  - /gps_imu/odom (nav_msgs/msg/Odometry): fused local ENU pose and velocity
  - /gps_imu/pose (geometry_msgs/msg/PoseStamped): fused local ENU pose
  - /gps_imu/path (nav_msgs/msg/Path): flight trajectory for RViz2 visualization
  - /gps_imu/home (sensor_msgs/msg/NavSatFix): latched home reference coordinate
"""

import math
from typing import Optional

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Quaternion, Vector3
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import Imu, NavSatFix

EARTH_RADIUS_M = 6378137.0
GRAVITY_MPS2 = 9.80665


def propagate(position, velocity, acceleration, dt, retention):
    """Retain a fraction of velocity per second, independent of IMU frequency."""
    next_velocity = velocity * retention**dt + acceleration * dt
    return position + (velocity + next_velocity) * (0.5 * dt), next_velocity


def quaternion_to_rotation_matrix(q: Quaternion) -> np.ndarray:
    """Convert a geometry_msgs Quaternion into a 3x3 rotation matrix."""
    x, y, z, w = q.x, q.y, q.z, q.w
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-9:
        return np.eye(3, dtype=np.float64)
    x /= norm
    y /= norm
    z /= norm
    w /= norm

    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def latlon_to_enu(
    lat_deg: float,
    lon_deg: float,
    alt_m: float,
    ref_lat_deg: float,
    ref_lon_deg: float,
    ref_alt_m: float,
) -> np.ndarray:
    """Project WGS84 geodetic coordinates to local ENU meters relative to home."""
    d_lat = math.radians(lat_deg - ref_lat_deg)
    d_lon = math.radians(lon_deg - ref_lon_deg)
    ref_lat_rad = math.radians(ref_lat_deg)

    east = d_lon * EARTH_RADIUS_M * math.cos(ref_lat_rad)
    north = d_lat * EARTH_RADIUS_M
    up = alt_m - ref_alt_m
    return np.array([east, north, up], dtype=np.float64)


class GpsImuFusionNode(Node):
    """Fuses NavSatFix GPS and Imu measurements into local ENU odometry."""

    def __init__(self) -> None:
        super().__init__("gps_imu_fusion")

        self.declare_parameter("frame_id", "map")
        self.declare_parameter("child_frame_id", "base_link")
        self.declare_parameter("publish_rate_hz", 30.0)
        self.declare_parameter("gps_alpha", 0.35)
        self.declare_parameter("vel_damping", 0.96)
        self.declare_parameter("max_path_length", 1000)
        self.declare_parameter("min_path_step", 0.15)

        self.frame_id = str(self.get_parameter("frame_id").value)
        self.child_frame_id = str(self.get_parameter("child_frame_id").value)
        publish_rate = float(self.get_parameter("publish_rate_hz").value)
        self.gps_alpha = float(self.get_parameter("gps_alpha").value)
        self.vel_damping = float(self.get_parameter("vel_damping").value)
        if not (0.0 < self.vel_damping <= 1.0 and 0.0 < self.gps_alpha <= 1.0):
            raise ValueError("vel_damping and gps_alpha must be in (0, 1]")
        self.max_path_length = int(self.get_parameter("max_path_length").value)
        self.min_path_step = float(self.get_parameter("min_path_step").value)

        # Home geodetic reference captured from the first valid GPS fix.
        self.home_fix: Optional[NavSatFix] = None

        # Fused state in local ENU frame (position [m], velocity [m/s]).
        self.position = np.zeros(3, dtype=np.float64)
        self.velocity = np.zeros(3, dtype=np.float64)
        self.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
        self.angular_velocity = Vector3()

        self.last_imu_time_sec: Optional[float] = None
        self.last_gps_enu: Optional[np.ndarray] = None
        self.last_gps_time_sec: Optional[float] = None
        self.imu_stamp = self.gps_stamp = None
        self.last_path_pos: Optional[np.ndarray] = None

        self.path_msg = Path()
        self.path_msg.header.frame_id = self.frame_id

        latched_qos = rclpy.qos.QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.odom_pub = self.create_publisher(Odometry, "/gps_imu/odom", 10)
        self.pose_pub = self.create_publisher(PoseStamped, "/gps_imu/pose", 10)
        self.path_pub = self.create_publisher(Path, "/gps_imu/path", 10)
        self.home_pub = self.create_publisher(NavSatFix, "/gps_imu/home", latched_qos)

        self.create_subscription(
            NavSatFix, "/gps/fix", self._gps_callback, qos_profile_sensor_data
        )
        self.create_subscription(
            Imu, "/imu", self._imu_callback, qos_profile_sensor_data
        )

        period = 1.0 / max(1.0, publish_rate)
        self.create_timer(period, self._publish_state)
        self.get_logger().info("GPS+IMU fusion node started, waiting for /gps/fix and /imu.")

    def _gps_callback(self, msg: NavSatFix) -> None:
        """Process incoming NavSatFix and blend into local ENU position."""
        now_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if msg.status.status < 0 or (self.last_gps_time_sec is not None and now_sec <= self.last_gps_time_sec):
            return
        if not (
            -90 <= msg.latitude <= 90
            and -180 <= msg.longitude <= 180
            and math.isfinite(msg.altitude)
        ):
            return

        if self.home_fix is None:
            self.home_fix = msg
            self.home_pub.publish(msg)
            self.get_logger().info(
                f"Home GPS locked at lat={msg.latitude:.6f}, "
                f"lon={msg.longitude:.6f}, alt={msg.altitude:.2f} m"
            )

        gps_enu = latlon_to_enu(
            msg.latitude,
            msg.longitude,
            msg.altitude,
            self.home_fix.latitude,
            self.home_fix.longitude,
            self.home_fix.altitude,
        )

        if self.last_gps_enu is not None and self.last_gps_time_sec is not None:
            dt = now_sec - self.last_gps_time_sec
            if 0.01 < dt < 2.0:
                gps_vel = (gps_enu - self.last_gps_enu) / dt
                self.velocity = (
                    (1.0 - self.gps_alpha) * self.velocity + self.gps_alpha * gps_vel
                )

        # Complementary position correction toward GPS measurement.
        self.position = (1.0 - self.gps_alpha) * self.position + self.gps_alpha * gps_enu
        self.last_gps_enu = gps_enu
        self.last_gps_time_sec = now_sec
        self.gps_stamp = msg.header.stamp

    def _imu_callback(self, msg: Imu) -> None:
        """Propagate velocity and position using IMU orientation and acceleration."""
        now_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last_imu_time_sec is not None and now_sec <= self.last_imu_time_sec:
            return
        q, a, w = msg.orientation, msg.linear_acceleration, msg.angular_velocity
        if not (0.5 <= math.hypot(q.x, q.y, q.z, q.w) <= 1.5
                and all(map(math.isfinite, (a.x, a.y, a.z, w.x, w.y, w.z)))):
            return
        self.orientation = q
        self.angular_velocity = w
        self.imu_stamp = msg.header.stamp
        if self.last_imu_time_sec is None:
            self.last_imu_time_sec = now_sec
            return

        dt = now_sec - self.last_imu_time_sec
        self.last_imu_time_sec = now_sec
        if dt > 0.5 or self.home_fix is None:
            return

        rot = quaternion_to_rotation_matrix(msg.orientation)
        acc_body = np.array(
            [
                msg.linear_acceleration.x,
                msg.linear_acceleration.y,
                msg.linear_acceleration.z,
            ],
            dtype=np.float64,
        )
        # Rotate body acceleration to ENU world frame and subtract gravity.
        acc_world = rot @ acc_body - np.array([0.0, 0.0, GRAVITY_MPS2], dtype=np.float64)

        self.position, self.velocity = propagate(
            self.position, self.velocity, acc_world, dt, self.vel_damping
        )

    def _publish_state(self) -> None:
        """Publish fused Odometry, PoseStamped, and Path messages."""
        if self.imu_stamp is None or self.gps_stamp is None:
            return

        # A timer must never make stale sensor data appear fresh to the controller.
        now = self.imu_stamp if self.last_imu_time_sec < self.last_gps_time_sec else self.gps_stamp
        if self.get_clock().now().nanoseconds * 1e-9 - (now.sec + now.nanosec * 1e-9) > 0.3:
            return

        pose_msg = PoseStamped()
        pose_msg.header.stamp = now
        pose_msg.header.frame_id = self.frame_id
        pose_msg.pose.position.x = float(self.position[0])
        pose_msg.pose.position.y = float(self.position[1])
        pose_msg.pose.position.z = float(self.position[2])
        pose_msg.pose.orientation = self.orientation
        self.pose_pub.publish(pose_msg)

        odom_msg = Odometry()
        odom_msg.header = pose_msg.header
        odom_msg.child_frame_id = self.child_frame_id
        odom_msg.pose.pose = pose_msg.pose
        odom_msg.twist.twist.linear.x = float(self.velocity[0])
        odom_msg.twist.twist.linear.y = float(self.velocity[1])
        odom_msg.twist.twist.linear.z = float(self.velocity[2])
        odom_msg.twist.twist.angular = self.angular_velocity
        self.odom_pub.publish(odom_msg)

        if (
            self.last_path_pos is None
            or np.linalg.norm(self.position - self.last_path_pos) >= self.min_path_step
        ):
            self.path_msg.header.stamp = now
            self.path_msg.poses.append(pose_msg)
            if len(self.path_msg.poses) > self.max_path_length:
                self.path_msg.poses.pop(0)
            self.last_path_pos = self.position.copy()
            self.path_pub.publish(self.path_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GpsImuFusionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
