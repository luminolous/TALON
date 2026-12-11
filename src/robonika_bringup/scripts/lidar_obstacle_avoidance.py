#!/usr/bin/env python3
"""LiDAR-based obstacle avoidance and localized waypoint navigation node.

Uses:
  - /scan (LaserScan) for swept-corridor braking and 360-degree close-obstacle
    potential-field repulsion (accounting for standard_vtol's 2.14 m wingspan)
  - TF2 (`map -> base_link`) & /odom (Odometry) for localized 3D pose & altitude hold
  - /cmd_vel (Twist) + /drone_enable (Bool) to command Gazebo MulticopterVelocityControl
"""

import math
from typing import Optional

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener


def clamp(value: float, minimum: float, maximum: float) -> float:
    return max(minimum, min(value, maximum))


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def extract_base_points(
    scan: LaserScan, lidar_offset_x: float
) -> list[tuple[float, float, float, float]]:
    """Return (angle_lidar, dist_lidar, x_base, y_base) excluding airframe self-hits."""
    points: list[tuple[float, float, float, float]] = []
    for index, distance in enumerate(scan.ranges):
        if math.isfinite(distance) and scan.range_min <= distance <= scan.range_max:
            angle = wrap_angle(scan.angle_min + index * scan.angle_increment)
            xb = distance * math.cos(angle) + lidar_offset_x
            yb = distance * math.sin(angle)
            if -0.65 <= xb <= 0.55 and abs(yb) <= 1.20:
                continue
            points.append((angle, distance, xb, yb))
    return points


def sector_min(
    points: list[tuple[float, float, float, float]],
    angle_low: float,
    angle_high: float,
    default: float,
) -> float:
    values = [d for a, d, _, _ in points if angle_low <= a <= angle_high]
    return min(values) if values else default


def corridor_front_min(
    points: list[tuple[float, float, float, float]],
    corridor_half_width: float,
    default: float,
) -> float:
    """Closest forward distance in base_link within the swept wingspan corridor."""
    closest = default
    for _, _, xb, yb in points:
        if xb > 0.1 and abs(yb) <= corridor_half_width and xb < closest:
            closest = xb
    return closest


def closest_obstacle_360(
    points: list[tuple[float, float, float, float]],
) -> tuple[float, float, float]:
    """Return (min_dist, obs_x_base, obs_y_base) from base_link center."""
    best_dist = float("inf")
    best_x = 0.0
    best_y = 0.0
    for _, _, xb, yb in points:
        d = math.hypot(xb, yb)
        if d < best_dist:
            best_dist = d
            best_x = xb
            best_y = yb
    return best_dist, best_x, best_y


class LidarObstacleAvoidance(Node):
    """Reactive LiDAR obstacle avoidance with TF2-localized waypoint navigation."""

    def __init__(self) -> None:
        super().__init__("lidar_obstacle_avoidance")

        self.declare_parameter("enabled", True)
        self.declare_parameter("cruise_speed", 0.9)
        self.declare_parameter("warning_distance", 7.5)
        self.declare_parameter("stop_distance", 4.2)
        self.declare_parameter("safety_radius", 2.8)
        self.declare_parameter("corridor_half_width", 1.65)
        self.declare_parameter("lidar_offset_x", 0.32)
        self.declare_parameter("turn_speed", 0.65)
        self.declare_parameter("target_altitude", 1.6)
        self.declare_parameter("altitude_gain", 0.9)
        self.declare_parameter("max_vertical_speed", 0.8)
        self.declare_parameter("use_waypoints", True)
        self.declare_parameter("waypoint_tolerance", 2.2)
        self.declare_parameter(
            "waypoints_flat", [12.0, 0.0, 20.0, 0.0, 17.0, -5.0, 0.0, 0.0]
        )

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self.create_subscription(
            LaserScan, "/scan", self.scan_callback, qos_profile_sensor_data
        )
        self.create_subscription(Odometry, "/odom", self.odom_callback, 10)

        self._cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self._enable_pub = self.create_publisher(Bool, "/drone_enable", 10)

        self._scan: Optional[LaserScan] = None
        self._odom: Optional[Odometry] = None
        self._last_scan_time = self.get_clock().now()
        self._turn_direction = 1.0  # +1 left, -1 right (hysteresis)
        self._waypoint_idx = 0
        self._takeoff_complete = False

        self.create_timer(0.1, self.control_loop)
        self.create_timer(1.0, self._publish_enable)

    def _publish_enable(self) -> None:
        msg = Bool()
        msg.data = bool(self.get_parameter("enabled").value)
        self._enable_pub.publish(msg)

    def odom_callback(self, msg: Odometry) -> None:
        self._odom = msg

    def scan_callback(self, scan: LaserScan) -> None:
        if self._scan is None:
            self.get_logger().info("First LiDAR scan received.")
        self._scan = scan
        self._last_scan_time = self.get_clock().now()

    def _get_localized_pose(self) -> Optional[tuple[float, float, float, float]]:
        """Query (x, y, z, yaw) in `map` frame via TF2, falling back to /odom."""
        try:
            tf = self._tf_buffer.lookup_transform(
                "map", "base_link", rclpy.time.Time(), timeout=Duration(seconds=0.02)
            )
            t = tf.transform.translation
            r = tf.transform.rotation
            return (t.x, t.y, t.z, yaw_from_quaternion(r))
        except TransformException:
            if self._odom is None:
                return None
            p = self._odom.pose.pose.position
            q = self._odom.pose.pose.orientation
            return (p.x, p.y, p.z, yaw_from_quaternion(q))

    def _get_waypoints(self) -> list[tuple[float, float]]:
        flat = list(self.get_parameter("waypoints_flat").value)
        return [(float(flat[i]), float(flat[i + 1])) for i in range(0, len(flat) - 1, 2)]

    def control_loop(self) -> None:
        command = Twist()
        if not self.get_parameter("enabled").value:
            self._cmd_pub.publish(command)
            return

        pose = self._get_localized_pose()
        if pose is None:
            self._cmd_pub.publish(command)
            return

        x, y, z, yaw = pose
        target_alt = float(self.get_parameter("target_altitude").value)
        alt_error = target_alt - z
        command.linear.z = clamp(
            alt_error * float(self.get_parameter("altitude_gain").value),
            -float(self.get_parameter("max_vertical_speed").value),
            float(self.get_parameter("max_vertical_speed").value),
        )

        # Climb to safe cruise altitude before horizontal flight
        if not self._takeoff_complete:
            if z >= target_alt - 0.25:
                self._takeoff_complete = True
                self.get_logger().info(
                    f"Target altitude reached ({z:.2f} m); starting autonomous flight."
                )
            else:
                self._cmd_pub.publish(command)
                return

        scan_age = (self.get_clock().now() - self._last_scan_time).nanoseconds / 1e9
        if self._scan is None or scan_age > 1.0:
            self._cmd_pub.publish(command)
            self.get_logger().warning(
                "No recent LiDAR scan; hovering in place.", throttle_duration_sec=2.0
            )
            return

        lidar_ox = float(self.get_parameter("lidar_offset_x").value)
        points = extract_base_points(self._scan, lidar_ox)
        if not points:
            self._cmd_pub.publish(command)
            self.get_logger().warning(
                "LiDAR scan has no valid ranges; hovering.", throttle_duration_sec=2.0
            )
            return

        rmax = self._scan.range_max
        corridor_hw = float(self.get_parameter("corridor_half_width").value)
        front_corridor = corridor_front_min(points, corridor_hw, rmax)
        front_cone = sector_min(points, math.radians(-48.0), math.radians(48.0), rmax)
        front = min(front_corridor, front_cone)

        front_left = sector_min(points, math.radians(30.0), math.radians(105.0), rmax)
        front_right = sector_min(points, math.radians(-105.0), math.radians(-30.0), rmax)

        stop_dist = float(self.get_parameter("stop_distance").value)
        warn_dist = float(self.get_parameter("warning_distance").value)
        safety_radius = float(self.get_parameter("safety_radius").value)
        cruise_speed = float(self.get_parameter("cruise_speed").value)
        turn_speed = float(self.get_parameter("turn_speed").value)

        desired_yaw_rate = 0.0
        if bool(self.get_parameter("use_waypoints").value):
            waypoints = self._get_waypoints()
            if waypoints:
                wx, wy = waypoints[self._waypoint_idx]
                dist_to_wp = math.hypot(wx - x, wy - y)
                if dist_to_wp <= float(self.get_parameter("waypoint_tolerance").value):
                    self._waypoint_idx = (self._waypoint_idx + 1) % len(waypoints)
                    wx, wy = waypoints[self._waypoint_idx]
                    self.get_logger().info(
                        f"Waypoint reached; next waypoint -> ({wx:.1f}, {wy:.1f})"
                    )
                goal_heading = math.atan2(wy - y, wx - x)
                heading_err = wrap_angle(goal_heading - yaw)
                desired_yaw_rate = clamp(heading_err * 0.85, -turn_speed, turn_speed)

        if front < stop_dist:
            command.linear.x = 0.0
            if abs(front_left - front_right) > 0.5:
                self._turn_direction = 1.0 if front_left > front_right else -1.0
            command.angular.z = self._turn_direction * turn_speed
        elif front < warn_dist:
            ratio = (front - stop_dist) / max(0.1, warn_dist - stop_dist)
            command.linear.x = cruise_speed * clamp(ratio, 0.15, 1.0)
            avoid_bias = (front_left - front_right) / (front_left + front_right + 1e-3)
            avoid_yaw = clamp(avoid_bias * turn_speed * 1.8, -turn_speed, turn_speed)
            command.angular.z = clamp(
                0.80 * avoid_yaw + 0.20 * desired_yaw_rate, -turn_speed, turn_speed
            )
        else:
            command.linear.x = cruise_speed
            command.angular.z = desired_yaw_rate

        # 360-degree potential-field repulsion when any obstacle nears the wingspan
        min_obs_dist, obs_xb, obs_yb = closest_obstacle_360(points)
        if min_obs_dist < safety_radius and min_obs_dist > 1e-3:
            rep_mag = 0.85 * (safety_radius - min_obs_dist) / safety_radius
            ux = -obs_xb / min_obs_dist
            uy = -obs_yb / min_obs_dist
            command.linear.x = clamp(command.linear.x + rep_mag * ux, -0.7, cruise_speed)
            command.linear.y = clamp(command.linear.y + rep_mag * uy, -0.7, 0.7)

        self._cmd_pub.publish(command)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LidarObstacleAvoidance()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
