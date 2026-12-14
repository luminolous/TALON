#!/usr/bin/env python3
"""3D LiDAR obstacle avoidance and localized waypoint navigation node.

Uses:
  - /scan/points (PointCloud2) from 3D multi-layer LiDAR (-50°..+15°)
  - /down_scan/points (PointCloud2) from belly downward LiDAR (±25° cone)
  - TF2 (`map -> base_link`) & /odom (Odometry) for 3D pose & altitude control
  - /cmd_vel (Twist) + /drone_enable (Bool) to command Gazebo MulticopterVelocityControl

Performs 3D obstacle avoidance:
  - Vertical slab check (|dz| <= vertical_clearance) for swept-corridor & sector steering
  - 360-degree lateral potential-field repulsion around the 2.14 m wingspan
  - Downward obstacle/terrain clearance check (+vz climb boost when flying over objects)
  - Overhead clearance check (prevents climbing into overhangs)
"""

import copy
import math
from typing import Optional

import numpy as np
import rclpy
import sensor_msgs_py.point_cloud2 as pc2
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener


def clamp(value: float, minimum: float, maximum: float) -> float:
    return max(minimum, min(value, maximum))


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_to_euler(q) -> tuple[float, float, float]:
    sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z)
    cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (q.w * q.y - q.z * q.x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def rotation_roll_pitch(roll: float, pitch: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]], dtype=np.float32)
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]], dtype=np.float32)
    return ry @ rx


def cloud_to_xyz(msg: PointCloud2) -> np.ndarray:
    pts = pc2.read_points_numpy(msg, field_names=("x", "y", "z"), skip_nans=True)
    if pts.size == 0:
        return np.empty((0, 3), dtype=np.float32)
    arr = np.asarray(pts, dtype=np.float32).reshape(-1, 3)
    return arr[np.all(np.isfinite(arr), axis=1)]


class LidarObstacleAvoidance(Node):
    """3D LiDAR obstacle avoidance with TF2-localized waypoint navigation."""

    def __init__(self) -> None:
        super().__init__("lidar_obstacle_avoidance")

        self.declare_parameter("enabled", True)
        self.declare_parameter("cruise_speed", 0.9)
        self.declare_parameter("warning_distance", 10.5)
        self.declare_parameter("stop_distance", 6.0)
        self.declare_parameter("safety_radius", 3.6)
        self.declare_parameter("corridor_half_width", 2.2)
        self.declare_parameter("vertical_clearance", 1.2)
        self.declare_parameter("min_under_clearance", 1.2)
        self.declare_parameter("min_above_clearance", 1.0)
        self.declare_parameter("ground_height_threshold", 0.25)
        self.declare_parameter("lidar_offset_xyz", [0.32, 0.0, 0.225])
        self.declare_parameter("down_lidar_offset_xyz", [0.20, 0.0, -0.082])
        self.declare_parameter("max_sensor_range", 35.0)
        self.declare_parameter("turn_speed", 0.65)
        self.declare_parameter("target_altitude", 1.6)
        self.declare_parameter("altitude_gain", 0.9)
        self.declare_parameter("max_vertical_speed", 0.8)
        self.declare_parameter("use_waypoints", True)
        self.declare_parameter("external_navigation", False)
        self.declare_parameter("waypoint_tolerance", 2.2)
        self.declare_parameter(
            "waypoints_flat", [12.0, 0.0, 20.0, 0.0, 17.0, -5.0, 0.0, 0.0]
        )

        self._lidar_offset = np.array(
            self.get_parameter("lidar_offset_xyz").value, dtype=np.float32
        )
        self._down_offset = np.array(
            self.get_parameter("down_lidar_offset_xyz").value, dtype=np.float32
        )

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self.create_subscription(
            PointCloud2, "/scan/points", self.top_cloud_callback, qos_profile_sensor_data
        )
        self.create_subscription(
            PointCloud2,
            "/down_scan/points",
            self.down_cloud_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(Odometry, "/odom", self.odom_callback, 10)
        self.create_subscription(Twist, "/gps/cmd_vel", self.navigation_callback, 10)

        self._cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self._enable_pub = self.create_publisher(Bool, "/drone_enable", 10)

        self._top_pts: Optional[np.ndarray] = None
        self._down_pts: Optional[np.ndarray] = None
        self._odom: Optional[Odometry] = None
        self._navigation_command: Optional[Twist] = None
        self._navigation_command_time = None
        self._last_scan_time = self.get_clock().now()
        self._turn_direction = 1.0
        self._bypass_direction = 0.0
        self._avoid_hold_until = None
        self._waypoint_idx = 0
        self._takeoff_complete = False
        self._was_enabled = True

        self.create_timer(0.1, self.control_loop)
        self.create_timer(1.0, self._publish_enable)

    def _publish_enable(self) -> None:
        msg = Bool()
        msg.data = True
        self._enable_pub.publish(msg)

    def odom_callback(self, msg: Odometry) -> None:
        self._odom = msg

    def navigation_callback(self, msg: Twist) -> None:
        self._navigation_command = copy.deepcopy(msg)
        self._navigation_command_time = self.get_clock().now()

    def top_cloud_callback(self, msg: PointCloud2) -> None:
        pts = cloud_to_xyz(msg)
        if self._top_pts is None:
            self.get_logger().info("First 3D LiDAR point cloud received.")
        self._top_pts = pts + self._lidar_offset if pts.size else np.empty((0, 3), dtype=np.float32)
        self._last_scan_time = self.get_clock().now()

    def down_cloud_callback(self, msg: PointCloud2) -> None:
        pts = cloud_to_xyz(msg)
        if pts.size == 0:
            self._down_pts = None
            return
        bx = pts[:, 2] + self._down_offset[0]
        by = pts[:, 1] + self._down_offset[1]
        bz = -pts[:, 0] + self._down_offset[2]
        self._down_pts = np.stack((bx, by, bz), axis=1)

    def _get_localized_pose(self) -> Optional[tuple[float, float, float, float, float, float]]:
        """Return (x, y, z, roll, pitch, yaw) using TF2 `map -> base_link` + /odom attitude."""
        if self._odom is None:
            return None
        q_odom = self._odom.pose.pose.orientation
        roll, pitch, odom_yaw = quaternion_to_euler(q_odom)
        p_odom = self._odom.pose.pose.position

        try:
            tf = self._tf_buffer.lookup_transform(
                "map", "base_link", rclpy.time.Time(), timeout=Duration(seconds=0.02)
            )
            t = tf.transform.translation
            _, _, map_yaw = quaternion_to_euler(tf.transform.rotation)
            return (t.x, t.y, t.z, roll, pitch, map_yaw)
        except TransformException:
            return (p_odom.x, p_odom.y, p_odom.z, roll, pitch, odom_yaw)

    def _get_waypoints(self) -> list[tuple[float, float]]:
        flat = list(self.get_parameter("waypoints_flat").value)
        return [(float(flat[i]), float(flat[i + 1])) for i in range(0, len(flat) - 1, 2)]

    def control_loop(self) -> None:
        external_navigation = bool(self.get_parameter("external_navigation").value)
        command = Twist()
        if external_navigation:
            if (self._navigation_command is None or self._navigation_command_time is None
                    or (self.get_clock().now() - self._navigation_command_time).nanoseconds > 500_000_000):
                self._cmd_pub.publish(command)
                return
            command = copy.deepcopy(self._navigation_command)
        enabled = bool(self.get_parameter("enabled").value)
        if not enabled:
            if self._was_enabled:
                self._cmd_pub.publish(command)
                self._was_enabled = False
            return
        self._was_enabled = True

        pose = self._get_localized_pose()
        if pose is None:
            self._cmd_pub.publish(command)
            return

        x, y, z, roll, pitch, yaw = pose
        max_vz = float(self.get_parameter("max_vertical_speed").value)
        if not external_navigation:
            target_alt = float(self.get_parameter("target_altitude").value)
            alt_gain = float(self.get_parameter("altitude_gain").value)
            command.linear.z = clamp((target_alt - z) * alt_gain, -max_vz, max_vz)

        if not external_navigation and not self._takeoff_complete:
            if z >= target_alt - 0.25:
                self._takeoff_complete = True
                self.get_logger().info(
                    f"Target altitude reached ({z:.2f} m); starting 3D autonomous flight."
                )
            else:
                self._cmd_pub.publish(command)
                return

        scan_age = (self.get_clock().now() - self._last_scan_time).nanoseconds / 1e9
        if self._top_pts is None or scan_age > 1.0:
            self._cmd_pub.publish(command)
            self.get_logger().warning(
                "No recent 3D LiDAR data; hovering in place.", throttle_duration_sec=2.0
            )
            return

        if self._down_pts is not None and self._down_pts.shape[0] > 0:
            pts_base = np.vstack((self._top_pts, self._down_pts))
        else:
            pts_base = self._top_pts

        if pts_base.shape[0] == 0:
            self._cmd_pub.publish(command)
            return

        # Exclude drone's own airframe returns
        airframe = (
            (pts_base[:, 0] >= -0.65)
            & (pts_base[:, 0] <= 0.55)
            & (np.abs(pts_base[:, 1]) <= 1.20)
            & (np.abs(pts_base[:, 2]) <= 0.35)
        )
        # The top LiDAR sees the belly and rotor hubs at ranges below 0.4 m.
        # Those self-returns otherwise look like a very close floor/ceiling and
        # can force an endless climb or descent even in open air.
        self_echo = (
            (np.hypot(pts_base[:, 0], pts_base[:, 1]) < 0.75)
            & (np.abs(pts_base[:, 2]) < 0.75)
        )
        pts_base = pts_base[~(airframe | self_echo)]
        if pts_base.shape[0] == 0:
            self._cmd_pub.publish(command)
            return

        r_rp = rotation_roll_pitch(roll, pitch)
        pts_level = (r_rp @ pts_base.T).T
        z_world = pts_level[:, 2] + z
        ground_thresh = float(self.get_parameter("ground_height_threshold").value)
        vert_clear = float(self.get_parameter("vertical_clearance").value)
        rmax = float(self.get_parameter("max_sensor_range").value)

        # 1) Downward / overhead 3D vertical clearance
        horiz_r = np.hypot(pts_level[:, 0], pts_level[:, 1])
        under_mask = (horiz_r <= 1.55) & (pts_level[:, 2] < -0.15)
        min_under = (
            float(np.min(-pts_level[under_mask, 2])) if np.any(under_mask) else rmax
        )
        above_mask = (horiz_r <= 1.55) & (pts_level[:, 2] > 0.15)
        min_above = (
            float(np.min(pts_level[above_mask, 2])) if np.any(above_mask) else rmax
        )

        min_under_req = float(self.get_parameter("min_under_clearance").value)
        min_above_req = float(self.get_parameter("min_above_clearance").value)
        if min_under < min_under_req:
            climb_boost = clamp((min_under_req - min_under) * 1.1, 0.0, max_vz)
            command.linear.z = clamp(max(command.linear.z, climb_boost), -max_vz, max_vz)
        if min_above < min_above_req:
            command.linear.z = min(command.linear.z, -0.25)

        # 2) Horizontal obstacle checks inside the drone's 3D vertical collision slab
        slab_mask = (
            (np.abs(pts_level[:, 2]) <= vert_clear)
            & (z_world > ground_thresh)
        )
        slab = pts_level[slab_mask]

        stop_dist = float(self.get_parameter("stop_distance").value)
        warn_dist = float(self.get_parameter("warning_distance").value)
        safety_radius = float(self.get_parameter("safety_radius").value)
        corridor_hw = float(self.get_parameter("corridor_half_width").value)
        cruise_speed = float(self.get_parameter("cruise_speed").value)
        turn_speed = float(self.get_parameter("turn_speed").value)

        desired_yaw_rate = command.angular.z if external_navigation else 0.0
        if not external_navigation and bool(self.get_parameter("use_waypoints").value):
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

        if slab.shape[0] == 0:
            self._bypass_direction = 0.0
            self._avoid_hold_until = None
            if not external_navigation:
                command.linear.x = cruise_speed
                command.angular.z = desired_yaw_rate
            self._cmd_pub.publish(command)
            return

        sx = slab[:, 0]
        sy = slab[:, 1]
        s_dist = np.hypot(sx, sy)
        s_ang = np.arctan2(sy, sx)

        corridor_mask = (sx > 0.1) & (np.abs(sy) <= corridor_hw)
        front_corridor = float(np.min(sx[corridor_mask])) if np.any(corridor_mask) else rmax

        front_cone_mask = np.abs(s_ang) <= math.radians(48.0)
        front_cone = float(np.min(s_dist[front_cone_mask])) if np.any(front_cone_mask) else rmax
        front = min(front_corridor, front_cone)

        fl_mask = (s_ang >= math.radians(30.0)) & (s_ang <= math.radians(105.0))
        fr_mask = (s_ang <= math.radians(-30.0)) & (s_ang >= math.radians(-105.0))
        front_left = float(np.min(s_dist[fl_mask])) if np.any(fl_mask) else rmax
        front_right = float(np.min(s_dist[fr_mask])) if np.any(fr_mask) else rmax

        sl_mask = (s_ang >= math.radians(55.0)) & (s_ang <= math.radians(130.0))
        sr_mask = (s_ang <= math.radians(-55.0)) & (s_ang >= math.radians(-130.0))
        side_left = float(np.min(s_dist[sl_mask])) if np.any(sl_mask) else rmax
        side_right = float(np.min(s_dist[sr_mask])) if np.any(sr_mask) else rmax

        now = self.get_clock().now()
        nav_speed = math.hypot(command.linear.x, command.linear.y)
        bypass_speed = min(1.3, 0.85 * cruise_speed)

        if external_navigation and nav_speed > 0.08:
            # Lateral wall-follow bypass for external GPS navigation: slide
            # along the clearer side instead of yawing in place and fighting
            # gps_waypoint_nav's pull back into wide buildings.
            if front < stop_dist:
                if self._bypass_direction == 0.0:
                    self._bypass_direction = 1.0 if front_left >= front_right else -1.0
                self._avoid_hold_until = now + Duration(seconds=2.5)
                chosen_side = side_left if self._bypass_direction > 0.0 else side_right
                opp_side = side_right if self._bypass_direction > 0.0 else side_left
                command.linear.x = -0.3 if front < safety_radius else 0.0
                command.angular.z = 0.0
                if chosen_side > safety_radius:
                    command.linear.y = self._bypass_direction * bypass_speed
                elif opp_side > safety_radius:
                    self._bypass_direction *= -1.0
                    command.linear.y = self._bypass_direction * bypass_speed
                else:
                    command.linear.y = 0.0
                    if min_above >= min_above_req:
                        command.linear.z = max(command.linear.z, 0.6)
            elif front < warn_dist:
                if self._bypass_direction == 0.0:
                    self._bypass_direction = 1.0 if front_left >= front_right else -1.0
                self._avoid_hold_until = now + Duration(seconds=2.0)
                ratio = (front - stop_dist) / max(0.1, warn_dist - stop_dist)
                scale = clamp(ratio, 0.0, 1.0)
                command.linear.x = command.linear.x * scale
                command.linear.y = self._bypass_direction * bypass_speed * (1.0 - 0.4 * scale)
                command.angular.z = 0.0
            elif self._avoid_hold_until is not None and now < self._avoid_hold_until:
                # Hold forward clearance past the building corner without
                # letting external nav strafe back into the building side wall.
                wall_side = side_right if self._bypass_direction > 0.0 else side_left
                if wall_side < warn_dist:
                    self._avoid_hold_until = now + Duration(seconds=0.8)
                    command.linear.x = max(command.linear.x, 0.8 * cruise_speed)
                    # Prevent lateral motion back toward the obstacle wall.
                    if command.linear.y * self._bypass_direction < 0.0:
                        command.linear.y = 0.0
                    command.angular.z = 0.0
            else:
                self._bypass_direction = 0.0
                self._avoid_hold_until = None
        else:
            self._bypass_direction = 0.0
            self._avoid_hold_until = None
            if front < stop_dist:
                command.linear.x = 0.0
                command.linear.y = 0.0
                if abs(front_left - front_right) > 0.5:
                    self._turn_direction = 1.0 if front_left > front_right else -1.0
                command.angular.z = self._turn_direction * turn_speed
                if min_above >= min_above_req:
                    command.linear.z = max(command.linear.z, 0.5)
            elif front < warn_dist:
                ratio = (front - stop_dist) / max(0.1, warn_dist - stop_dist)
                scale = clamp(ratio, 0.0, 1.0)
                forward_speed = command.linear.x if external_navigation else cruise_speed
                command.linear.x = forward_speed * scale
                avoid_bias = (front_left - front_right) / (front_left + front_right + 1e-3)
                avoid_yaw = clamp(avoid_bias * turn_speed * 1.8, -turn_speed, turn_speed)
                command.angular.z = clamp(
                    0.80 * avoid_yaw + 0.20 * desired_yaw_rate, -turn_speed, turn_speed
                )
            else:
                if not external_navigation:
                    command.linear.x = cruise_speed
                    command.angular.z = desired_yaw_rate

        # 3) 360-degree potential-field repulsion in the drone's 3D collision slab
        min_idx = int(np.argmin(s_dist))
        min_obs_dist = float(s_dist[min_idx])
        if min_obs_dist < safety_radius and min_obs_dist > 1e-3:
            obs_xb = float(sx[min_idx])
            obs_yb = float(sy[min_idx])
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
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
