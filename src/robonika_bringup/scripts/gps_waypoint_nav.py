#!/usr/bin/env python3
"""GPS waypoint navigation node using fused GPS+IMU local ENU state.

Subscribes to:
  - /gps_imu/odom (nav_msgs/msg/Odometry): current local ENU pose
  - /gps_imu/home (sensor_msgs/msg/NavSatFix): home geodetic origin
  - /gps_waypoint (sensor_msgs/msg/NavSatFix): dynamic GPS waypoint input

Publishes:
  - /gps/cmd_vel (geometry_msgs/msg/Twist): body-frame commands for LiDAR safety filtering
  - /drone_enable (std_msgs/msg/Bool): enables MulticopterVelocityControl
"""

import math
from typing import Optional

import rclpy
from geometry_msgs.msg import Point, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, ReliabilityPolicy
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Bool

EARTH_RADIUS_M = 6378137.0


def clamp(value: float, minimum: float, maximum: float) -> float:
    """Clamp value to [minimum, maximum]."""
    return max(minimum, min(value, maximum))


def wrap_angle(angle: float) -> float:
    """Wrap angle in radians to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_to_yaw(q) -> float:
    """Extract yaw angle in radians from a geometry_msgs Quaternion."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def latlon_to_enu(
    lat_deg: float,
    lon_deg: float,
    alt_m: float,
    ref_lat_deg: float,
    ref_lon_deg: float,
    ref_alt_m: float,
) -> tuple[float, float, float]:
    """Convert WGS84 coordinates into local ENU (east, north, up) meters."""
    d_lat = math.radians(lat_deg - ref_lat_deg)
    d_lon = math.radians(lon_deg - ref_lon_deg)
    ref_lat_rad = math.radians(ref_lat_deg)

    east = d_lon * EARTH_RADIUS_M * math.cos(ref_lat_rad)
    north = d_lat * EARTH_RADIUS_M
    up = alt_m - ref_alt_m
    return east, north, up


class GpsWaypointNavNode(Node):
    """Navigates the drone sequentially through geodetic GPS waypoints."""

    def __init__(self) -> None:
        super().__init__("gps_waypoint_nav")

        self.declare_parameter("enabled", True)
        self.declare_parameter(
            "waypoints_flat",
            [
                -7.79518776,
                110.37054941,
                115.0,
            ],
        )
        self.declare_parameter("loop_waypoints", False)
        self.declare_parameter("takeoff_altitude", 12.0)
        self.declare_parameter("cruise_speed", 1.2)
        self.declare_parameter("max_vertical_speed", 1.0)
        self.declare_parameter("max_yaw_rate", 0.8)
        self.declare_parameter("arrival_radius", 1.5)
        self.declare_parameter("altitude_tolerance", 0.6)
        self.declare_parameter("control_rate_hz", 20.0)
        self.declare_parameter("visual_align_speed_gain", 0.8)
        self.declare_parameter("visual_align_max_speed", 0.5)

        self.home_fix: Optional[NavSatFix] = None
        self.current_odom: Optional[Odometry] = None
        self.waypoints_gps: list[tuple[float, float, float]] = []
        self.wp_index = 0
        self.taken_off = False
        self.mission_completed = False
        self.target_detected = False
        self.target_locked = False
        self.target_offset = Point()
        self.payload_dropped = False
        self.target_hold_logged = False

        self._load_waypoints_from_param()

        latched_qos = rclpy.qos.QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.cmd_pub = self.create_publisher(Twist, "/gps/cmd_vel", 10)
        self.enable_pub = self.create_publisher(Bool, "/drone_enable", 10)

        self.create_subscription(Odometry, "/gps_imu/odom", self._odom_callback, 10)
        self.create_subscription(
            NavSatFix, "/gps_imu/home", self._home_callback, latched_qos
        )
        self.create_subscription(
            NavSatFix, "/gps_waypoint", self._waypoint_callback, 10
        )
        self.create_subscription(Bool, "/ir/target_detected", self._target_detected, 10)
        self.create_subscription(Bool, "/ir/target_locked", self._target_locked_cb, 10)
        self.create_subscription(Point, "/ir/target_offset", self._target_offset, 10)
        self.create_subscription(Bool, "/mission/ammunition_dropped", self._payload_dropped, 10)

        rate = float(self.get_parameter("control_rate_hz").value)
        self.create_timer(1.0 / max(1.0, rate), self._control_loop)
        self.get_logger().info(
            f"GPS waypoint navigator initialized with {len(self.waypoints_gps)} waypoint(s)."
        )

    def _load_waypoints_from_param(self) -> None:
        """Parse flat [lat, lon, alt, ...] parameter into waypoint tuples."""
        flat = list(self.get_parameter("waypoints_flat").value)
        self.waypoints_gps = []
        for i in range(0, len(flat) - 2, 3):
            self.waypoints_gps.append(
                (float(flat[i]), float(flat[i + 1]), float(flat[i + 2]))
            )

    def _home_callback(self, msg: NavSatFix) -> None:
        """Store latched geodetic home reference."""
        if self.home_fix is None:
            self.home_fix = msg
            self.get_logger().info("Received home GPS reference.")

    def _odom_callback(self, msg: Odometry) -> None:
        """Update latest fused local ENU odometry."""
        self.current_odom = msg

    def _target_detected(self, msg: Bool) -> None:
        self.target_detected = msg.data

    def _target_locked_cb(self, msg: Bool) -> None:
        self.target_locked = msg.data

    def _target_offset(self, msg: Point) -> None:
        self.target_offset = msg

    def _payload_dropped(self, msg: Bool) -> None:
        if msg.data and not self.payload_dropped:
            self.payload_dropped = True
            self.mission_completed = True
            self.wp_index = len(self.waypoints_gps)
            self.get_logger().info("Payload release confirmed; holding at target waypoint.")

    def _waypoint_callback(self, msg: NavSatFix) -> None:
        """Append a runtime GPS waypoint received on /gps_waypoint."""
        if not (
            math.isfinite(msg.latitude)
            and math.isfinite(msg.longitude)
            and math.isfinite(msg.altitude)
        ):
            return
        self.waypoints_gps.append((msg.latitude, msg.longitude, msg.altitude))
        self.mission_completed = False
        self.get_logger().info(
            f"Added GPS waypoint #{len(self.waypoints_gps)}: "
            f"lat={msg.latitude:.6f}, lon={msg.longitude:.6f}, alt={msg.altitude:.2f} m"
        )

    def _publish_hover(self) -> None:
        """Command zero velocity to hold current position."""
        self.cmd_pub.publish(Twist())

    def _control_loop(self) -> None:
        """Compute body-frame velocity commands toward active GPS waypoint."""
        enabled = bool(self.get_parameter("enabled").value)
        self.enable_pub.publish(Bool(data=enabled))
        if not enabled:
            return

        if self.payload_dropped:
            self._publish_hover()
            return

        if self.home_fix is None or self.current_odom is None:
            return

        pos = self.current_odom.pose.pose.position
        yaw = quaternion_to_yaw(self.current_odom.pose.pose.orientation)

        takeoff_alt = float(self.get_parameter("takeoff_altitude").value)
        cruise_speed = float(self.get_parameter("cruise_speed").value)
        max_vz = float(self.get_parameter("max_vertical_speed").value)
        max_yaw_rate = float(self.get_parameter("max_yaw_rate").value)
        arrival_radius = float(self.get_parameter("arrival_radius").value)
        alt_tol = float(self.get_parameter("altitude_tolerance").value)
        loop_wps = bool(self.get_parameter("loop_waypoints").value)

        cmd = Twist()

        # Climb to safe takeoff altitude before horizontal navigation.
        if not self.taken_off:
            dz = takeoff_alt - pos.z
            if abs(dz) <= alt_tol:
                self.taken_off = True
                self.get_logger().info("Takeoff altitude reached, starting GPS waypoints.")
            else:
                cmd.linear.z = clamp(0.8 * dz, -max_vz, max_vz)
                self.cmd_pub.publish(cmd)
                return

        if not self.waypoints_gps or self.wp_index >= len(self.waypoints_gps):
            self._publish_hover()
            return

        target_lat, target_lon, target_alt = self.waypoints_gps[self.wp_index]
        tx, ty, tz = latlon_to_enu(
            target_lat,
            target_lon,
            target_alt,
            self.home_fix.latitude,
            self.home_fix.longitude,
            self.home_fix.altitude,
        )

        dx = tx - pos.x
        dy = ty - pos.y
        dz = tz - pos.z
        horiz_dist = math.hypot(dx, dy)

        if horiz_dist <= arrival_radius and abs(dz) <= alt_tol:
            if not self.target_locked:
                self.target_hold_logged = False
                if self.target_detected:
                    # IR offset is expressed in body-forward/body-left axes,
                    # which is also the command convention consumed by Flight.
                    gain = float(self.get_parameter("visual_align_speed_gain").value)
                    max_speed = float(self.get_parameter("visual_align_max_speed").value)
                    cmd.linear.x = clamp(self.target_offset.x * gain, -max_speed, max_speed)
                    cmd.linear.y = clamp(self.target_offset.y * gain, -max_speed, max_speed)
                # Keep altitude while waiting for a thermal detection or nudging
                # the target centroid into the camera's centered lock zone.
                cmd.linear.z = clamp(0.8 * dz, -max_vz, max_vz)
                self.cmd_pub.publish(cmd)
                return

            if not self.target_hold_logged:
                self.get_logger().info(
                    f"IR target centered at waypoint {self.wp_index + 1}/{len(self.waypoints_gps)}; holding for stable hover."
                )
                self.target_hold_logged = True
            # Keep the same waypoint active until the dropper confirms the
            # payload release. If momentum moves the target out of the lock
            # zone while braking, visual alignment resumes automatically.
            self._publish_hover()
            return

        desired_yaw = math.atan2(dy, dx)
        yaw_error = wrap_angle(desired_yaw - yaw)

        # Commands use body-forward/body-left axes; Flight rotates them to ENU.
        dx_body = math.cos(yaw) * dx + math.sin(yaw) * dy
        dy_body = -math.sin(yaw) * dx + math.cos(yaw) * dy

        speed_scale = clamp(0.6 * horiz_dist, 0.0, cruise_speed)
        if horiz_dist > 1e-3:
            cmd.linear.x = speed_scale * (dx_body / horiz_dist)
            cmd.linear.y = speed_scale * (dy_body / horiz_dist)

        cmd.linear.z = clamp(0.8 * dz, -max_vz, max_vz)
        cmd.angular.z = clamp(1.2 * yaw_error, -max_yaw_rate, max_yaw_rate)
        self.cmd_pub.publish(cmd)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GpsWaypointNavNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
