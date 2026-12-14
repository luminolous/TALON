#!/usr/bin/env python3
"""Autonomous GPS waypoint, lawnmower area search, IR engagement, and RTL node.

Subscribes to:
  - /gps_imu/odom (nav_msgs/msg/Odometry): fused local ENU pose
  - /gps_imu/home (sensor_msgs/msg/NavSatFix): home geodetic origin
  - /gps_waypoint (sensor_msgs/msg/NavSatFix): dynamic GPS waypoint input
  - /ir/target_detected, /ir/target_locked, /ir/target_offset, /ir/target_count
  - /mission/ammunition_dropped (std_msgs/msg/Bool)
  - /mission/ammo_remaining (std_msgs/msg/UInt32)

Publishes:
  - /gps/cmd_vel (geometry_msgs/msg/Twist): body-frame commands for LiDAR filter
  - /drone_enable (std_msgs/msg/Bool): enables MulticopterVelocityControl

Calls:
  - /controller/land (std_srvs/srv/Trigger): auto-land upon RTL arrival
"""

import math
from typing import Optional

import rclpy
from geometry_msgs.msg import Point, Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, ReliabilityPolicy
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Bool, UInt32
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

EARTH_RADIUS_M = 6378137.0


def clamp(value: float, minimum: float, maximum: float) -> float:
    """Clamp value to [minimum, maximum]."""
    return max(minimum, min(value, maximum))


def wrap_angle(angle: float) -> float:
    """Wrap angle in radians to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_to_euler(q) -> tuple[float, float, float]:
    """Extract (roll, pitch, yaw) in radians from a geometry_msgs Quaternion."""
    sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z)
    cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (q.w * q.y - q.z * q.x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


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


def generate_lawnmower_xy(
    min_x: float,
    max_x: float,
    min_y: float,
    max_y: float,
    lane_spacing: float,
) -> list[tuple[float, float]]:
    """Generate boustrophedon (lawnmower) sweep waypoints over a rectangular AOI."""
    spacing = max(5.0, lane_spacing)
    xs: list[float] = []
    cur_x = min_x
    while cur_x < max_x - 1e-3:
        xs.append(cur_x)
        cur_x += spacing
    xs.append(max_x)

    points: list[tuple[float, float]] = []
    for idx, x in enumerate(xs):
        if idx % 2 == 0:
            points.append((x, min_y))
            points.append((x, max_y))
        else:
            points.append((x, max_y))
            points.append((x, min_y))
    return points


class GpsWaypointNavNode(Node):
    """Autonomous mission navigator: search, IR target engagement, memory, and RTL."""

    def __init__(self) -> None:
        super().__init__("gps_waypoint_nav")

        self.declare_parameter("enabled", True)
        self.declare_parameter("waypoints_flat", [])
        self.declare_parameter("search_mode", True)
        self.declare_parameter("search_min_x", 55.0)
        self.declare_parameter("search_max_x", 122.0)
        self.declare_parameter("search_min_y", 10.0)
        self.declare_parameter("search_max_y", 85.0)
        self.declare_parameter("search_lane_spacing", 28.0)

        self.declare_parameter("target_world_x", 115.74)
        self.declare_parameter("target_world_y", 45.89)
        self.declare_parameter("waypoint_offset_x", 0.0)
        self.declare_parameter("waypoint_offset_y", 0.0)
        self.declare_parameter("demo_obstacle_waypoint", True)
        self.declare_parameter("obstacle_waypoint_x", 88.0)
        self.declare_parameter("obstacle_waypoint_y", 37.0)
        self.declare_parameter("route_waypoint_radius", 4.0)
        self.declare_parameter("world_latitude", -7.7956)
        self.declare_parameter("world_longitude", 110.3695)
        self.declare_parameter("waypoint_altitude", 124.0)
        self.declare_parameter("drop_altitude", 114.0)
        self.declare_parameter("loop_waypoints", False)
        self.declare_parameter("takeoff_altitude", 24.0)
        self.declare_parameter("cruise_speed", 3.2)
        self.declare_parameter("max_vertical_speed", 2.0)
        self.declare_parameter("max_yaw_rate", 1.2)
        self.declare_parameter("arrival_radius", 2.0)
        self.declare_parameter("visual_tracking_radius", 25.0)
        self.declare_parameter("engaged_target_radius", 12.0)
        self.declare_parameter("ir_half_fov_deg", 47.5)
        self.declare_parameter("enable_rtl", True)
        self.declare_parameter("altitude_tolerance", 1.0)
        self.declare_parameter("control_rate_hz", 20.0)
        self.declare_parameter("visual_align_speed_gain", 0.45)
        self.declare_parameter("visual_align_max_speed", 2.0)
        self.declare_parameter("visual_align_deadband", 0.05)
        self.declare_parameter("ir_ema_alpha", 0.35)

        self.home_fix: Optional[NavSatFix] = None
        self.current_odom: Optional[Odometry] = None
        self.waypoints_gps: list[tuple[float, float, float]] = []
        self.wp_index = 0
        self.taken_off = False
        self.rtl_active = False
        self.land_requested = False
        self.mission_completed = False

        self.target_detected = False
        self.target_locked = False
        self.target_count = 0
        self.target_offset = Point()
        self._filtered_offset_x = 0.0
        self._filtered_offset_y = 0.0
        self._offset_filter_ready = False

        self.payload_dropped = False
        self.ammo_remaining = 4
        self.engaged_targets: list[tuple[float, float]] = []
        self.target_hold_logged = False
        self._last_progress_log = None
        self._last_phase = None

        self._load_waypoints_from_param()
        self._parameter_callback_handle = self.add_on_set_parameters_callback(
            self._on_parameters_changed
        )

        latched_qos = rclpy.qos.QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.cmd_pub = self.create_publisher(Twist, "/gps/cmd_vel", 10)
        self.enable_pub = self.create_publisher(Bool, "/drone_enable", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/mission/markers", 10)
        self.land_client = self.create_client(Trigger, "/controller/land")

        self.create_subscription(Odometry, "/gps_imu/odom", self._odom_callback, 10)
        self.create_subscription(
            NavSatFix, "/gps_imu/home", self._home_callback, latched_qos
        )
        self.create_subscription(
            NavSatFix, "/gps_waypoint", self._waypoint_callback, 10
        )
        self.create_subscription(Bool, "/ir/target_detected", self._target_detected, 10)
        self.create_subscription(Bool, "/ir/target_locked", self._target_locked_cb, 10)
        self.create_subscription(UInt32, "/ir/target_count", self._target_count_cb, 10)
        self.create_subscription(Point, "/ir/target_offset", self._target_offset, 10)
        self.create_subscription(
            Bool, "/mission/ammunition_dropped", self._payload_dropped, 10
        )
        self.create_subscription(
            UInt32, "/mission/ammo_remaining", self._ammo_remaining_cb, 10
        )

        rate = float(self.get_parameter("control_rate_hz").value)
        self.create_timer(1.0 / max(1.0, rate), self._control_loop)
        self.create_timer(1.0, self._publish_mission_markers)
        mode_name = (
            "AOI lawnmower search"
            if bool(self.get_parameter("search_mode").value)
            else "direct target"
        )
        self.get_logger().info(
            f"GPS navigator initialized ({mode_name}) with {len(self.waypoints_gps)} waypoint(s)."
        )

    def _world_xy_to_gps(self, x: float, y: float) -> tuple[float, float]:
        """Convert world ENU meters relative to Gazebo origin into WGS84 lat/lon."""
        ref_lat = float(self.get_parameter("world_latitude").value)
        ref_lon = float(self.get_parameter("world_longitude").value)
        lat = ref_lat + math.degrees(y / EARTH_RADIUS_M)
        lon = ref_lon + math.degrees(
            x / (EARTH_RADIUS_M * math.cos(math.radians(ref_lat)))
        )
        return lat, lon

    def _load_waypoints_from_param(self) -> None:
        """Build GPS waypoints from explicit list, AOI lawnmower grid, or single target."""
        flat = list(self.get_parameter("waypoints_flat").value)
        self.waypoints_gps = []
        for i in range(0, len(flat) - 2, 3):
            self.waypoints_gps.append(
                (float(flat[i]), float(flat[i + 1]), float(flat[i + 2]))
            )
        if self.waypoints_gps:
            return

        alt = float(self.get_parameter("waypoint_altitude").value)
        if bool(self.get_parameter("search_mode").value):
            pts = generate_lawnmower_xy(
                float(self.get_parameter("search_min_x").value),
                float(self.get_parameter("search_max_x").value),
                float(self.get_parameter("search_min_y").value),
                float(self.get_parameter("search_max_y").value),
                float(self.get_parameter("search_lane_spacing").value),
            )
            for x, y in pts:
                lat, lon = self._world_xy_to_gps(x, y)
                self.waypoints_gps.append((lat, lon, alt))
            self.get_logger().info(
                f"Generated {len(self.waypoints_gps)} lawnmower search waypoints "
                f"at {alt:.1f} m WGS84."
            )
            return

        if bool(self.get_parameter("demo_obstacle_waypoint").value):
            ox = float(self.get_parameter("obstacle_waypoint_x").value)
            oy = float(self.get_parameter("obstacle_waypoint_y").value)
            olat, olon = self._world_xy_to_gps(ox, oy)
            self.waypoints_gps.append((olat, olon, alt))

        tx = float(self.get_parameter("target_world_x").value) + float(
            self.get_parameter("waypoint_offset_x").value
        )
        ty = float(self.get_parameter("target_world_y").value) + float(
            self.get_parameter("waypoint_offset_y").value
        )
        tlat, tlon = self._world_xy_to_gps(tx, ty)
        self.waypoints_gps.append((tlat, tlon, alt))

    def _on_parameters_changed(self, parameters):
        """Apply a changed target altitude to all active GPS waypoints."""
        new_altitude = next(
            (float(p.value) for p in parameters if p.name == "waypoint_altitude"),
            None,
        )
        if new_altitude is not None:
            self.waypoints_gps = [
                (lat, lon, new_altitude) for lat, lon, _alt in self.waypoints_gps
            ]
            self.get_logger().info(
                f"Updated active route target altitude to {new_altitude:.1f} m WGS84."
            )
        return SetParametersResult(successful=True)

    def _home_callback(self, msg: NavSatFix) -> None:
        if self.home_fix is None:
            self.home_fix = msg
            self.get_logger().info("Received home GPS reference.")

    def _odom_callback(self, msg: Odometry) -> None:
        self.current_odom = msg

    def _target_detected(self, msg: Bool) -> None:
        self.target_detected = msg.data
        if not msg.data:
            self._offset_filter_ready = False
            self._filtered_offset_x = 0.0
            self._filtered_offset_y = 0.0

    def _target_locked_cb(self, msg: Bool) -> None:
        self.target_locked = msg.data

    def _target_count_cb(self, msg: UInt32) -> None:
        self.target_count = int(msg.data)

    def _target_offset(self, msg: Point) -> None:
        self.target_offset = msg

    def _ammo_remaining_cb(self, msg: UInt32) -> None:
        self.ammo_remaining = int(msg.data)
        if self.ammo_remaining <= 0 and self.payload_dropped and not self.rtl_active:
            if bool(self.get_parameter("enable_rtl").value):
                self.rtl_active = True
                self.get_logger().info("Magazine empty (winchester); starting RTL.")
            else:
                self.mission_completed = True

    def _payload_dropped(self, msg: Bool) -> None:
        """Record engaged target ENU position on drop; trigger RTL when winchester."""
        if msg.data and not self.payload_dropped:
            self.payload_dropped = True
            self.target_hold_logged = False
            if self.current_odom is not None:
                p = self.current_odom.pose.pose.position
                self.engaged_targets.append((float(p.x), float(p.y)))
                self.get_logger().info(
                    f"Recorded engaged target #{len(self.engaged_targets)} at ENU "
                    f"({p.x:.1f}, {p.y:.1f}); waiting for dropper re-arm."
                )
            if not bool(self.get_parameter("search_mode").value) or self.ammo_remaining <= 0:
                if bool(self.get_parameter("enable_rtl").value):
                    self.rtl_active = True
                    self.get_logger().info("Magazine empty or single-target complete; starting RTL.")
                else:
                    self.mission_completed = True
        elif not msg.data and self.payload_dropped:
            self.payload_dropped = False
            self.get_logger().info("Dropper re-armed; resuming autonomous area search.")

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
        self.rtl_active = False

    def _compensated_ir_offset(self, roll: float, pitch: float) -> tuple[float, float]:
        """Apply virtual gimbal tilt compensation and EMA smoothing to IR offset.

        In FLU base_link (+X forward, +Y left, +Z up), a downward camera (-Z)
        tilts backward on +pitch and left on +roll, shifting a nadir target
        toward +X and -Y respectively. Subtracting those shifts stabilizes
        visual centering without a physical gimbal.
        """
        half_fov = math.radians(float(self.get_parameter("ir_half_fov_deg").value))
        tan_fov = max(0.2, math.tan(half_fov))
        # Clamp tilt angles so extreme transient angles cannot explode tan().
        p_clamped = clamp(pitch, -0.6, 0.6)
        r_clamped = clamp(roll, -0.6, 0.6)

        comp_x = clamp(self.target_offset.x - math.tan(p_clamped) / tan_fov, -1.0, 1.0)
        comp_y = clamp(self.target_offset.y + math.tan(r_clamped) / tan_fov, -1.0, 1.0)

        alpha = clamp(float(self.get_parameter("ir_ema_alpha").value), 0.05, 1.0)
        if not self._offset_filter_ready:
            self._filtered_offset_x = comp_x
            self._filtered_offset_y = comp_y
            self._offset_filter_ready = True
        else:
            self._filtered_offset_x = (1.0 - alpha) * self._filtered_offset_x + alpha * comp_x
            self._filtered_offset_y = (1.0 - alpha) * self._filtered_offset_y + alpha * comp_y
        return self._filtered_offset_x, self._filtered_offset_y

    def _estimate_target_enu(
        self, pos, roll: float, pitch: float, yaw: float
    ) -> tuple[float, float]:
        """Project tilt-compensated IR offset onto approximate ground ENU coordinates."""
        half_fov = math.radians(float(self.get_parameter("ir_half_fov_deg").value))
        ground_half_span = max(1.0, pos.z) * math.tan(half_fov)
        err_x, err_y = self._compensated_ir_offset(roll, pitch)
        dx_body = err_x * ground_half_span
        dy_body = err_y * ground_half_span
        dx_world = math.cos(yaw) * dx_body - math.sin(yaw) * dy_body
        dy_world = math.sin(yaw) * dx_body + math.cos(yaw) * dy_body
        return pos.x + dx_world, pos.y + dy_world

    def _is_already_engaged(self, tx_est: float, ty_est: float) -> bool:
        """Return True if estimated target is within memory radius of an engaged tank."""
        mem_radius = float(self.get_parameter("engaged_target_radius").value)
        return any(
            math.hypot(tx_est - ex, ty_est - ey) <= mem_radius
            for ex, ey in self.engaged_targets
        )

    def _publish_hover(self) -> None:
        """Command zero velocity to hold current position."""
        self.cmd_pub.publish(Twist())

    def _fly_to_enu(
        self,
        pos,
        yaw: float,
        tx: float,
        ty: float,
        tz: float,
        cruise_speed: float,
        max_vz: float,
        max_yaw_rate: float,
    ) -> float:
        """Publish body-frame velocity command toward local ENU (tx, ty, tz)."""
        dx = tx - pos.x
        dy = ty - pos.y
        dz = tz - pos.z
        horiz_dist = math.hypot(dx, dy)

        cmd = Twist()
        desired_yaw = math.atan2(dy, dx)
        yaw_error = wrap_angle(desired_yaw - yaw)

        dx_body = math.cos(yaw) * dx + math.sin(yaw) * dy
        dy_body = -math.sin(yaw) * dx + math.cos(yaw) * dy

        speed_scale = clamp(0.6 * horiz_dist, 0.0, cruise_speed)
        if horiz_dist > 1e-3:
            cmd.linear.x = speed_scale * (dx_body / horiz_dist)
            cmd.linear.y = speed_scale * (dy_body / horiz_dist)

        cmd.linear.z = clamp(0.8 * dz, -max_vz, max_vz)
        cmd.angular.z = clamp(1.2 * yaw_error, -max_yaw_rate, max_yaw_rate)
        self.cmd_pub.publish(cmd)
        return horiz_dist

    def _publish_mission_markers(self) -> None:
        """Publish RViz2 MarkerArray for AOI boundary, search path, and engaged targets."""
        if self.home_fix is None:
            return
        now = self.get_clock().now().to_msg()
        arr = MarkerArray()

        if bool(self.get_parameter("search_mode").value):
            min_x = float(self.get_parameter("search_min_x").value)
            max_x = float(self.get_parameter("search_max_x").value)
            min_y = float(self.get_parameter("search_min_y").value)
            max_y = float(self.get_parameter("search_max_y").value)
            alt = float(self.get_parameter("waypoint_altitude").value)
            corners = [
                (min_x, min_y), (max_x, min_y),
                (max_x, max_y), (min_x, max_y), (min_x, min_y),
            ]
            aoi = Marker()
            aoi.header.frame_id = "map"
            aoi.header.stamp = now
            aoi.ns = "mission_aoi"
            aoi.id = 0
            aoi.type = Marker.LINE_STRIP
            aoi.action = Marker.ADD
            aoi.scale.x = 0.6
            aoi.color.r = 1.0
            aoi.color.g = 0.85
            aoi.color.b = 0.0
            aoi.color.a = 0.9
            for wx, wy in corners:
                lat, lon = self._world_xy_to_gps(wx, wy)
                ex, ey, ez = latlon_to_enu(
                    lat, lon, alt,
                    self.home_fix.latitude, self.home_fix.longitude, self.home_fix.altitude,
                )
                aoi.points.append(Point(x=ex, y=ey, z=ez))
            arr.markers.append(aoi)

        if self.waypoints_gps:
            route = Marker()
            route.header.frame_id = "map"
            route.header.stamp = now
            route.ns = "mission_route"
            route.id = 1
            route.type = Marker.LINE_STRIP
            route.action = Marker.ADD
            route.scale.x = 0.4
            route.color.r = 0.1
            route.color.g = 0.9
            route.color.b = 1.0
            route.color.a = 0.85
            for lat, lon, alt in self.waypoints_gps:
                ex, ey, ez = latlon_to_enu(
                    lat, lon, alt,
                    self.home_fix.latitude, self.home_fix.longitude, self.home_fix.altitude,
                )
                route.points.append(Point(x=ex, y=ey, z=ez))
            arr.markers.append(route)

        for idx, (ex, ey) in enumerate(self.engaged_targets):
            sphere = Marker()
            sphere.header.frame_id = "map"
            sphere.header.stamp = now
            sphere.ns = "engaged_targets"
            sphere.id = 100 + idx
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose.position.x = ex
            sphere.pose.position.y = ey
            sphere.pose.position.z = 1.5
            sphere.pose.orientation.w = 1.0
            sphere.scale.x = 4.0
            sphere.scale.y = 4.0
            sphere.scale.z = 4.0
            sphere.color.r = 1.0
            sphere.color.g = 0.25
            sphere.color.b = 0.1
            sphere.color.a = 0.85
            arr.markers.append(sphere)

        self.marker_pub.publish(arr)

    def _trigger_auto_land(self) -> None:
        """Request /controller/land once upon completing RTL."""
        if self.land_requested:
            return
        self.land_requested = True
        if self.land_client.service_is_ready():
            self.land_client.call_async(Trigger.Request())
            self.get_logger().info("RTL complete; requested /controller/land.")
        else:
            self.get_logger().warn("RTL complete; /controller/land service unavailable, hovering.")

    def _control_loop(self) -> None:
        """Run mission state machine: TAKEOFF -> SEARCH -> ENGAGE -> RTL -> LAND."""
        enabled = bool(self.get_parameter("enabled").value)
        self.enable_pub.publish(Bool(data=enabled))
        if not enabled or self.home_fix is None or self.current_odom is None:
            return

        if self.mission_completed:
            self._publish_hover()
            return

        pos = self.current_odom.pose.pose.position
        roll, pitch, yaw = quaternion_to_euler(self.current_odom.pose.pose.orientation)

        takeoff_alt = float(self.get_parameter("takeoff_altitude").value)
        cruise_speed = float(self.get_parameter("cruise_speed").value)
        max_vz = float(self.get_parameter("max_vertical_speed").value)
        max_yaw_rate = float(self.get_parameter("max_yaw_rate").value)
        arrival_radius = float(self.get_parameter("arrival_radius").value)
        alt_tol = float(self.get_parameter("altitude_tolerance").value)
        search_mode = bool(self.get_parameter("search_mode").value)

        # 1) Takeoff to reconnaissance altitude.
        if not self.taken_off:
            dz = takeoff_alt - pos.z
            if abs(dz) <= alt_tol:
                self.taken_off = True
                self.get_logger().info("Takeoff altitude reached; starting mission.")
            else:
                cmd = Twist()
                cmd.linear.z = clamp(0.8 * dz, -max_vz, max_vz)
                self.cmd_pub.publish(cmd)
                return

        # 2) Hold steady while dropper finishes impact verification and re-arming.
        if self.payload_dropped and not self.rtl_active:
            self._publish_hover()
            self._log_progress("POST-DROP / RE-ARMING", 0.0)
            return

        # 3) Return to Launch (home ENU 0, 0) and auto-land.
        if self.rtl_active:
            dist_home = math.hypot(pos.x, pos.y)
            if dist_home <= arrival_radius:
                self._publish_hover()
                self._trigger_auto_land()
                self.mission_completed = True
                self._log_progress("LANDING AT HOME", dist_home)
                return
            self._fly_to_enu(
                pos, yaw, 0.0, 0.0, takeoff_alt, cruise_speed, max_vz, max_yaw_rate
            )
            self._log_progress("RTL (RETURNING HOME)", dist_home)
            return

        # 4) Opportunistic IR engagement (in search_mode) or final-waypoint engagement.
        can_engage_ir = False
        if self.ammo_remaining > 0 and (self.target_detected or self.target_locked):
            tx_est, ty_est = self._estimate_target_enu(pos, roll, pitch, yaw)
            if not self._is_already_engaged(tx_est, ty_est):
                if search_mode:
                    can_engage_ir = True
                elif self.wp_index == len(self.waypoints_gps) - 1:
                    tlat, tlon, talt = self.waypoints_gps[self.wp_index]
                    wx, wy, _ = latlon_to_enu(
                        tlat, tlon, talt,
                        self.home_fix.latitude, self.home_fix.longitude, self.home_fix.altitude,
                    )
                    visual_radius = float(self.get_parameter("visual_tracking_radius").value)
                    if math.hypot(wx - pos.x, wy - pos.y) <= visual_radius:
                        can_engage_ir = True

        if can_engage_ir:
            drop_alt_wgs84 = float(self.get_parameter("drop_altitude").value)
            drop_z_enu = drop_alt_wgs84 - self.home_fix.altitude
            dz_drop = drop_z_enu - pos.z

            if not self.target_locked or abs(dz_drop) > max(alt_tol, 1.5):
                self.target_hold_logged = False
                cmd = Twist()
                if self.target_detected:
                    gain = float(self.get_parameter("visual_align_speed_gain").value)
                    max_spd = float(self.get_parameter("visual_align_max_speed").value)
                    deadband = float(self.get_parameter("visual_align_deadband").value)
                    half_fov = math.radians(float(self.get_parameter("ir_half_fov_deg").value))
                    ground_half_span = max(4.0, pos.z) * math.tan(half_fov)
                    err_x, err_y = self._filtered_offset_x, self._filtered_offset_y
                    if abs(err_x) < deadband:
                        err_x = 0.0
                    if abs(err_y) < deadband:
                        err_y = 0.0
                    # Scale normalized image error into ground meters so high-altitude
                    # approach stays brisk while near-center fine alignment stays smooth.
                    dx_m = err_x * ground_half_span
                    dy_m = err_y * ground_half_span
                    cmd.linear.x = clamp(dx_m * gain, -max_spd, max_spd)
                    cmd.linear.y = clamp(dy_m * gain, -max_spd, max_spd)
                cmd.linear.z = clamp(0.8 * dz_drop, -max_vz, max_vz)
                self.cmd_pub.publish(cmd)
                self._log_progress("ENGAGING / LOCKING TARGET", abs(dz_drop))
                return

            if not self.target_hold_logged:
                self.get_logger().info(
                    f"IR target locked at drop altitude ({pos.z:.1f} m AGL); holding hover for drop."
                )
                self.target_hold_logged = True
            self._publish_hover()
            self._log_progress("HOVERING / WAITING FOR DROP", 0.0)
            return

        # 5) Waypoint / Lawnmower AOI sweep progression.
        if not self.waypoints_gps or self.wp_index >= len(self.waypoints_gps):
            if bool(self.get_parameter("enable_rtl").value):
                self.rtl_active = True
                self.get_logger().info("Search grid completed; starting RTL.")
            else:
                self.mission_completed = True
                self._publish_hover()
            return

        target_lat, target_lon, target_alt = self.waypoints_gps[self.wp_index]
        tx, ty, tz = latlon_to_enu(
            target_lat, target_lon, target_alt,
            self.home_fix.latitude, self.home_fix.longitude, self.home_fix.altitude,
        )
        horiz_dist = math.hypot(tx - pos.x, ty - pos.y)
        dz = tz - pos.z

        wp_radius = float(self.get_parameter("route_waypoint_radius").value)
        is_final = self.wp_index == len(self.waypoints_gps) - 1
        if horiz_dist <= wp_radius and abs(dz) <= max(alt_tol, 1.5):
            if search_mode or not is_final:
                self.wp_index += 1
                self.get_logger().info(
                    f"Reached waypoint {self.wp_index}/{len(self.waypoints_gps)}."
                )
                if self.wp_index >= len(self.waypoints_gps):
                    if bool(self.get_parameter("loop_waypoints").value):
                        self.wp_index = 0
                    elif bool(self.get_parameter("enable_rtl").value):
                        self.rtl_active = True
                        self.get_logger().info("Search grid completed; starting RTL.")
                    else:
                        self.mission_completed = True
                return

        self._fly_to_enu(pos, yaw, tx, ty, tz, cruise_speed, max_vz, max_yaw_rate)
        phase = (
            f"AREA SEARCH ({self.wp_index + 1}/{len(self.waypoints_gps)})"
            if search_mode
            else ("APPROACHING TARGET" if is_final else "OBSTACLE COURSE")
        )
        self._log_progress(phase, horiz_dist)

    def _log_progress(self, phase: str, distance_m: float) -> None:
        """Print concise periodic mission state."""
        now = self.get_clock().now()
        if self._last_progress_log is not None:
            if (now - self._last_progress_log).nanoseconds / 1e9 < 2.0:
                return
        self._last_progress_log = now
        if phase != self._last_phase:
            self._last_phase = phase
            self.get_logger().info(f"Mission phase: {phase}")
        offset = (
            f"; IR offset=({self.target_offset.x:+.2f}, {self.target_offset.y:+.2f})"
            if self.target_detected
            else ""
        )
        self.get_logger().info(
            f"{phase}: dist={distance_m:.1f} m; IR targets={self.target_count}; "
            f"lock={'yes' if self.target_locked else 'no'}; ammo={self.ammo_remaining}; "
            f"engaged={len(self.engaged_targets)}{offset}"
        )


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
