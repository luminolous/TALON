#!/usr/bin/env python3
"""2D LiDAR SLAM & Localization node for standard_vtol in ROS 2 / Gazebo.

Subscribes to /scan (LaserScan) and /odom (Odometry), builds a 2D log-odds
OccupancyGrid map via raycasting, computes a Gaussian-smoothed likelihood field,
performs bounded correlative scan-to-map matching, and broadcasts the REP-105
`map -> odom` TF transform alongside `/map`, `/localized_pose`, and `/drone_path`.
"""

import math
from typing import Optional

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from scipy.ndimage import distance_transform_edt
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_to_euler(q) -> tuple[float, float, float]:
    """Convert geometry_msgs Quaternion to (roll, pitch, yaw)."""
    sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z)
    cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (q.w * q.y - q.z * q.x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def yaw_to_quaternion(yaw: float) -> tuple[float, float, float, float]:
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


def bresenham_cells(x0: int, y0: int, x1: int, y1: int) -> tuple[list[int], list[int]]:
    """Return grid cells along the ray from (x0, y0) to (x1, y1) excluding endpoint."""
    xs: list[int] = []
    ys: list[int] = []
    dx = abs(x1 - x0)
    dy = abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx - dy
    cx, cy = x0, y0

    while cx != x1 or cy != y1:
        xs.append(cx)
        ys.append(cy)
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            cx += sx
        if e2 < dx:
            err += dx
            cy += sy
    return xs, ys


class LidarLocalizationNode(Node):
    """Correlative scan-matching localization + 2D OccupancyGrid mapping."""

    def __init__(self) -> None:
        super().__init__("lidar_localization")

        self.declare_parameter("map_frame", "map")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("map_resolution", 0.25)
        self.declare_parameter("map_width_m", 100.0)
        self.declare_parameter("map_height_m", 100.0)
        self.declare_parameter("lidar_offset_x", 0.32)
        self.declare_parameter("lidar_offset_y", 0.0)
        self.declare_parameter("min_flight_altitude", 0.9)
        self.declare_parameter("max_tilt_rad", 0.30)
        self.declare_parameter("min_update_dist", 0.25)
        self.declare_parameter("min_update_yaw", 0.12)
        self.declare_parameter("max_scan_points", 180)
        self.declare_parameter("min_map_cells_for_matching", 40)

        self._map_frame = str(self.get_parameter("map_frame").value)
        self._odom_frame = str(self.get_parameter("odom_frame").value)
        self._base_frame = str(self.get_parameter("base_frame").value)
        self._res = float(self.get_parameter("map_resolution").value)
        width_m = float(self.get_parameter("map_width_m").value)
        height_m = float(self.get_parameter("map_height_m").value)
        self._lidar_ox = float(self.get_parameter("lidar_offset_x").value)
        self._lidar_oy = float(self.get_parameter("lidar_offset_y").value)
        self._min_alt = float(self.get_parameter("min_flight_altitude").value)
        self._max_tilt = float(self.get_parameter("max_tilt_rad").value)
        self._min_update_dist = float(self.get_parameter("min_update_dist").value)
        self._min_update_yaw = float(self.get_parameter("min_update_yaw").value)
        self._max_scan_pts = int(self.get_parameter("max_scan_points").value)
        self._min_match_cells = int(
            self.get_parameter("min_map_cells_for_matching").value
        )

        self._width = int(round(width_m / self._res))
        self._height = int(round(height_m / self._res))
        self._origin_x = -0.5 * width_m
        self._origin_y = -0.5 * height_m

        self._log_odds = np.zeros((self._height, self._width), dtype=np.float32)
        self._likelihood = np.zeros((self._height, self._width), dtype=np.float32)
        self._hit_log_odds = 0.85
        self._miss_log_odds = -0.35
        self._min_log_odds = -4.0
        self._max_log_odds = 4.0

        # Current map -> odom correction (x, y, yaw)
        self._map_to_odom = (0.0, 0.0, 0.0)
        self._last_odom: Optional[Odometry] = None
        self._last_map_pose: Optional[tuple[float, float, float]] = None
        self._last_path_pose: Optional[tuple[float, float]] = None

        self._path = Path()
        self._path.header.frame_id = self._map_frame

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._map_pub = self.create_publisher(OccupancyGrid, "/map", map_qos)
        self._pose_pub = self.create_publisher(PoseStamped, "/localized_pose", 10)
        self._path_pub = self.create_publisher(Path, "/drone_path", 10)
        self._tf_broadcaster = TransformBroadcaster(self)

        self.create_subscription(
            LaserScan, "/scan", self._scan_callback, qos_profile_sensor_data
        )
        self.create_subscription(Odometry, "/odom", self._odom_callback, 20)

        self.create_timer(0.05, self._tf_timer_callback)
        self.create_timer(1.0, self._publish_map)
        self.get_logger().info(
            f"LiDAR Localization initialized ({self._width}x{self._height} @ {self._res}m)"
        )

    def _odom_callback(self, msg: Odometry) -> None:
        self._last_odom = msg

    def _tf_timer_callback(self) -> None:
        """Keep map -> odom TF fresh between scans."""
        stamp = self.get_clock().now().to_msg()
        self._broadcast_map_to_odom(stamp)

    def _scan_callback(self, scan: LaserScan) -> None:
        if self._last_odom is None:
            return

        odom_pos = self._last_odom.pose.pose.position
        odom_ori = self._last_odom.pose.pose.orientation
        roll, pitch, odom_yaw = quaternion_to_euler(odom_ori)
        odom_x, odom_y, odom_z = odom_pos.x, odom_pos.y, odom_pos.z

        pred_x, pred_y, pred_yaw = self._compose_pose(
            self._map_to_odom, (odom_x, odom_y, odom_yaw)
        )

        # Before reaching cruise altitude or during steep tilt, rely on odom prediction
        if (
            odom_z < self._min_alt
            or abs(roll) > self._max_tilt
            or abs(pitch) > self._max_tilt
        ):
            self._broadcast_map_to_odom(scan.header.stamp)
            self._publish_localized_pose(
                scan.header.stamp, pred_x, pred_y, odom_z, pred_yaw
            )
            return

        pts_base = self._extract_base_points(scan, roll, pitch)
        if pts_base.shape[0] < 10:
            self._broadcast_map_to_odom(scan.header.stamp)
            self._publish_localized_pose(
                scan.header.stamp, pred_x, pred_y, odom_z, pred_yaw
            )
            return

        occupied_count = int(np.count_nonzero(self._log_odds > 0.7))
        if occupied_count >= self._min_match_cells:
            est_x, est_y, est_yaw, improved = self._match_scan_to_map(
                pts_base, pred_x, pred_y, pred_yaw
            )
            if improved:
                dx = max(-0.08, min(0.08, est_x - pred_x))
                dy = max(-0.08, min(0.08, est_y - pred_y))
                dyaw = max(-0.03, min(0.03, wrap_angle(est_yaw - pred_yaw)))
                map_x = pred_x + 0.5 * dx
                map_y = pred_y + 0.5 * dy
                map_yaw = wrap_angle(pred_yaw + 0.5 * dyaw)
                self._map_to_odom = self._compute_map_to_odom(
                    (map_x, map_y, map_yaw), (odom_x, odom_y, odom_yaw)
                )
            else:
                map_x, map_y, map_yaw = pred_x, pred_y, pred_yaw
        else:
            map_x, map_y, map_yaw = pred_x, pred_y, pred_yaw

        self._broadcast_map_to_odom(scan.header.stamp)
        self._publish_localized_pose(
            scan.header.stamp, map_x, map_y, odom_z, map_yaw
        )

        if self._should_update_map(map_x, map_y, map_yaw):
            self._update_occupancy_grid(pts_base, map_x, map_y, map_yaw)
            self._last_map_pose = (map_x, map_y, map_yaw)

    def _extract_base_points(
        self, scan: LaserScan, roll: float, pitch: float
    ) -> np.ndarray:
        """Convert LaserScan ranges to 2D points in base_link XY plane."""
        ranges = np.asarray(scan.ranges, dtype=np.float32)
        n = ranges.shape[0]
        if n == 0:
            return np.empty((0, 2), dtype=np.float32)

        angles = scan.angle_min + np.arange(n, dtype=np.float32) * scan.angle_increment
        # Exclude near-max-range returns so slight range noise is not treated as hits
        valid = (
            np.isfinite(ranges)
            & (ranges >= scan.range_min)
            & (ranges <= scan.range_max - 0.5)
        )
        if not np.any(valid):
            return np.empty((0, 2), dtype=np.float32)

        r = ranges[valid]
        a = angles[valid]
        if r.shape[0] > self._max_scan_pts:
            step = max(1, r.shape[0] // self._max_scan_pts)
            r = r[::step]
            a = a[::step]

        cos_tilt = max(0.7, math.cos(roll) * math.cos(pitch))
        px = r * np.cos(a) * cos_tilt + self._lidar_ox
        py = r * np.sin(a) * cos_tilt + self._lidar_oy
        # Filter out any returns inside the standard_vtol airframe footprint
        airframe = (px >= -0.65) & (px <= 0.55) & (np.abs(py) <= 1.20)
        px = px[~airframe]
        py = py[~airframe]
        return np.stack((px, py), axis=1)

    def _match_scan_to_map(
        self, pts_base: np.ndarray, init_x: float, init_y: float, init_yaw: float
    ) -> tuple[float, float, float, bool]:
        """Two-stage correlative scan matcher against EDT likelihood field."""
        init_score = self._score_pose(pts_base, init_x, init_y, init_yaw, init_x, init_y, init_yaw)

        best_x, best_y, best_yaw, _ = self._correlative_search(
            pts_base,
            init_x,
            init_y,
            init_yaw,
            xy_offsets=np.array([-0.4, -0.2, 0.0, 0.2, 0.4], dtype=np.float32),
            yaw_offsets=np.linspace(-0.08, 0.08, 9, dtype=np.float32),
            prior_x=init_x,
            prior_y=init_y,
            prior_yaw=init_yaw,
        )

        best_x, best_y, best_yaw, best_score = self._correlative_search(
            pts_base,
            best_x,
            best_y,
            best_yaw,
            xy_offsets=np.array([-0.10, -0.05, 0.0, 0.05, 0.10], dtype=np.float32),
            yaw_offsets=np.linspace(-0.02, 0.02, 5, dtype=np.float32),
            prior_x=init_x,
            prior_y=init_y,
            prior_yaw=init_yaw,
        )
        improved = (best_score - init_score) > 0.015
        return best_x, best_y, best_yaw, improved

    def _score_pose(
        self,
        pts_base: np.ndarray,
        wx: float,
        wy: float,
        yaw: float,
        prior_x: float,
        prior_y: float,
        prior_yaw: float,
    ) -> float:
        inv_res = 1.0 / self._res
        c = math.cos(yaw)
        s = math.sin(yaw)
        rx = pts_base[:, 0] * c - pts_base[:, 1] * s
        ry = pts_base[:, 0] * s + pts_base[:, 1] * c
        gx = np.rint((wx + rx - self._origin_x) * inv_res).astype(np.int32)
        gy = np.rint((wy + ry - self._origin_y) * inv_res).astype(np.int32)
        mask = (gx >= 0) & (gx < self._width) & (gy >= 0) & (gy < self._height)
        if not np.any(mask):
            return -1e9
        avg_likelihood = float(np.sum(self._likelihood[gy[mask], gx[mask]])) / max(
            1, pts_base.shape[0]
        )
        prior_pen = (
            2.0 * ((wx - prior_x) ** 2 + (wy - prior_y) ** 2)
            + 5.0 * (wrap_angle(yaw - prior_yaw) ** 2)
        )
        return avg_likelihood - prior_pen

    def _correlative_search(
        self,
        pts_base: np.ndarray,
        cx: float,
        cy: float,
        cyaw: float,
        xy_offsets: np.ndarray,
        yaw_offsets: np.ndarray,
        prior_x: float,
        prior_y: float,
        prior_yaw: float,
    ) -> tuple[float, float, float, float]:
        bx = pts_base[:, 0]
        by = pts_base[:, 1]
        n_pts = max(1, pts_base.shape[0])
        best_score = -1e9
        best_pose = (cx, cy, cyaw, best_score)
        inv_res = 1.0 / self._res

        for dyaw in yaw_offsets:
            yaw = cyaw + float(dyaw)
            c = math.cos(yaw)
            s = math.sin(yaw)
            rx = bx * c - by * s
            ry = bx * s + by * c

            for dx in xy_offsets:
                wx = cx + float(dx)
                gx = np.rint((wx + rx - self._origin_x) * inv_res).astype(np.int32)
                valid_x = (gx >= 0) & (gx < self._width)

                for dy in xy_offsets:
                    wy = cy + float(dy)
                    gy = np.rint((wy + ry - self._origin_y) * inv_res).astype(np.int32)
                    mask = valid_x & (gy >= 0) & (gy < self._height)
                    if not np.any(mask):
                        continue

                    avg_likelihood = float(np.sum(self._likelihood[gy[mask], gx[mask]])) / n_pts
                    prior_pen = (
                        2.0 * ((wx - prior_x) ** 2 + (wy - prior_y) ** 2)
                        + 5.0 * (wrap_angle(yaw - prior_yaw) ** 2)
                    )
                    score = avg_likelihood - prior_pen
                    if score > best_score:
                        best_score = score
                        best_pose = (wx, wy, wrap_angle(yaw), score)

        return best_pose

    def _should_update_map(self, x: float, y: float, yaw: float) -> bool:
        if self._last_map_pose is None:
            return True
        lx, ly, lyaw = self._last_map_pose
        dist = math.hypot(x - lx, y - ly)
        dyaw = abs(wrap_angle(yaw - lyaw))
        return dist >= self._min_update_dist or dyaw >= self._min_update_yaw

    def _update_occupancy_grid(
        self, pts_base: np.ndarray, map_x: float, map_y: float, map_yaw: float
    ) -> None:
        c = math.cos(map_yaw)
        s = math.sin(map_yaw)

        sx = map_x + self._lidar_ox * c - self._lidar_oy * s
        sy = map_y + self._lidar_ox * s + self._lidar_oy * c
        sgx, sgy = self._world_to_grid(sx, sy)
        if not self._in_bounds(sgx, sgy):
            return

        wx = map_x + pts_base[:, 0] * c - pts_base[:, 1] * s
        wy = map_y + pts_base[:, 0] * s + pts_base[:, 1] * c

        for px, py in zip(wx, wy):
            gx, gy = self._world_to_grid(float(px), float(py))
            if not self._in_bounds(gx, gy):
                continue
            ray_xs, ray_ys = bresenham_cells(sgx, sgy, gx, gy)
            if ray_xs:
                self._log_odds[ray_ys, ray_xs] = np.clip(
                    self._log_odds[ray_ys, ray_xs] + self._miss_log_odds,
                    self._min_log_odds,
                    self._max_log_odds,
                )
            self._log_odds[gy, gx] = min(
                self._max_log_odds, float(self._log_odds[gy, gx]) + self._hit_log_odds
            )

        occ_mask = self._log_odds > 0.7
        if np.any(occ_mask):
            dist_cells = distance_transform_edt(~occ_mask)
            dist_m = dist_cells * self._res
            sigma_m = 0.30
            self._likelihood = np.exp(-0.5 * (dist_m / sigma_m) ** 2).astype(np.float32)
        else:
            self._likelihood.fill(0.0)

    def _world_to_grid(self, wx: float, wy: float) -> tuple[int, int]:
        gx = int(math.floor((wx - self._origin_x) / self._res))
        gy = int(math.floor((wy - self._origin_y) / self._res))
        return gx, gy

    def _in_bounds(self, gx: int, gy: int) -> bool:
        return 0 <= gx < self._width and 0 <= gy < self._height

    @staticmethod
    def _compose_pose(
        a: tuple[float, float, float], b: tuple[float, float, float]
    ) -> tuple[float, float, float]:
        ax, ay, ayaw = a
        bx, by, byaw = b
        c = math.cos(ayaw)
        s = math.sin(ayaw)
        return (
            ax + c * bx - s * by,
            ay + s * bx + c * by,
            wrap_angle(ayaw + byaw),
        )

    @staticmethod
    def _compute_map_to_odom(
        map_base: tuple[float, float, float],
        odom_base: tuple[float, float, float],
    ) -> tuple[float, float, float]:
        mx, my, myaw = map_base
        ox, oy, oyaw = odom_base
        dyaw = wrap_angle(myaw - oyaw)
        c = math.cos(dyaw)
        s = math.sin(dyaw)
        tx = mx - (c * ox - s * oy)
        ty = my - (s * ox + c * oy)
        return (tx, ty, dyaw)

    def _broadcast_map_to_odom(self, stamp) -> None:
        tf_msg = TransformStamped()
        tf_msg.header.stamp = stamp
        tf_msg.header.frame_id = self._map_frame
        tf_msg.child_frame_id = self._odom_frame
        tx, ty, tyaw = self._map_to_odom
        tf_msg.transform.translation.x = float(tx)
        tf_msg.transform.translation.y = float(ty)
        tf_msg.transform.translation.z = 0.0
        qx, qy, qz, qw = yaw_to_quaternion(tyaw)
        tf_msg.transform.rotation.x = qx
        tf_msg.transform.rotation.y = qy
        tf_msg.transform.rotation.z = qz
        tf_msg.transform.rotation.w = qw
        self._tf_broadcaster.sendTransform(tf_msg)

    def _publish_localized_pose(
        self, stamp, x: float, y: float, z: float, yaw: float
    ) -> None:
        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = self._map_frame
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = float(z)
        qx, qy, qz, qw = yaw_to_quaternion(yaw)
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        self._pose_pub.publish(pose)

        if (
            self._last_path_pose is None
            or math.hypot(x - self._last_path_pose[0], y - self._last_path_pose[1]) >= 0.3
        ):
            self._path.header.stamp = stamp
            self._path.poses.append(pose)
            if len(self._path.poses) > 1000:
                self._path.poses.pop(0)
            self._path_pub.publish(self._path)
            self._last_path_pose = (x, y)

    def _publish_map(self) -> None:
        grid = OccupancyGrid()
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.header.frame_id = self._map_frame
        grid.info.resolution = self._res
        grid.info.width = self._width
        grid.info.height = self._height
        grid.info.origin.position.x = self._origin_x
        grid.info.origin.position.y = self._origin_y
        grid.info.origin.position.z = 0.0
        grid.info.origin.orientation.w = 1.0

        data = np.full(self._log_odds.shape, -1, dtype=np.int8)
        known = np.abs(self._log_odds) > 0.05
        probs = 1.0 / (1.0 + np.exp(-self._log_odds[known]))
        data[known] = np.rint(probs * 100.0).astype(np.int8)
        grid.data = data.ravel().tolist()
        self._map_pub.publish(grid)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LidarLocalizationNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
