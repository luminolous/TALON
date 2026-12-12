#!/usr/bin/env python3
"""3D LiDAR SLAM & Localization node for standard_vtol in ROS 2 / Gazebo.

Subscribes to:
  - /scan/points (PointCloud2) from the 3D multi-layer top LiDAR (-50°..+15°)
  - /down_scan/points (PointCloud2) from the belly downward LiDAR
  - /odom (Odometry)

Builds:
  - 3D voxel obstacle map (/map_3d, PointCloud2)
  - 2D projected log-odds OccupancyGrid (/map) for fast EDT scan matching

Publishes:
  - TF `map -> odom` (REP-105)
  - /localized_pose (PoseStamped in `map` frame)
  - /drone_path (Path in `map` frame)
"""

import math
from typing import Optional

import numpy as np
import rclpy
import sensor_msgs_py.point_cloud2 as pc2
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
from sensor_msgs.msg import PointCloud2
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


def rotation_roll_pitch(roll: float, pitch: float) -> np.ndarray:
    """Return 3x3 rotation matrix R_y(pitch) @ R_x(roll) to level base_link."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]], dtype=np.float32)
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]], dtype=np.float32)
    return ry @ rx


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


def cloud_to_xyz(msg: PointCloud2) -> np.ndarray:
    """Extract finite (N, 3) float32 XYZ array from PointCloud2."""
    pts = pc2.read_points_numpy(msg, field_names=("x", "y", "z"), skip_nans=True)
    if pts.size == 0:
        return np.empty((0, 3), dtype=np.float32)
    arr = np.asarray(pts, dtype=np.float32).reshape(-1, 3)
    finite = np.all(np.isfinite(arr), axis=1)
    return arr[finite]


class LidarLocalizationNode(Node):
    """3D PointCloud2 LiDAR localization + 3D voxel & 2D OccupancyGrid mapping."""

    def __init__(self) -> None:
        super().__init__("lidar_localization")

        self.declare_parameter("map_frame", "map")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("map_resolution", 0.25)
        self.declare_parameter("voxel_resolution", 0.35)
        self.declare_parameter("map_width_m", 100.0)
        self.declare_parameter("map_height_m", 100.0)
        self.declare_parameter("lidar_offset_xyz", [0.32, 0.0, 0.225])
        self.declare_parameter("down_lidar_offset_xyz", [0.20, 0.0, -0.082])
        self.declare_parameter("ground_height_threshold", 0.30)
        self.declare_parameter("min_flight_altitude", 0.85)
        self.declare_parameter("max_tilt_rad", 0.35)
        self.declare_parameter("min_update_dist", 0.25)
        self.declare_parameter("min_update_yaw", 0.12)
        self.declare_parameter("max_match_points", 240)
        self.declare_parameter("min_map_cells_for_matching", 40)

        self._map_frame = str(self.get_parameter("map_frame").value)
        self._odom_frame = str(self.get_parameter("odom_frame").value)
        self._base_frame = str(self.get_parameter("base_frame").value)
        self._res = float(self.get_parameter("map_resolution").value)
        self._voxel_res = float(self.get_parameter("voxel_resolution").value)
        width_m = float(self.get_parameter("map_width_m").value)
        height_m = float(self.get_parameter("map_height_m").value)
        self._lidar_offset = np.array(
            self.get_parameter("lidar_offset_xyz").value, dtype=np.float32
        )
        self._down_offset = np.array(
            self.get_parameter("down_lidar_offset_xyz").value, dtype=np.float32
        )
        self._ground_z = float(self.get_parameter("ground_height_threshold").value)
        self._min_alt = float(self.get_parameter("min_flight_altitude").value)
        self._max_tilt = float(self.get_parameter("max_tilt_rad").value)
        self._min_update_dist = float(self.get_parameter("min_update_dist").value)
        self._min_update_yaw = float(self.get_parameter("min_update_yaw").value)
        self._max_match_pts = int(self.get_parameter("max_match_points").value)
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
        self._miss_log_odds = -0.30
        self._min_log_odds = -4.0
        self._max_log_odds = 4.0

        self._voxels: set[tuple[int, int, int]] = set()
        self._max_voxels = 25000

        # Current map -> odom correction (x, y, z, yaw)
        self._map_to_odom = (0.0, 0.0, 0.0, 0.0)
        self._last_odom: Optional[Odometry] = None
        self._last_down_pts: Optional[np.ndarray] = None
        self._last_map_pose: Optional[tuple[float, float, float]] = None
        self._last_path_pose: Optional[tuple[float, float, float]] = None

        self._path = Path()
        self._path.header.frame_id = self._map_frame

        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._map_pub = self.create_publisher(OccupancyGrid, "/map", latched_qos)
        self._map3d_pub = self.create_publisher(PointCloud2, "/map_3d", latched_qos)
        self._pose_pub = self.create_publisher(PoseStamped, "/localized_pose", 10)
        self._path_pub = self.create_publisher(Path, "/drone_path", 10)
        self._tf_broadcaster = TransformBroadcaster(self)

        self.create_subscription(
            PointCloud2, "/scan/points", self._cloud_callback, qos_profile_sensor_data
        )
        self.create_subscription(
            PointCloud2,
            "/down_scan/points",
            self._down_cloud_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(Odometry, "/odom", self._odom_callback, 20)

        self.create_timer(0.05, self._tf_timer_callback)
        self.create_timer(1.0, self._publish_maps)
        self.get_logger().info(
            f"3D LiDAR Localization initialized (2D {self._width}x{self._height}@{self._res}m, 3D voxel@{self._voxel_res}m)"
        )

    def _odom_callback(self, msg: Odometry) -> None:
        self._last_odom = msg

    def _down_cloud_callback(self, msg: PointCloud2) -> None:
        pts = cloud_to_xyz(msg)
        if pts.size == 0:
            self._last_down_pts = None
            return
        # down_lidar_link has pitch=+pi/2 relative to base_link:
        # R_y(+pi/2) @ [sx, sy, sz]^T = [sz, sy, -sx]^T
        bx = pts[:, 2] + self._down_offset[0]
        by = pts[:, 1] + self._down_offset[1]
        bz = -pts[:, 0] + self._down_offset[2]
        self._last_down_pts = np.stack((bx, by, bz), axis=1)

    def _tf_timer_callback(self) -> None:
        stamp = self.get_clock().now().to_msg()
        self._broadcast_map_to_odom(stamp)

    def _cloud_callback(self, msg: PointCloud2) -> None:
        if self._last_odom is None:
            return

        odom_pos = self._last_odom.pose.pose.position
        odom_ori = self._last_odom.pose.pose.orientation
        roll, pitch, odom_yaw = quaternion_to_euler(odom_ori)
        odom_x, odom_y, odom_z = odom_pos.x, odom_pos.y, odom_pos.z

        pred_x, pred_y, pred_yaw = self._compose_pose_2d(
            (self._map_to_odom[0], self._map_to_odom[1], self._map_to_odom[3]),
            (odom_x, odom_y, odom_yaw),
        )
        pred_z = odom_z + self._map_to_odom[2]

        if (
            odom_z < self._min_alt
            or abs(roll) > self._max_tilt
            or abs(pitch) > self._max_tilt
        ):
            self._broadcast_map_to_odom(msg.header.stamp)
            self._publish_localized_pose(
                msg.header.stamp, pred_x, pred_y, pred_z, pred_yaw
            )
            return

        raw_top = cloud_to_xyz(msg)
        if raw_top.shape[0] == 0:
            self._broadcast_map_to_odom(msg.header.stamp)
            return

        # Transform top LiDAR points into base_link, filter out drone airframe
        top_base = raw_top + self._lidar_offset
        if self._last_down_pts is not None and self._last_down_pts.shape[0] > 0:
            pts_base = np.vstack((top_base, self._last_down_pts))
        else:
            pts_base = top_base

        airframe = (
            (pts_base[:, 0] >= -0.65)
            & (pts_base[:, 0] <= 0.55)
            & (np.abs(pts_base[:, 1]) <= 1.20)
            & (np.abs(pts_base[:, 2]) <= 0.35)
        )
        pts_base = pts_base[~airframe]
        if pts_base.shape[0] < 15:
            self._broadcast_map_to_odom(msg.header.stamp)
            return

        # Level into horizontal/vertical frame aligned with base yaw
        r_rp = rotation_roll_pitch(roll, pitch)
        pts_level = (r_rp @ pts_base.T).T
        z_world = pts_level[:, 2] + pred_z

        # Separate 3D obstacle points above ground from ground-plane points
        obs_mask = (z_world > self._ground_z) & (z_world < 25.0)
        obs_level = pts_level[obs_mask]
        obs_z_world = z_world[obs_mask]

        # Use clean structural points (above ground clutter/tanks) for 2D scan matching
        struct_mask = (z_world > 0.75) & (z_world < 25.0) & (np.abs(pts_level[:, 2]) <= 1.2)
        struct_xy = pts_level[struct_mask, :2]

        if struct_xy.shape[0] >= 12:
            match_pts = struct_xy
            if match_pts.shape[0] > self._max_match_pts:
                step = max(1, match_pts.shape[0] // self._max_match_pts)
                match_pts = match_pts[::step]

            occupied_count = int(np.count_nonzero(self._log_odds > 0.7))
            if occupied_count >= self._min_match_cells:
                est_x, est_y, est_yaw, improved = self._match_scan_to_map(
                    match_pts, pred_x, pred_y, pred_yaw
                )
                if improved:
                    dx = max(-0.08, min(0.08, est_x - pred_x))
                    dy = max(-0.08, min(0.08, est_y - pred_y))
                    dyaw = max(-0.03, min(0.03, wrap_angle(est_yaw - pred_yaw)))
                    map_x = pred_x + 0.5 * dx
                    map_y = pred_y + 0.5 * dy
                    map_yaw = wrap_angle(pred_yaw + 0.5 * dyaw)
                else:
                    map_x, map_y, map_yaw = pred_x, pred_y, pred_yaw
            else:
                map_x, map_y, map_yaw = pred_x, pred_y, pred_yaw
        else:
            map_x, map_y, map_yaw = pred_x, pred_y, pred_yaw

        tx, ty, dyaw = self._compute_map_to_odom(
            (map_x, map_y, map_yaw), (odom_x, odom_y, odom_yaw)
        )
        self._map_to_odom = (tx, ty, 0.0, dyaw)
        map_z = odom_z

        self._broadcast_map_to_odom(msg.header.stamp)
        self._publish_localized_pose(
            msg.header.stamp, map_x, map_y, map_z, map_yaw
        )

        if obs_level.shape[0] >= 10 and self._should_update_map(map_x, map_y, map_yaw):
            map_2d_xy = struct_xy if struct_xy.shape[0] >= 10 else obs_level[:, :2]
            self._update_maps(map_2d_xy, obs_level[:, :2], obs_z_world, map_x, map_y, map_yaw)
            self._last_map_pose = (map_x, map_y, map_yaw)

    def _match_scan_to_map(
        self, pts_xy: np.ndarray, init_x: float, init_y: float, init_yaw: float
    ) -> tuple[float, float, float, bool]:
        """Two-stage correlative scan matcher against EDT likelihood field."""
        init_score = self._score_pose(
            pts_xy, init_x, init_y, init_yaw, init_x, init_y, init_yaw
        )
        best_x, best_y, best_yaw, _ = self._correlative_search(
            pts_xy,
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
            pts_xy,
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
        pts_xy: np.ndarray,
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
        rx = pts_xy[:, 0] * c - pts_xy[:, 1] * s
        ry = pts_xy[:, 0] * s + pts_xy[:, 1] * c
        gx = np.rint((wx + rx - self._origin_x) * inv_res).astype(np.int32)
        gy = np.rint((wy + ry - self._origin_y) * inv_res).astype(np.int32)
        mask = (gx >= 0) & (gx < self._width) & (gy >= 0) & (gy < self._height)
        if not np.any(mask):
            return -1e9
        avg_likelihood = float(np.sum(self._likelihood[gy[mask], gx[mask]])) / max(
            1, pts_xy.shape[0]
        )
        prior_pen = (
            2.0 * ((wx - prior_x) ** 2 + (wy - prior_y) ** 2)
            + 5.0 * (wrap_angle(yaw - prior_yaw) ** 2)
        )
        return avg_likelihood - prior_pen

    def _correlative_search(
        self,
        pts_xy: np.ndarray,
        cx: float,
        cy: float,
        cyaw: float,
        xy_offsets: np.ndarray,
        yaw_offsets: np.ndarray,
        prior_x: float,
        prior_y: float,
        prior_yaw: float,
    ) -> tuple[float, float, float, float]:
        bx = pts_xy[:, 0]
        by = pts_xy[:, 1]
        n_pts = max(1, pts_xy.shape[0])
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

    def _update_maps(
        self,
        map_2d_xy: np.ndarray,
        obs_xy: np.ndarray,
        obs_z_world: np.ndarray,
        map_x: float,
        map_y: float,
        map_yaw: float,
    ) -> None:
        c = math.cos(map_yaw)
        s = math.sin(map_yaw)

        wx_3d = map_x + obs_xy[:, 0] * c - obs_xy[:, 1] * s
        wy_3d = map_y + obs_xy[:, 0] * s + obs_xy[:, 1] * c

        # Update 3D voxel obstacle map
        if len(self._voxels) < self._max_voxels:
            inv_vox = 1.0 / self._voxel_res
            vx = np.rint(wx_3d * inv_vox).astype(np.int32)
            vy = np.rint(wy_3d * inv_vox).astype(np.int32)
            vz = np.rint(obs_z_world * inv_vox).astype(np.int32)
            for ix, iy, iz in zip(vx.tolist(), vy.tolist(), vz.tolist()):
                self._voxels.add((ix, iy, iz))

        # Update 2D projected occupancy grid using unique structural hit cells
        wx = map_x + map_2d_xy[:, 0] * c - map_2d_xy[:, 1] * s
        wy = map_y + map_2d_xy[:, 0] * s + map_2d_xy[:, 1] * c
        sx = map_x + float(self._lidar_offset[0]) * c - float(self._lidar_offset[1]) * s
        sy = map_y + float(self._lidar_offset[0]) * s + float(self._lidar_offset[1]) * c
        sgx, sgy = self._world_to_grid(sx, sy)
        if not self._in_bounds(sgx, sgy):
            return

        gx_all = np.floor((wx - self._origin_x) / self._res).astype(np.int32)
        gy_all = np.floor((wy - self._origin_y) / self._res).astype(np.int32)
        in_b = (
            (gx_all >= 0)
            & (gx_all < self._width)
            & (gy_all >= 0)
            & (gy_all < self._height)
        )
        unique_hits = set(zip(gx_all[in_b].tolist(), gy_all[in_b].tolist()))

        for gx, gy in unique_hits:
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
    def _compose_pose_2d(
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
        tx, ty, tz, tyaw = self._map_to_odom
        tf_msg.transform.translation.x = float(tx)
        tf_msg.transform.translation.y = float(ty)
        tf_msg.transform.translation.z = float(tz)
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
            or math.dist((x, y, z), self._last_path_pose) >= 0.3
        ):
            self._path.header.stamp = stamp
            self._path.poses.append(pose)
            if len(self._path.poses) > 1000:
                self._path.poses.pop(0)
            self._path_pub.publish(self._path)
            self._last_path_pose = (x, y, z)

    def _publish_maps(self) -> None:
        now = self.get_clock().now().to_msg()

        grid = OccupancyGrid()
        grid.header.stamp = now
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

        if self._voxels:
            vox_arr = np.array(list(self._voxels), dtype=np.float32) * self._voxel_res
            header = grid.header
            cloud_msg = pc2.create_cloud_xyz32(header, vox_arr.tolist())
            self._map3d_pub.publish(cloud_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LidarLocalizationNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
