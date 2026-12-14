#!/usr/bin/env python3
"""Infrared (thermal) camera target detector for standard_vtol.

Subscribes to:
  - /ir_camera/image (sensor_msgs/Image): downward-facing thermal camera feed

Publishes:
  - /ir/target_detected (std_msgs/Bool): True when a hot target is in view
  - /ir/target_locked (std_msgs/Bool): True when the target is centered in lock zone
  - /ir/target_offset (geometry_msgs/Point): normalized target error in base_link
    axes: x = forward (+front / -back), y = lateral (+left / -right),
    z = fraction of image area covered by hot pixels
  - /ir/debug_image (sensor_msgs/Image, rgb8): false-color thermal visualization
    with crosshair, lock zone, bounding box, and target centroid
"""

import math
from typing import Optional

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.ndimage import label as ndimage_label
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, UInt32


def build_ironbow_lut() -> np.ndarray:
    """Build a 256x3 uint8 RGB thermal colormap (dark blue -> purple -> red -> yellow -> white)."""
    x = np.linspace(0.0, 1.0, 256, dtype=np.float32)
    r = np.clip(np.interp(x, [0.0, 0.25, 0.55, 0.80, 1.0], [0, 75, 220, 255, 255]), 0, 255)
    g = np.clip(np.interp(x, [0.0, 0.35, 0.65, 0.90, 1.0], [0, 10, 80, 235, 255]), 0, 255)
    b = np.clip(np.interp(x, [0.0, 0.25, 0.50, 0.85, 1.0], [30, 140, 120, 20, 255]), 0, 255)
    return np.stack([r, g, b], axis=-1).astype(np.uint8)


def decode_thermal_image(msg: Image, min_thermal_span: float = 50.0) -> Optional[np.ndarray]:
    """Decode mono8 or mono16 ROS Image into a 2D uint8 intensity array (0..255)."""
    h, w = msg.height, msg.width
    if h == 0 or w == 0:
        return None

    enc = msg.encoding.lower()
    if enc in ("mono8", "8uc1"):
        row_bytes = msg.step
        raw = np.frombuffer(msg.data, dtype=np.uint8)
        if raw.size < h * row_bytes:
            return None
        return raw[: h * row_bytes].reshape(h, row_bytes)[:, :w]

    if enc in ("mono16", "16uc1"):
        dtype = np.dtype(">u2" if msg.is_bigendian else "<u2")
        row_elems = msg.step // 2
        raw = np.frombuffer(msg.data, dtype=dtype)
        if raw.size < h * row_elems:
            return None
        img16 = raw[: h * row_elems].reshape(h, row_elems)[:, :w].astype(np.float32)
        lo, hi = float(img16.min()), float(img16.max())
        # Reject flat ambient frames so thermal sensor noise is not stretched to 255.
        if (hi - lo) < min_thermal_span:
            return np.zeros((h, w), dtype=np.uint8)
        return np.clip((img16 - lo) / (hi - lo) * 255.0, 0.0, 255.0).astype(np.uint8)

    return None


def draw_rect(
    rgb: np.ndarray,
    x0: int,
    y0: int,
    x1: int,
    y1: int,
    color: tuple[int, int, int],
    thickness: int = 2,
) -> None:
    """Draw an axis-aligned rectangle border in-place on an (H, W, 3) uint8 image."""
    h, w = rgb.shape[:2]
    x0 = max(0, min(w - 1, x0))
    x1 = max(0, min(w - 1, x1))
    y0 = max(0, min(h - 1, y0))
    y1 = max(0, min(h - 1, y1))
    t = max(1, thickness)

    rgb[y0 : min(h, y0 + t), x0 : x1 + 1] = color
    rgb[max(0, y1 - t + 1) : y1 + 1, x0 : x1 + 1] = color
    rgb[y0 : y1 + 1, x0 : min(w, x0 + t)] = color
    rgb[y0 : y1 + 1, max(0, x1 - t + 1) : x1 + 1] = color


def draw_crosshair(
    rgb: np.ndarray,
    cx: int,
    cy: int,
    size: int,
    color: tuple[int, int, int],
) -> None:
    """Draw a plus-shaped crosshair in-place."""
    h, w = rgb.shape[:2]
    x0, x1 = max(0, cx - size), min(w - 1, cx + size)
    y0, y1 = max(0, cy - size), min(h - 1, cy + size)
    if 0 <= cy < h:
        rgb[cy, x0 : x1 + 1] = color
    if 0 <= cx < w:
        rgb[y0 : y1 + 1, cx] = color


class IrTargetDetector(Node):
    """Detects hot thermal targets from the downward-facing IR camera."""

    def __init__(self) -> None:
        super().__init__("ir_target_detector")

        self.declare_parameter("intensity_threshold", 180)
        self.declare_parameter("min_target_pixels", 6)
        self.declare_parameter("min_thermal_span", 50.0)
        self.declare_parameter("lock_tolerance", 0.13)
        self.declare_parameter("lock_release_tolerance", 0.22)
        self.declare_parameter("publish_debug_image", True)

        self._lut = build_ironbow_lut()
        self._last_state: str = "SEARCHING"
        self._lock_active = False

        self._sub_image = self.create_subscription(
            Image,
            "/ir_camera/image",
            self._image_callback,
            qos_profile_sensor_data,
        )

        self._pub_detected = self.create_publisher(Bool, "/ir/target_detected", 10)
        self._pub_locked = self.create_publisher(Bool, "/ir/target_locked", 10)
        self._pub_offset = self.create_publisher(Point, "/ir/target_offset", 10)
        self._pub_count = self.create_publisher(UInt32, "/ir/target_count", 10)
        self._pub_debug = self.create_publisher(Image, "/ir/debug_image", 10)

        self.get_logger().info(
            "IR target detector ready (sub: /ir_camera/image -> "
            "pub: /ir/target_detected, /ir/target_locked, /ir/target_offset, /ir/debug_image)"
        )

    def _image_callback(self, msg: Image) -> None:
        min_span = float(self.get_parameter("min_thermal_span").value)
        gray = decode_thermal_image(msg, min_thermal_span=min_span)
        if gray is None:
            self.get_logger().warn(
                f"Unsupported or malformed thermal image encoding: '{msg.encoding}'",
                throttle_duration_sec=5.0,
            )
            return

        threshold = int(self.get_parameter("intensity_threshold").value)
        min_pixels = int(self.get_parameter("min_target_pixels").value)
        lock_tol = float(self.get_parameter("lock_tolerance").value)
        lock_release_tol = float(self.get_parameter("lock_release_tolerance").value)
        publish_debug = bool(self.get_parameter("publish_debug_image").value)

        h, w = gray.shape
        cx_img = 0.5 * (w - 1)
        cy_img = 0.5 * (h - 1)

        hot_mask = gray >= threshold
        labeled, num_features = ndimage_label(hot_mask)

        # Segment individual thermal blobs so multiple tanks do not average
        # into a false centroid in the empty space between them.
        clusters = []
        for comp_id in range(1, num_features + 1):
            ys, xs = np.nonzero(labeled == comp_id)
            px_count = int(xs.size)
            if px_count < min_pixels:
                continue
            weights = gray[ys, xs].astype(np.float64)
            w_sum = float(weights.sum())
            u_c = float(np.dot(xs, weights) / w_sum)
            v_c = float(np.dot(ys, weights) / w_sum)

            # Downward camera (pitch +90 deg):
            #   image top (-v)  = drone forward (+x in base_link)
            #   image left (-u) = drone left    (+y in base_link)
            err_forward = float(max(-1.0, min(1.0, (cy_img - v_c) / max(1.0, 0.5 * h))))
            err_left = float(max(-1.0, min(1.0, (cx_img - u_c) / max(1.0, 0.5 * w))))
            radial_err = math.hypot(err_forward, err_left)
            clusters.append(
                {
                    "pixels": px_count,
                    "err_x": err_forward,
                    "err_y": err_left,
                    "radial": radial_err,
                    "area_ratio": float(px_count) / float(h * w),
                    "bbox": (int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max())),
                    "centroid": (int(round(u_c)), int(round(v_c))),
                }
            )

        target_count = len(clusters)
        detected = target_count > 0
        self._pub_count.publish(UInt32(data=target_count))

        locked = False
        hot_count = 0
        offset_msg = Point(x=0.0, y=0.0, z=0.0)
        bbox: Optional[tuple[int, int, int, int]] = None
        centroid_px: Optional[tuple[int, int]] = None

        if detected:
            # Prioritize the thermal target closest to the optical center.
            best = min(clusters, key=lambda c: c["radial"])
            hot_count = best["pixels"]
            offset_msg.x = best["err_x"]
            offset_msg.y = best["err_y"]
            offset_msg.z = best["area_ratio"]

            locked = best["radial"] <= lock_tol or (
                self._lock_active and best["radial"] <= lock_release_tol
            )
            bbox = best["bbox"]
            centroid_px = best["centroid"]

        self._lock_active = locked

        self._pub_detected.publish(Bool(data=detected))
        self._pub_locked.publish(Bool(data=locked))
        self._pub_offset.publish(offset_msg)

        state = "LOCKED" if locked else ("DETECTED" if detected else "SEARCHING")
        if state != self._last_state:
            self._last_state = state
            self.get_logger().info(
                f"IR {state}: detected targets={target_count}, "
                f"hot pixels={hot_count}, offset=({offset_msg.x:.2f}, {offset_msg.y:.2f})"
            )
            if state == "LOCKED":
                self.get_logger().info(
                    f"Target LOCKED (offset x={offset_msg.x:+.2f}, y={offset_msg.y:+.2f}, "
                    f"pixels={hot_count})"
                )
            elif state == "DETECTED":
                self.get_logger().info(
                    f"Target DETECTED (offset x={offset_msg.x:+.2f}, y={offset_msg.y:+.2f}, "
                    f"pixels={hot_count})"
                )
            else:
                self.get_logger().info("Target LOST — searching...")

        if publish_debug and self._pub_debug.get_subscription_count() > 0:
            self._publish_debug(msg, gray, lock_tol, detected, locked, bbox, centroid_px)

    def _publish_debug(
        self,
        src_msg: Image,
        gray: np.ndarray,
        lock_tol: float,
        detected: bool,
        locked: bool,
        bbox: Optional[tuple[int, int, int, int]],
        centroid_px: Optional[tuple[int, int]],
    ) -> None:
        h, w = gray.shape
        # Stretch contrast around ambient..hot range so heatmap is vivid in RViz2
        stretched = np.clip((gray.astype(np.float32) - 120.0) * (255.0 / 110.0), 0.0, 255.0).astype(
            np.uint8
        )
        rgb = self._lut[stretched].copy()

        cx = w // 2
        cy = h // 2
        rx = max(4, int(round(lock_tol * 0.5 * w)))
        ry = max(4, int(round(lock_tol * 0.5 * h)))

        # Center lock-zone reticle: green if locked, yellow if detected, white if idle
        if locked:
            reticle_color = (0, 255, 80)
        elif detected:
            reticle_color = (255, 220, 0)
        else:
            reticle_color = (220, 220, 220)

        draw_rect(rgb, cx - rx, cy - ry, cx + rx, cy + ry, reticle_color, thickness=1)
        draw_crosshair(rgb, cx, cy, size=8, color=reticle_color)

        if bbox is not None and centroid_px is not None:
            box_color = (0, 255, 80) if locked else (255, 50, 50)
            draw_rect(rgb, bbox[0], bbox[1], bbox[2], bbox[3], box_color, thickness=2)
            draw_crosshair(rgb, centroid_px[0], centroid_px[1], size=6, color=(255, 255, 255))

        debug_msg = Image()
        debug_msg.header = src_msg.header
        debug_msg.height = h
        debug_msg.width = w
        debug_msg.encoding = "rgb8"
        debug_msg.is_bigendian = 0
        debug_msg.step = w * 3
        debug_msg.data = rgb.tobytes()
        self._pub_debug.publish(debug_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = IrTargetDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
