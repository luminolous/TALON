"""Smoke test an autonomous flight in the original surveillance world."""

import argparse
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", choices=["lidar", "gps"])
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node("control_navigation_check")
    latest = {"mode": "", "cmd": Twist()}
    node.create_subscription(String, "/controller/status", lambda m: latest.update(mode=m.data), 1)
    node.create_subscription(Twist, "/cmd_vel", lambda m: latest.update(cmd=m), 1)
    node.create_subscription(Odometry, "/odom", lambda m: latest.update(odom=m), qos_profile_sensor_data)
    if args.source == "lidar":
        node.create_subscription(PointCloud2, "/scan/points",
                                 lambda m: latest.update(sensor=m.width > 0), qos_profile_sensor_data)
    else:
        node.create_subscription(Odometry, "/gps_imu/odom",
                                 lambda m: latest.update(sensor=True), qos_profile_sensor_data)
    deadline = time.monotonic() + 180
    start = last_print = None
    moved = False
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            if latest["mode"] == "FAULT":
                raise RuntimeError("Controller fault")
            if "odom" not in latest:
                continue
            msg = latest["odom"]
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if start is None:
                start = t
            p = msg.pose.pose.position
            cmd = latest["cmd"].linear
            if last_print is None or t - last_print > 1:
                print(f"{t-start:4.1f}s  {latest['mode']:12}  "
                      f"xyz=({p.x:.2f}, {p.y:.2f}, {p.z:.2f})  "
                      f"cmd=({cmd.x:.2f}, {cmd.y:.2f}, {cmd.z:.2f})", flush=True)
                last_print = t
            if (latest.get("sensor") and latest["mode"] == "AUTONOMOUS"
                    and math.hypot(cmd.x, cmd.y) > 0.2):
                moved = True
            if moved and p.z > 1.0 and math.hypot(p.x, p.y) > 2.0:
                print(f"{args.source} takeoff and tracking OK", flush=True)
                return
            if t - start > 25:
                break
        raise TimeoutError(f"No confirmed {args.source} navigation")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
