"""Repeatable Gazebo-only comparison. Run with both navigation nodes off."""

import argparse
import csv
import math
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, String


def run(node, path, duration):
    velocity = node.create_publisher(Twist, "/cmd_vel", 1)
    enable = node.create_publisher(Bool, "/drone_enable", 1)
    latest = {}
    node.create_subscription(Odometry, "/odom", lambda m: latest.update(odom=m),
                             qos_profile_sensor_data)
    node.create_subscription(String, "/controller/status", lambda m: latest.update(mode=m.data), 1)
    origin = None
    sent = -1.0
    last_stamp = -1.0
    previous_mode = None
    next_print = 0.0
    deadline = time.monotonic() + 40.0
    with path.open("w", newline="", encoding="utf-8") as out:
        rows = csv.writer(out)
        rows.writerow("t,x,y,z,roll,pitch,yaw,vx,vy,vz,wz,cmd_x,cmd_y,cmd_z,cmd_wz,mode".split(","))
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
            if time.monotonic() >= deadline:
                raise TimeoutError("No advancing odometry. Check simulator and ROS domain.")
            if "odom" not in latest or not velocity.get_subscription_count():
                continue
            msg = latest["odom"]
            stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
            if stamp <= last_stamp:
                continue
            last_stamp = stamp
            deadline = time.monotonic() + 10.0
            if origin is None:
                p = msg.pose.pose.position
                if math.hypot(p.x, p.y) > 0.1 or p.z > 0.5:
                    raise RuntimeError("Start a fresh flat-world session before running this test")
                origin = stamp
            t = stamp - origin
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            v, w = msg.twist.twist.linear, msg.twist.twist.angular
            roll = math.atan2(2*(q.w*q.x + q.y*q.z), 1 - 2*(q.x*q.x + q.y*q.y))
            pitch = math.asin(max(-1.0, min(1.0, 2*(q.w*q.y - q.z*q.x))))
            yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
            step = t - (7.0 + duration)
            if t - sent >= 0.049:
                cmd = Twist()
                if 1 <= t < 7:
                    cmd.linear.z = max(-0.8, min(0.8, 1.5*(1.6-p.z)))
                if 0 <= step < 3:
                    cmd.linear.x = 0.8
                if 6 <= step < 9:
                    cmd.linear.y = 0.6
                if 12 <= step < 15:
                    cmd.angular.z = 0.5
                enable.publish(Bool(data=True))
                velocity.publish(cmd)
                sent = t
            mode = latest.get("mode", "gazebo")
            rows.writerow((t, p.x, p.y, p.z, roll, pitch, yaw, v.x, v.y, v.z, w.z,
                           cmd.linear.x, cmd.linear.y, cmd.linear.z, cmd.angular.z, mode))
            if mode != previous_mode or t >= next_print:
                print(f"{t:5.2f} {mode:12} x={p.x:.2f} y={p.y:.2f} z={p.z:.2f} "
                      f"rpy={roll:.3f},{pitch:.3f},{yaw:.3f} vx={v.x:.2f}", flush=True)
                previous_mode = mode
                next_print = 5 * (1 + math.floor(t / 5))
            if mode == "FAULT" or abs(roll) > 1 or abs(pitch) > 1 or p.z > 6:
                raise RuntimeError("Simulation out of test envelope")
            if step >= 19:
                velocity.publish(Twist())
                return


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--hover", type=float, default=60.0, help="hold time in simulation seconds")
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node("robonika_flight_test")
    try:
        run(node, args.output, args.hover)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
