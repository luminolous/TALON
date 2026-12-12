"""Exercise the manual Trigger services and verify repeated landings in Gazebo."""

import argparse
import math
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from std_srvs.srv import Trigger


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cycles", type=int, default=5)
    parser.add_argument("--height", type=float, default=1.6)
    args = parser.parse_args()
    if args.cycles < 1:
        parser.error("--cycles must be positive")
    rclpy.init(args=[])
    node = rclpy.create_node("check_control_cycles")
    state = {"mode": None, "p": None, "t": 0.0}
    takeoff = node.create_client(Trigger, "/controller/takeoff")
    land = node.create_client(Trigger, "/controller/land")

    def odom(msg):
        state["p"] = msg.pose.pose.position
        state["t"] = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec

    def wait_until(check, description, seconds=15.0):
        start = state["t"]
        deadline = time.monotonic() + 90.0
        while not check():
            rclpy.spin_once(node, timeout_sec=0.2)
            if state["mode"] == "FAULT":
                raise RuntimeError("Flight controller fault")
            if time.monotonic() > deadline or state["t"] - start > seconds:
                raise TimeoutError(f"Timeout during {description}, mode={state['mode']}")

    def request(client):
        future = client.call_async(Trigger.Request())
        wait_until(future.done, client.srv_name)
        if not future.result().success:
            raise RuntimeError(future.result().message)

    node.create_subscription(Odometry, "/odom", odom, qos_profile_sensor_data)
    node.create_subscription(String, "/controller/status", lambda m: state.update(mode=m.data), 1)
    try:
        wait_until(lambda: state["mode"] == "DISARMED" and state["p"] is not None
                   and land.service_is_ready() and takeoff.service_is_ready(), "startup", math.inf)
        for i in range(args.cycles):
            start = state["t"]
            wait_until(lambda: state["t"] - start >= 1.0, "ground settling")
            ground = state["p"]
            request(takeoff)
            wait_until(lambda: state["mode"] == "HOVER", "takeoff")
            hover = state["t"]
            wait_until(lambda: state["t"] - hover >= 2, "hover")
            p = state["p"]
            rise = p.z - ground.z
            drift = math.hypot(p.x - ground.x, p.y - ground.y)
            request(land)
            wait_until(lambda: state["mode"] == "DISARMED", "landing")
            dz = abs(state["p"].z - ground.z)
            print(f"Cycle {i+1}  rise={rise:.3f}m  drift={drift:.3f}m  "
                  f"landing error={dz:.3f}m  duration={state['t'] - start:.2f}s", flush=True)
            if not (abs(rise - args.height) <= 0.1 and drift <= 0.3 and dz < 0.05):
                raise RuntimeError("Flight cycle outside tolerance")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
