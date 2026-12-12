"""Repeatable flat-world braking, lateral disturbance and landing trial."""

import argparse
from collections import deque
from contextlib import contextmanager, ExitStack
import csv
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.entity_wrench_pb2 import EntityWrench
from gz.transport13 import Node as Gazebo
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import String
from std_srvs.srv import Trigger


TOPICS = {"gps": "/gps/fix", "imu": "/imu", "odom": "/odom", "delay": "/imu"}
TYPES = {"/gps/fix": NavSatFix, "/imu": Imu, "/odom": Odometry}


def interrupted(loss):
    if not loss:
        return []
    return list(TYPES) if loss == "all" else [TOPICS[loss]]


def relay(node, topic, cls, blocked, delay):
    """Interrupt only test subscriptions, leaving ground truth intact for scoring."""
    output = node.create_publisher(cls, "/test" + topic, qos_profile_sensor_data)
    queue = deque(maxlen=100)

    def send(msg):
        if topic not in blocked:
            output.publish(msg)
        elif delay:
            stamp = msg.header.stamp
            now = stamp.sec + stamp.nanosec * 1e-9
            queue.append((now, msg))
            while len(queue) > 1 and now - queue[1][0] >= 0.08:
                queue.popleft()
            if now - queue[0][0] >= 0.08:
                output.publish(queue[0][1])

    node.create_subscription(cls, topic, send,
                             QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))


def measure(node, out, processes, loss):
    data = {"mode": "", "diag": ""}
    blocked = set()
    for topic in interrupted(loss):
        relay(node, topic, TYPES[topic], blocked, loss == "delay")
    node.create_subscription(Odometry, "/odom", lambda m: data.update(odom=m), qos_profile_sensor_data)
    node.create_subscription(String, "/controller/status", lambda m: data.update(mode=m.data), 1)
    node.create_subscription(String, "/controller/diagnostics", lambda m: data.update(diag=m.data), 1)
    cmd = node.create_publisher(Twist, "/cmd_vel", 1)
    takeoff = node.create_client(Trigger, "/controller/takeoff")
    land = node.create_client(Trigger, "/controller/land")
    gz = Gazebo()
    base = "/world/control_test/wrench/"
    push = gz.advertise(base + "persistent", EntityWrench)
    clear = gz.advertise(base + "clear", Entity)
    body = Entity(name="standard_vtol", type=Entity.MODEL)
    force = EntityWrench(entity=body)
    force.wrench.force.y = 3.5

    rows = csv.writer(out)
    rows.writerow("t,x,y,z,vx,vy,vz,wz,cmd_x,cmd_y,cmd_wz,force_y,mode,diagnostics".split(","))
    ready = start = request = None
    previous = sent = -math.inf
    stage = 0
    stopped = None
    lowest_vz = 0.0
    deadline = time.monotonic() + 90
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.25)
        if (any(p.poll() is not None for p in processes) or time.monotonic() > deadline
                or (data["mode"] == "FAULT" and loss != "all")):
            raise RuntimeError(f"Trial interrupted at {previous} s: {data['mode']} {data['diag']}")
        if "odom" not in data or not data["mode"]:
            continue
        msg = data["odom"]
        stamp = msg.header.stamp
        now = stamp.sec + stamp.nanosec * 1e-9
        if loss == "all" and data["mode"] == "FAULT" and "pause accepted" in data["diag"]:
            if stage != 1:
                raise RuntimeError("Unexpected fault before the interruption")
            if stopped is None:
                stopped = (time.monotonic(), now)
            if now - stopped[1] > 0.1 or msg.pose.pose.position.z < 1.5:
                raise RuntimeError("Simulation continued after FAULT")
            if time.monotonic() - stopped[0] > 1:
                print(f"FAULT at {now-start:.2f} s, verified paused odometry for 1 s. {data['diag']}")
                return
        if now <= previous:
            continue
        previous = now
        if start is None:
            if not (takeoff.service_is_ready() and land.service_is_ready()
                    and data["mode"] == "DISARMED" and data["diag"] == "OK"):
                ready = None
                continue
            if ready is None:
                ready = now
            if now - ready < 1.0:
                continue
            start = now
            ground = msg.pose.pose.position.z
            request = takeoff.call_async(Trigger.Request())
        deadline = time.monotonic() + 25
        if request is not None and request.done():
            if not request.result().success:
                raise RuntimeError(request.result().message)
            request = None
        t = now - start
        if t - sent >= 0.049:
            command = Twist()
            if not loss and 7 <= t < 10:
                command.linear.x = 0.8
            if not loss and 14 <= t < 17:
                command.linear.y = 0.6
            if not loss and 21 <= t < 24:
                command.angular.z = 0.5
            cmd.publish(command)
            sent = t
        if loss:
            if math.hypot(msg.pose.pose.position.x, msg.pose.pose.position.y) > 0.3:
                raise RuntimeError("Horizontal drift exceeds 30 cm during hover or recovery")
            if t >= 7 and stage == 0:
                if data["mode"] != "HOVER":
                    raise RuntimeError("Vehicle not hovering at interruption")
                blocked.update(interrupted(loss))
                stage = 1
            if loss == "delay" and stage == 1 and "Delayed IMU" in data["diag"]:
                print(f"Temporary rate backup at {t:.2f} s")
                stage = 2
            if (loss not in ("all", "delay") and stage == 1 and data["mode"] == "LANDING"
                    and "Landing using" in data["diag"]):
                print(f"Automatic landing at {t:.2f} s. {data['diag']}")
                stage = 2
            if t > 8.5 and loss != "all":
                blocked.clear()  # Recovery must not cancel a committed landing.
            if loss == "delay" and stage == 2:
                if data["mode"] != "HOVER":
                    raise RuntimeError("Short delay should not trigger landing")
                if t >= 10:
                    if data["diag"] != "OK":
                        raise RuntimeError("IMU did not recover")
                    request = land.call_async(Trigger.Request())
                    stage = 3
            if (stage == 1 and t > 8) or t > 18:
                raise RuntimeError(f"Unexpected loss response: {data['mode']} {data['diag']}")
        elif stage == 0 and t >= 28:
            if not push.has_connections() or not clear.has_connections() or not push.publish(force):
                raise RuntimeError("Gazebo ApplyLinkWrench unavailable")
            stage = 1
        elif stage == 1 and t >= 29:
            if not clear.publish(body):
                raise RuntimeError("Cannot clear disturbance")
            stage = 2
        elif stage == 2 and t >= 39:
            request = land.call_async(Trigger.Request())
            stage = 3

        p = msg.pose.pose.position
        v, w = msg.twist.twist.linear, msg.twist.twist.angular
        rows.writerow((t, p.x, p.y, p.z, v.x, v.y, v.z, w.z, command.linear.x, command.linear.y,
                       command.angular.z, 3.5 if stage == 1 and not loss else 0, data["mode"], data["diag"]))
        lowest_vz = min(lowest_vz, v.z)
        if int(t) % 4 == 0 and t % 1 < 0.019:
            print(f"{t:5.2f} s  {data['mode']}  xyz = {p.x:.3f}, {p.y:.3f}, {p.z:.3f}", flush=True)
            out.flush()
        if t > 55 or p.z > 5 or math.hypot(p.x, p.y) > 12:
            raise RuntimeError("Outside the benchmark envelope")
        if (stage == 3 or (loss and stage == 2)) and data["mode"] == "DISARMED" and request is None:
            if abs(p.z-ground) > 0.05 or (loss and lowest_vz < -0.6):
                raise RuntimeError(f"Hard or premature touchdown: z={p.z}, min vz={lowest_vz}")
            print(f"Touchdown at {t:.2f} s, z = {p.z:.3f} m")
            return


@contextmanager
def running(command, log):
    sim = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        yield sim
    finally:
        if sim.poll() is None:
            os.killpg(sim.pid, signal.SIGINT)
            try:
                sim.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(sim.pid, signal.SIGTERM)
                sim.wait(timeout=10)


def commands(world, args):
    common = ["direct_motors:=true", "headless:=true", f"world:={world}"]
    if not args.loss:
        return [["ros2", "launch", "robonika_bringup", "sim.launch.py", *common,
                 "use_rviz:=false", "enable_avoidance:=false", "enable_localization:=false",
                 "enable_ir:=false",
                 "enable_gps_imu:=" + str(args.fused).lower(),
                 "use_fused_odom:=" + str(args.fused).lower()]]
    params = Path(get_package_share_directory("robonika_control")) / "config/controller.yaml"
    options = ["--ros-args", "-p", "use_sim_time:=true"]
    for topic in interrupted(args.loss):
        options.extend(["-r", f"{topic}:=/test{topic}"])
    return [
        ["ros2", "launch", "robonika_gazebo", "gazebo.launch.py", *common],
        ["ros2", "run", "robonika_bringup", "gps_imu_fusion.py", *options],
        ["ros2", "run", "robonika_control", "flight_controller", *options,
         "--params-file", str(params), "-p", f"world_file:={world}",
         "-p", "use_fused_odom:=" + str(args.loss == "gps").lower()],
    ]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--fused", action="store_true", help="Use GPS+IMU feedback")
    group.add_argument("--loss", choices=[*TOPICS, "all"], help="Cut sensors or delay IMU in hover")
    args = parser.parse_args()
    if args.output.suffix.lower() != ".csv":
        parser.error("Output must be a CSV file")
    world = Path(get_package_share_directory("robonika_gazebo")) / "worlds/control_test.sdf"
    os.environ["GZ_PARTITION"] = f"control_test_{os.getpid()}"
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    os.environ.setdefault("ROS_DOMAIN_ID", str(20 + os.getpid() % 75))
    with args.output.open("w", newline="", encoding="utf-8") as out, \
            args.output.with_suffix(".log").open("w") as log:
        rclpy.init(args=[])
        node = rclpy.create_node("control_stress_test")
        try:
            with ExitStack() as stack:
                processes = [stack.enter_context(running(cmd, log)) for cmd in commands(world, args)]
                measure(node, out, processes, args.loss)
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
