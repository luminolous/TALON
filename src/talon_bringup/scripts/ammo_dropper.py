#!/usr/bin/env python3
"""Open the simulated payload hatch after an IR lock is held in hover."""

import math
import subprocess

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float64, String, UInt32
from ros_gz_interfaces.msg import Contacts


class AmmoDropper(Node):
    def __init__(self):
        super().__init__("ammo_dropper")
        self.declare_parameter("ammo_capacity", 4)
        self.declare_parameter("rearm_cooldown", 3.0)
        self.declare_parameter("lock_dwell", 1.2)
        self.declare_parameter("lock_loss_grace", 0.4)
        self.declare_parameter("hatch_open_time", 0.8)
        self.declare_parameter("hatch_angle", 0.9)
        self.declare_parameter("payload_clear_time", 1.2)
        self.declare_parameter("impact_timeout", 30.0)
        self.declare_parameter("hover_speed", 0.28)
        self.declare_parameter("hover_yaw_rate", 0.20)

        self.ammo_remaining = int(self.get_parameter("ammo_capacity").value)
        self.drop_seq = 0
        self.active_payload_name = ""
        self.hit_count = 0
        self.rearm_after = None

        self.locked = False
        self.detected = False
        self.controller_status = "DISARMED"
        self.odom = None
        self.navigation_command = None
        self.lock_since = None
        self.lock_lost_since = None
        self.open_since = None
        self.release_since = None
        self.spawn_confirmed_at = None
        self.payload_process = None
        self.payload_spawned = False
        self.payload_spawn_failed = False
        self.dropped = False
        self.impact_result = "WAITING_FOR_RELEASE"
        self.impact_deadline = None

        self.servo_pub = self.create_publisher(Float64, "/servo_3", 10)
        self.status_pub = self.create_publisher(String, "/mission/drop_status", 10)
        self.dropped_pub = self.create_publisher(Bool, "/mission/ammunition_dropped", 10)
        self.impact_pub = self.create_publisher(String, "/mission/impact_status", 10)
        self.ammo_pub = self.create_publisher(UInt32, "/mission/ammo_remaining", 10)
        self.hit_pub = self.create_publisher(UInt32, "/mission/hit_count", 10)
        self.create_subscription(Bool, "/ir/target_detected", self._detected, 10)
        self.create_subscription(Bool, "/ir/target_locked", self._locked, 10)
        self.create_subscription(String, "/controller/status", self._controller_status, 10)
        self.create_subscription(Odometry, "/odom", self._odometry, 10)
        self.create_subscription(Twist, "/gps/cmd_vel", self._navigation_command, 10)
        self.create_subscription(Contacts, "/ammo/contact", self._contacts, 10)
        self.declare_parameter("world_name", "gray_house")
        self.payload_model = (
            get_package_share_directory("talon_gazebo")
            + "/models/ammo_payload/model.sdf"
        )
        self.create_timer(0.1, self._tick)
        self.get_logger().info("Payload release armed: requires IR lock and stable HOVER.")

    def _detected(self, msg):
        self.detected = msg.data

    def _locked(self, msg):
        self.locked = msg.data

    def _controller_status(self, msg):
        self.controller_status = msg.data

    def _odometry(self, msg):
        self.odom = msg

    def _navigation_command(self, msg):
        self.navigation_command = msg

    def _contacts(self, msg):
        if self.release_since is None or self.impact_result != "WAITING_FOR_RELEASE":
            return
        names = [
            contact.collision1.name + " " + contact.collision2.name
            for contact in msg.contacts
        ]
        # Ignore contacts from standard_vtol and from previously dropped rounds
        # still resting on the ground or earlier targets.
        names = [
            name
            for name in names
            if "standard_vtol" not in name
            and (not self.active_payload_name or self.active_payload_name in name)
        ]
        if not names:
            return
        if any("leopard2" in name for name in names):
            self.impact_result = "HIT"
            self.hit_count += 1
            self.hit_pub.publish(UInt32(data=self.hit_count))
            self.get_logger().info(
                f"Impact confirmation: HIT Leopard2 target (total hits={self.hit_count})."
            )
        else:
            self.impact_result = "MISS"
            self.get_logger().info(
                f"Impact confirmation: MISS (payload contacted {names[0]})."
            )
        self.impact_pub.publish(String(data=self.impact_result))
        if self.ammo_remaining > 0:
            cooldown = float(self.get_parameter("rearm_cooldown").value)
            self.rearm_after = self.get_clock().now() + Duration(seconds=cooldown)

    def _publish_status(self, value):
        self.status_pub.publish(String(data=value))

    def _spawn_payload(self):
        pose = self.odom.pose.pose
        q = pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        qz = math.sin(0.5 * yaw)
        qw = math.cos(0.5 * yaw)
        world_name = str(self.get_parameter("world_name").value)
        self.drop_seq += 1
        entity_name = f"ammo_payload_{self.drop_seq}"
        self.active_payload_name = entity_name
        req = (
            f'sdf_filename: "{self.payload_model}" '
            f'name: "{entity_name}" '
            f'allow_renaming: true '
            f'pose: {{ '
            f'position: {{ x: {pose.position.x:.4f} y: {pose.position.y:.4f} z: {pose.position.z - 0.28:.4f} }} '
            f'orientation: {{ x: 0.0 y: 0.0 z: {qz:.6f} w: {qw:.6f} }} '
            f'}}'
        )
        # Call Gazebo's create service directly to avoid ros2cli/ros_gz_sim startup latency.
        args = [
            "gz", "service",
            "-s", f"/world/{world_name}/create",
            "--reqtype", "gz.msgs.EntityFactory",
            "--reptype", "gz.msgs.Boolean",
            "--timeout", "3000",
            "--req", req,
        ]
        self.payload_process = subprocess.Popen(
            args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True
        )
        self.release_since = self.get_clock().now()
        self.get_logger().info(
            f"Spawning released payload in world '{world_name}' below VTOL at "
            f"({pose.position.x:.2f}, {pose.position.y:.2f}, {pose.position.z - 0.20:.2f})."
        )

    def _rearm_for_next_target(self):
        """Reset single-drop state for the next round in the magazine."""
        self.lock_since = None
        self.lock_lost_since = None
        self.open_since = None
        self.release_since = None
        self.spawn_confirmed_at = None
        self.active_payload_name = ""
        self.payload_process = None
        self.payload_spawned = False
        self.payload_spawn_failed = False
        self.dropped = False
        self.impact_result = "WAITING_FOR_RELEASE"
        self.impact_deadline = None
        self.rearm_after = None
        self.dropped_pub.publish(Bool(data=False))
        self.get_logger().info(
            f"Dropper re-armed for next target ({self.ammo_remaining} round(s) remaining)."
        )

    def _tick(self):
        now = self.get_clock().now()
        closed = Float64(data=0.0)
        self.ammo_pub.publish(UInt32(data=max(0, self.ammo_remaining)))
        self.hit_pub.publish(UInt32(data=self.hit_count))

        if self.payload_spawn_failed:
            self.servo_pub.publish(closed)
            self._publish_status("SPAWN_FAILED")
            return

        if self.dropped:
            self.servo_pub.publish(closed)
            self.dropped_pub.publish(Bool(data=True))
            self._publish_status("DROPPED" if self.ammo_remaining > 0 else "WINCHESTER")
            if self.impact_result == "WAITING_FOR_RELEASE":
                timeout = float(self.get_parameter("impact_timeout").value)
                if self.impact_deadline is None:
                    self.impact_deadline = now + Duration(seconds=timeout)
                    self.impact_pub.publish(String(data="WAITING_FOR_IMPACT"))
                elif now >= self.impact_deadline:
                    self.impact_result = "MISS"
                    self.impact_pub.publish(String(data="MISS"))
                    self.get_logger().info(
                        f"Impact confirmation: MISS (no target contact within {timeout:.0f} seconds)."
                    )
                    if self.ammo_remaining > 0:
                        cooldown = float(self.get_parameter("rearm_cooldown").value)
                        self.rearm_after = now + Duration(seconds=cooldown)
            elif self.rearm_after is not None and now >= self.rearm_after:
                self._rearm_for_next_target()
            return

        # Only enforce hover/lock gating before committing to opening the hatch;
        # once opening starts, complete the release so the door never slams shut mid-drop.
        if self.open_since is None:
            speed_limit = float(self.get_parameter("hover_speed").value)
            yaw_limit = float(self.get_parameter("hover_yaw_rate").value)
            state_still = (
                self.odom is not None
                and self.navigation_command is not None
                and abs(self.odom.twist.twist.linear.x) < speed_limit
                and abs(self.odom.twist.twist.linear.y) < speed_limit
                and abs(self.odom.twist.twist.linear.z) < speed_limit
                and abs(self.odom.twist.twist.angular.z) < yaw_limit
                and abs(self.navigation_command.linear.x) < 0.05
                and abs(self.navigation_command.linear.y) < 0.05
                and abs(self.navigation_command.linear.z) < 0.05
                and abs(self.navigation_command.angular.z) < 0.05
            )
            stable_hover = self.controller_status in ("HOVER", "AUTONOMOUS") and state_still
            valid_lock = self.detected and self.locked
            if not (stable_hover and valid_lock):
                # Tolerate brief sensor/hover jitter before resetting the dwell timer.
                grace = float(self.get_parameter("lock_loss_grace").value)
                if self.lock_since is not None:
                    if self.lock_lost_since is None:
                        self.lock_lost_since = now
                    lost_for = (now - self.lock_lost_since).nanoseconds / 1e9
                    if lost_for >= grace:
                        self.lock_since = None
                        self.lock_lost_since = None
                self.servo_pub.publish(closed)
                self._publish_status("WAITING_FOR_HOVER_AND_TARGET_LOCK")
                return

            self.lock_lost_since = None
            if self.lock_since is None:
                self.lock_since = now
            dwell = (now - self.lock_since).nanoseconds / 1e9
            lock_dwell = float(self.get_parameter("lock_dwell").value)
            if dwell < lock_dwell:
                self.servo_pub.publish(closed)
                self._publish_status("TARGET_LOCKED_WAITING_FOR_HOVER_DWELL")
                return

            self.open_since = now
            self.get_logger().info("Target locked in stable hover; opening payload hatch.")

        open_time = (now - self.open_since).nanoseconds / 1e9
        hatch_time = float(self.get_parameter("hatch_open_time").value)
        if open_time < hatch_time:
            angle = float(self.get_parameter("hatch_angle").value)
            self.servo_pub.publish(Float64(data=angle))
            self._publish_status("HATCH_OPENING")
            return

        angle = float(self.get_parameter("hatch_angle").value)
        if self.release_since is None:
            self._spawn_payload()
            self.servo_pub.publish(Float64(data=angle))
            self._publish_status("SPAWNING_PAYLOAD")
            return

        if not self.payload_spawned:
            if self.payload_process is None or self.payload_process.poll() is None:
                self.servo_pub.publish(Float64(data=angle))
                self._publish_status("SPAWNING_PAYLOAD")
                return
            output, _ = self.payload_process.communicate()
            if self.payload_process.returncode != 0:
                self.payload_spawn_failed = True
                self.impact_result = "MISS"
                self.impact_pub.publish(String(data="MISS"))
                self.get_logger().error(
                    f"Gazebo failed to spawn the payload: {output.strip()}"
                )
                self._publish_status("SPAWN_FAILED")
                return
            self.payload_spawned = True
            self.spawn_confirmed_at = now
            self.get_logger().info("Gazebo confirmed payload spawn; waiting for target contact.")

        clear_ref = self.spawn_confirmed_at if self.spawn_confirmed_at is not None else self.release_since
        clear_time = (now - clear_ref).nanoseconds / 1e9
        if clear_time < float(self.get_parameter("payload_clear_time").value):
            self.servo_pub.publish(Float64(data=angle))
            self._publish_status("PAYLOAD_RELEASED_CLEARING_HATCH")
            return

        self.servo_pub.publish(closed)
        self.ammo_remaining = max(0, self.ammo_remaining - 1)
        self.dropped = True
        self.ammo_pub.publish(UInt32(data=self.ammo_remaining))
        self.dropped_pub.publish(Bool(data=True))
        self._publish_status("DROPPED" if self.ammo_remaining > 0 else "WINCHESTER")
        self.get_logger().info(
            f"Payload #{self.drop_seq} released; hatch closed "
            f"({self.ammo_remaining} round(s) remaining)."
        )


def main(args=None):
    rclpy.init(args=args)
    node = AmmoDropper()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.servo_pub.publish(Float64(data=0.0))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
