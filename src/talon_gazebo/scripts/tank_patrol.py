#!/usr/bin/env python3
"""Autonomous slow back-and-forth patrol controller for Leopard2 tank targets.

Publishes gentle periodic velocity commands on /tank/cmd_vel (routed through
tank_command_guard) so targets move realistically within open clearings while
pausing periodically for clean aerial drop engagements. Automatically yields
if /tank/brake is asserted from the TankKeyboard GUI plugin.
"""

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool


class TankPatrolNode(Node):
    """Drives Leopard2 targets in a bounded forward/pause/reverse patrol cycle."""

    def __init__(self) -> None:
        super().__init__("tank_patrol")

        self.declare_parameter("enabled", True)
        self.declare_parameter("patrol_speed", 0.45)
        self.declare_parameter("move_duration", 8.0)
        self.declare_parameter("pause_duration", 4.5)

        self._braked = False
        self._start_time = None

        self._cmd_pub = self.create_publisher(Twist, "/tank/cmd_vel", 10)
        self.create_subscription(Bool, "/tank/brake", self._brake_cb, 10)
        self.create_timer(0.1, self._tick)
        self.get_logger().info("Tank patrol controller ready on /tank/cmd_vel.")

    def _brake_cb(self, msg: Bool) -> None:
        self._braked = bool(msg.data)

    def _tick(self) -> None:
        if not bool(self.get_parameter("enabled").value) or self._braked:
            return

        now = self.get_clock().now()
        if self._start_time is None:
            self._start_time = now
            return

        elapsed = (now - self._start_time).nanoseconds / 1e9
        speed = float(self.get_parameter("patrol_speed").value)
        move_dur = max(1.0, float(self.get_parameter("move_duration").value))
        pause_dur = max(0.5, float(self.get_parameter("pause_duration").value))
        half_cycle = move_dur + pause_dur
        full_cycle = 2.0 * half_cycle
        t = elapsed % full_cycle

        cmd = Twist()
        if t < move_dur:
            cmd.linear.x = speed
        elif t < half_cycle:
            cmd.linear.x = 0.0
        elif t < half_cycle + move_dur:
            cmd.linear.x = -speed
        else:
            cmd.linear.x = 0.0

        self._cmd_pub.publish(cmd)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TankPatrolNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
