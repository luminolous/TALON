#!/usr/bin/env python3
"""Stop the simulated tank if its velocity command stream goes stale."""

import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class TankCommandGuard(Node):
    def __init__(self):
        super().__init__("tank_command_guard")
        self.command = Twist()
        self.last_command = None
        self.publisher = self.create_publisher(Twist, "/tank/drive", 10)
        self.create_subscription(Twist, "/tank/cmd_vel", self.receive, 10)
        self.create_timer(0.05, self.publish_command)

    def receive(self, command):
        self.command = command
        self.last_command = time.monotonic()

    def publish_command(self):
        fresh = self.last_command is not None and time.monotonic() - self.last_command < 0.4
        self.publisher.publish(self.command if fresh else Twist())


def main():
    rclpy.init()
    node = TankCommandGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.publisher.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
