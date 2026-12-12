#!/usr/bin/env python3
"""Rate-limit tank commands and enforce latched braking and command watchdogs."""

import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool


TIMER_PERIOD = 0.05
COMMAND_TIMEOUT = 0.4
ODOMETRY_TIMEOUT = 0.4
BRAKE_SPEED_EPSILON = 0.05
LINEAR_ACCELERATION_LIMIT = 0.8
ANGULAR_ACCELERATION_LIMIT = 1.2


class TankCommandGuard(Node):
    def __init__(self):
        super().__init__("tank_command_guard")
        self.command = Twist()
        self.last_command = None
        self.brake_latched = False
        self.brake_requested = False
        self.odom_sequence = 0
        self.brake_odom_sequence = None
        self.odom_linear_speed = None
        self.odom_angular_speed = None
        self.last_odom = None
        self.linear_velocity = 0.0
        self.angular_velocity = 0.0
        self.last_publish = time.monotonic()

        self.publisher = self.create_publisher(Twist, "/tank/drive", 10)
        self.create_subscription(Twist, "/tank/cmd_vel", self.receive, 10)
        self.create_subscription(Bool, "/tank/brake", self.receive_brake, 10)
        self.create_subscription(Odometry, "/tank/odom", self.receive_odometry, 10)
        self.create_timer(TIMER_PERIOD, self.publish_command)

    def receive(self, command):
        self.command = command
        self.last_command = time.monotonic()

    def receive_brake(self, message):
        if message.data:
            if not self.brake_requested:
                self.brake_odom_sequence = self.odom_sequence
            self.brake_requested = True
            self.brake_latched = True
            self.linear_velocity = 0.0
            self.angular_velocity = 0.0
        else:
            self.brake_requested = False

    def receive_odometry(self, message):
        self.odom_linear_speed = message.twist.twist.linear.x
        self.odom_angular_speed = message.twist.twist.angular.z
        self.last_odom = time.monotonic()
        self.odom_sequence += 1

    def publish_command(self):
        now = time.monotonic()
        dt = min(max(now - self.last_publish, 0.0), TIMER_PERIOD)
        self.last_publish = now

        if self.brake_requested:
            self.publisher.publish(Twist())
            return

        if self.brake_latched:
            odometry_fresh = self.last_odom is not None and now - self.last_odom < ODOMETRY_TIMEOUT
            odometry_after_brake = (
                self.brake_odom_sequence is not None
                and self.odom_sequence > self.brake_odom_sequence
            )
            stopped = (
                self.odom_linear_speed is not None
                and abs(self.odom_linear_speed) < BRAKE_SPEED_EPSILON
                and abs(self.odom_angular_speed) < BRAKE_SPEED_EPSILON
            )
            if odometry_fresh and odometry_after_brake and stopped:
                self.brake_latched = False
            else:
                self.publisher.publish(Twist())
                return

        command_fresh = self.last_command is not None and now - self.last_command < COMMAND_TIMEOUT
        if not command_fresh:
            self.linear_velocity = 0.0
            self.angular_velocity = 0.0
            self.publisher.publish(Twist())
            return

        linear_delta = LINEAR_ACCELERATION_LIMIT * dt
        angular_delta = ANGULAR_ACCELERATION_LIMIT * dt
        self.linear_velocity += max(
            -linear_delta, min(self.command.linear.x - self.linear_velocity, linear_delta)
        )
        self.angular_velocity += max(
            -angular_delta, min(self.command.angular.z - self.angular_velocity, angular_delta)
        )

        output = Twist()
        output.linear.x = self.linear_velocity
        output.linear.y = self.command.linear.y
        output.linear.z = self.command.linear.z
        output.angular.x = self.command.angular.x
        output.angular.y = self.command.angular.y
        output.angular.z = self.angular_velocity
        self.publisher.publish(output)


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
