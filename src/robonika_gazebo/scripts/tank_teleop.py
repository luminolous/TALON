#!/usr/bin/env python3
"""Drive the simulated tracked target from a focused terminal."""

import curses
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


KEY_HOLD_SECONDS = 0.65
PUBLISH_PERIOD = 0.05


def drive_screen(screen, node):
    screen.nodelay(True)
    screen.keypad(True)
    screen.addstr(0, 0, "Tank control: hold W/S to drive, A/D to turn, Space to stop, Q to quit.")
    screen.addstr(1, 0, "Keep this terminal focused. Releasing the keys stops the tank.")
    screen.refresh()
    publisher = node.create_publisher(Twist, "/tank/cmd_vel", 10)
    last_pressed = {}
    try:
        while rclpy.ok():
            now = time.monotonic()
            while (key := screen.getch()) != -1:
                if key in (ord("q"), ord("Q")):
                    return
                if key == ord(" "):
                    last_pressed.clear()
                elif key in (ord("w"), ord("s"), ord("a"), ord("d")):
                    last_pressed[chr(key)] = now
            active = lambda key: now - last_pressed.get(key, 0.0) < KEY_HOLD_SECONDS
            command = Twist()
            command.linear.x = 2.0 * (int(active("w")) - int(active("s")))
            command.angular.z = 0.55 * (int(active("a")) - int(active("d")))
            publisher.publish(command)
            screen.move(3, 0)
            screen.clrtoeol()
            screen.addstr(3, 0, f"Forward: {command.linear.x:+.1f} m/s   Turn: {command.angular.z:+.2f} rad/s")
            screen.refresh()
            rclpy.spin_once(node, timeout_sec=PUBLISH_PERIOD)
    finally:
        if rclpy.ok():
            publisher.publish(Twist())


def main():
    rclpy.init()
    node = Node("tank_teleop")
    try:
        curses.wrapper(drive_screen, node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
