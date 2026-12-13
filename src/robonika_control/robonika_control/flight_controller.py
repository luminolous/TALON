"""ROS 2 adapter for the simulated standard_vtol. Never drives hardware."""

import math
from pathlib import Path
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import rclpy
from actuator_msgs.msg import Actuators
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from .cascade import Cascade
from .feedback import Feedback, xyz
from .flight import Flight, STOPPED
from .motor_allocator import MotorAllocator


def pause_service(world_file):
    """Scope the emergency pause to the SDF world passed by the launch file."""
    if not world_file:
        return None
    world = ET.parse(world_file).find("world")
    if world is None or not world.get("name"):
        raise ValueError("Missing Gazebo world name")
    return f"/world/{world.get('name')}/control"


def twist(values):
    msg = Twist()
    msg.linear.x, msg.linear.y, msg.linear.z, msg.angular.z = values
    return msg


def parameters(node):
    scalars = ("rate_hz", "sensor_timeout", "command_timeout", "takeoff_height",
               "landing_speed", "max_horizontal_speed", "max_vertical_speed", "max_yaw_rate",
               "max_tilt", "position_gain", "height_gain", "attitude_gain", "yaw_gain",
               "capture_speed", "capture_yaw_rate", "brake_timeout", "gyro_timeout")
    cfg = SimpleNamespace()
    for key in scalars:
        value = node.declare_parameter(key, Parameter.Type.DOUBLE).value
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f"Invalid {key}")
        setattr(cfg, key, value)
    for key in ("velocity_xy", "velocity_z", "rate_roll", "rate_pitch", "rate_yaw"):
        setattr(cfg, key, node.declare_parameter(key, Parameter.Type.DOUBLE_ARRAY).value)
    if cfg.max_tilt >= 1.0 or not (1.0 / cfg.rate_hz < cfg.gyro_timeout < cfg.sensor_timeout):
        raise ValueError("Check tilt limit or sensor timing")
    return cfg


class FlightController(Node):
    def __init__(self):
        super().__init__("flight_controller")
        if not self.get_parameter("use_sim_time").value:
            raise ValueError("Launch the flight controller with simulation time")
        self.cfg = parameters(self)
        lidar = self.declare_parameter("lidar_navigation", False).value
        gps = self.declare_parameter("gps_navigation", False).value
        self.autonomous = lidar or gps
        self.fused = self.declare_parameter("use_fused_odom", False).value
        model = Path(get_package_share_directory("robonika_description")) / "models/standard_vtol/model.sdf"
        motors = Path(get_package_share_directory("robonika_gazebo")) / "config/direct_motors.sdf"
        self.flight = Flight(self.cfg, Cascade(self.cfg, MotorAllocator(model, motors)), self.autonomous)

        self.motors = [self.create_publisher(Actuators, f"/motor_{i}", 1) for i in range(5)]
        self.status = self.create_publisher(String, "/controller/status", 1)
        self.setpoint = self.create_publisher(Twist, "/controller/setpoint", 1)
        self.error = self.create_publisher(Twist, "/controller/error", 1)
        self.diagnostics = self.create_publisher(String, "/controller/diagnostics", 1)
        sensors = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                             reliability=ReliabilityPolicy.BEST_EFFORT)
        self.feedback = Feedback(self.fused, self.cfg.sensor_timeout, self.cfg.gyro_timeout)
        self.pause_service = pause_service(self.declare_parameter("world_file", "").value)
        self.pause_attempted = False
        self.gz = None
        if self.pause_service:
            try:
                from gz.transport13 import Node as Gazebo
                self.gz = Gazebo()
            except ImportError:
                self.get_logger().warning("Gazebo transport unavailable. Cannot pause on fault.")
        self.last_time = None
        self.last_report = -math.inf
        self.last_mode = None
        self.multiple_sources = False
        self.create_subscription(Odometry, "/odom", self._odom, sensors)
        self.create_subscription(Odometry, "/gps_imu/odom", self._estimate, sensors)
        self.create_subscription(Imu, "/imu", self._imu, sensors)
        self.create_subscription(Twist, "/cmd_vel", self._command, 1)
        self.create_subscription(Bool, "/drone_enable", self._enable, 1)
        self.create_service(Trigger, "/controller/takeoff", self._takeoff)
        self.create_service(Trigger, "/controller/land", self._land)
        self.create_timer(1.0 / self.cfg.rate_hz, self._tick)

    def _odom(self, message):
        self.feedback.odom = message

    def _estimate(self, message):
        self.feedback.estimate = message

    def _imu(self, message):
        self.feedback.imu = message

    def _command(self, message):
        if not self.multiple_sources:
            self.flight.receive((*xyz(message.linear), message.angular.z),
                                self.get_clock().now().nanoseconds * 1e-9)

    def _enable(self, message):
        self.flight.enable(message.data)

    def _sample(self, now):
        return self.feedback.sample(now, self.flight.airborne, self.flight.ground is not None)

    def _pause_world(self):
        if self.gz is None:
            return False
        try:
            from gz.msgs10.boolean_pb2 import Boolean
            from gz.msgs10.world_control_pb2 import WorldControl
            ok, response = self.gz.request(self.pause_service, WorldControl(pause=True),
                                           WorldControl, Boolean, 300)
            return ok and response.data
        except (ImportError, RuntimeError, TypeError, ValueError) as exc:
            self.get_logger().error(f"Gazebo pause failed: {exc}")
            return False

    def _takeoff(self, request, response):
        if self.autonomous:
            response.message = "Navigation owns takeoff. Disable navigation for manual operation."
            return response
        if self.flight.airborne or self.flight.mode == "FAULT":
            response.message = self.flight.mode
            return response
        state = self._sample(self.get_clock().now().nanoseconds * 1e-9)
        response.success = (state is not None and state.valid() and not self.multiple_sources
                            and self.flight.takeoff(state))
        response.message = "TAKEOFF" if response.success else "Check sensors, sources and flight mode"
        return response

    def _land(self, request, response):
        response.success = self.flight.land()
        response.message = self.flight.mode
        return response

    def _publish_motors(self, speeds, stamp):
        for publisher, speed in zip(self.motors, speeds):
            msg = Actuators()
            msg.header.stamp = stamp
            msg.velocity = [speed]
            publisher.publish(msg)

    def _tick(self):
        stamp = self.get_clock().now()
        now = stamp.nanoseconds * 1e-9
        dt = 1.0 / self.cfg.rate_hz if self.last_time is None else now - self.last_time
        self.last_time = now
        if dt == 0:
            return
        if dt < 0:
            self.last_report = -math.inf
            self.flight.fault("Simulation clock rewound. Restart simulation")
        if now - self.last_report >= 0.1:
            self.multiple_sources = self.count_publishers("/cmd_vel") > 1
            if self.multiple_sources:
                self.flight.last_command = -math.inf
        speeds = STOPPED
        state = None
        try:
            state = self._sample(now)
            if self.flight.airborne and dt > self.cfg.sensor_timeout:
                self.flight.fault("Control timeout")
            elif self.flight.airborne and state is None:
                self.flight.fault("No valid feedback for landing")
            elif state is not None:
                if self.feedback.landing_source and self.flight.mode != "LANDING":
                    self.flight.land()
                speeds = self.flight.step(state, now, dt)
            else:
                self.flight.ground = None
                self.flight.settled = 0.0
        except (ValueError, ArithmeticError) as exc:
            self.flight.fault(str(exc))
        if self.flight.interrupted and not self.pause_attempted:
            self.pause_attempted = True
            paused = self._pause_world()
            self.flight.reason += ". Gazebo pause accepted" if paused else ". Gazebo pause unavailable"
        self._publish_motors(speeds, stamp.to_msg())
        if now - self.last_report >= 0.1 or self.flight.mode != self.last_mode:
            self.last_report = now
            self._report(state, now)

    def _report(self, state, now):
        if self.flight.mode != self.last_mode:
            self.last_mode = self.flight.mode
            log = self.get_logger()
            if self.flight.reason:
                log.error(self.flight.reason)
            else:
                log.info(self.flight.mode)
        self.status.publish(String(data=self.flight.mode))
        self.setpoint.publish(twist(self.flight.reference))
        if state is not None and state.valid():
            actual = (*state.velocity, state.yaw_rate)
            self.error.publish(twist([r - y for r, y in zip(self.flight.reference, actual)]))
        info = self.flight.reason or "OK"
        if self.feedback.landing_source and self.flight.mode == "LANDING":
            info = f"Feedback lost. Landing using {self.feedback.landing_source}"
        elif not self.flight.reason and self.multiple_sources:
            info = "Multiple /cmd_vel publishers. Ignoring commands"
        elif not self.flight.reason and state is None:
            info = "Waiting for fresh odometry and IMU"
        elif not self.flight.reason and self.feedback.rate_backup:
            info = "Delayed IMU. Using /odom angular rates"
        elif not self.flight.reason and self.flight.cascade.saturated:
            info = "Motor output saturated"
        elif self.flight.mode == "HOVER" and now - self.flight.last_command > self.cfg.command_timeout:
            info = "Holding position without velocity commands"
        self.diagnostics.publish(String(data=info))


def main(args=None):
    rclpy.init(args=args)
    node = FlightController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node._publish_motors(STOPPED, node.get_clock().now().to_msg())
        node.destroy_node()
        rclpy.try_shutdown()
