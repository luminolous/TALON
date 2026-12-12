"""Deterministic tests using the real SDF and YAML, without a ROS graph."""

import math
from pathlib import Path
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

from robonika_control.cascade import Cascade, State, quaternion_state
from robonika_control.flight import Flight, STOPPED
from robonika_control.motor_allocator import MotorAllocator
from robonika_control.pid import PID


SRC = Path(__file__).resolve().parents[2]
MODEL = SRC / "robonika_description/models/standard_vtol/model.sdf"
MOTORS = SRC / "robonika_gazebo/config/direct_motors.sdf"
CONFIG = SRC / "robonika_control/config/controller.yaml"
ORIGIN = (0.0, 0.0, 0.0)


def sample(x=0.0, z=0.095, yaw=0.0, vz=0.0):
    return State((x, 0.0, z), (0.0, 0.0, vz), (0.0, 0.0, yaw), ORIGIN)


@pytest.fixture
def flight():
    params = yaml.safe_load(CONFIG.read_text())["flight_controller"]["ros__parameters"]
    cfg = SimpleNamespace(**params)
    return Flight(cfg, Cascade(cfg, MotorAllocator(MODEL, MOTORS)))


def settle(flight):
    for i in range(20):
        assert flight.step(sample(), i*0.01, 0.01) == STOPPED


def test_pid_saturation_recovery_and_reset():
    loop = PID([2, 1, 0.2], 1)
    for _ in range(200):
        assert loop.step(5, 0, 0.01) == 1
    assert loop.step(0, 0, 0.01) == 0
    assert loop.step(0.1, 0, 0.01, freeze=True) == pytest.approx(0.2)
    assert loop.step(0, 0.1, 0.01) < -0.2
    loop.reset()
    assert loop.step(1, 1, 0.01) == 0


@pytest.mark.parametrize("dt", [0, -0.01, math.nan, math.inf])
def test_invalid_dt(dt):
    with pytest.raises(ValueError):
        PID([1, 0, 0], 1).step(1, 0, dt)


def test_body_to_world_and_yaw():
    angles, velocity = quaternion_state((0, 0, 1, 1), (1, 0, 0))
    assert angles == pytest.approx((0, 0, math.pi/2))
    assert velocity == pytest.approx((0, 1, 0))
    with pytest.raises(ValueError):
        quaternion_state((0, 0, 0, 0), ORIGIN)


def test_motor_map_and_vertical_hover(flight):
    allocator = flight.cascade.allocator
    assert allocator.mass == pytest.approx(5.175)
    assert allocator.matrix[1].tolist() == pytest.approx([-7e-6, 7e-6, 7e-6, -7e-6])
    assert np.sign(allocator.matrix[2]).tolist() == [-1, 1, -1, 1]
    assert np.sign(allocator.matrix[3]).tolist() == [-1, -1, 1, 1]
    for moments in [ORIGIN, (1, 0, -0.2), (-1, 0.5, 0.4)]:
        lift = 9.81 * allocator.mass
        speeds, saturated = allocator.allocate(lift, moments)
        assert not saturated and speeds[4] == 0
        assert allocator.matrix @ np.square(speeds[:4]) == pytest.approx([lift, *moments])
        assert all(0 < w < 1500 for w in speeds[:4])


def test_motor_saturation(flight):
    alloc = flight.cascade.allocator
    speeds, saturated = alloc.allocate(50, (1000, 1500, -300))
    assert saturated and all(0 <= x <= 1500 for x in speeds)
    assert (alloc.matrix @ np.square(speeds[:4]))[0] == pytest.approx(50)
    with pytest.raises(ValueError):
        alloc.allocate(math.nan, ORIGIN)


def test_bridge_channel_order():
    bridge = yaml.safe_load(MOTORS.with_name("direct_motors_bridge.yaml").read_text())
    plugins = ET.parse(MOTORS).getroot()
    assert len(bridge) == len(plugins) == 5
    for i, (mapping, plugin) in enumerate(zip(bridge, plugins)):
        assert mapping["ros_topic_name"] == f"/motor_{i}"
        assert mapping["gz_topic_name"] == f"/standard_vtol/motor_{i}"
        assert plugin.findtext("commandSubTopic") == f"motor_{i}"
        assert plugin.findtext("actuator_number") == "0"
        assert mapping["direction"] == "ROS_TO_GZ"


def test_no_takeoff_on_spawn_stale_or_horizontal_only(flight):
    flight.enable(True)
    flight.receive((0, 0, 0.5, 0), 0)
    assert flight.step(sample(vz=-1), 0, 0.01) == STOPPED
    for i in range(20):
        assert flight.step(sample(), 1+i*0.01, 0.01) == STOPPED
    flight.receive((1, 0, 0, 0), 1.2)
    assert flight.step(sample(), 1.2, 0.01) == STOPPED
    assert flight.mode == "READY"


def test_heading_velocity_and_timeout_latches_hold(flight):
    settle(flight)
    state = sample(yaw=math.pi/2)
    flight.receive((1, 0, 0.5, 0.0), 0.2)
    assert flight.step(state, 0.2, 0.01) == STOPPED
    flight.enable(True)
    speeds = flight.step(state, 0.21, 0.01)
    assert flight.mode == "MANUAL" and speeds[0] > 0 and speeds[4] == 0
    assert flight.reference == pytest.approx((0, 1, 0.5, 0))
    flight.step(sample(x=1, z=2, yaw=math.pi/2), 0.8, 0.01)
    assert flight.mode == "HOVER"
    assert flight.reference == pytest.approx((0, 0, 0, 0))
    flight.step(sample(x=1.3, z=2.1, yaw=math.pi/2), 0.81, 0.01)
    assert flight.reference[0] < 0 and flight.reference[2] < 0


def test_takeoff_hover_land_and_rearm(flight):
    assert not flight.takeoff(sample())
    settle(flight)
    assert flight.takeoff(sample())
    assert flight.step(sample(), 0.21, 0.01) != STOPPED
    assert flight.mode == "TAKEOFF" and flight.reference[2] > 0
    flight.step(sample(z=1.695), 4, 0.01)
    assert flight.mode == "HOVER"
    flight.enable(False)
    assert flight.step(sample(z=1.695), 4.01, 0.01) != STOPPED
    assert flight.mode == "LANDING" and flight.reference[2] < 0
    for i in range(40):
        flight.enable(True)
        flight.receive((0, 0, 1, 0), 5+i*0.01)
        speeds = flight.step(sample(), 5+i*0.01, 0.01)
    assert flight.mode == "DISARMED" and speeds == STOPPED
    assert flight.takeoff(sample())


def test_navigation_respects_vertical_velocity(flight):
    nav = Flight(flight.cfg, flight.cascade, autonomous=True)
    settle(nav)
    nav.enable(True)
    nav.receive((0, 0, 0.25, 0.2), 0.2)
    nav.step(sample(), 0.2, 0.01)
    assert nav.mode == "AUTONOMOUS" and nav.reference == (0, 0, 0.25, 0.2)


def test_nonfinite_and_excess_tilt_latch_fault(flight):
    settle(flight)
    flight.takeoff(sample())
    assert flight.step(sample(z=math.nan), 0.2, 0.01) == STOPPED
    flight.enable(True)
    assert flight.mode == "FAULT" and not flight.takeoff(sample())
    assert flight.step(sample(), 1, 0.01) == STOPPED
    other = Flight(flight.cfg, flight.cascade)
    other.receive((math.inf, 0, 0, 0), 0)
    assert other.mode == "FAULT"
    other = Flight(flight.cfg, flight.cascade)
    other.step(State(ORIGIN, ORIGIN, (1.4, 0, 0), ORIGIN), 0, 0.01)
    assert other.mode == "FAULT"
