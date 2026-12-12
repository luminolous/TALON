"""Regression tests for the estimator feeding the controller in ROS 2."""

import importlib.util
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip("rclpy")
from sensor_msgs.msg import Imu, NavSatFix

SRC = Path(__file__).resolve().parents[2]
SCRIPT = SRC / "robonika_bringup/scripts/gps_imu_fusion.py"
spec = importlib.util.spec_from_file_location("gps_imu_fusion", SCRIPT)
fusion = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fusion)


@pytest.mark.parametrize("frequency", [50, 100, 250, 500])
def test_velocity_retention_per_second(frequency):
    velocity = np.array([1., -1., 0.])
    position = np.zeros(3)
    for _ in range(frequency):
        position, velocity = fusion.propagate(position, velocity, np.zeros(3),
                                              1.0/frequency, 0.96)
    assert velocity == pytest.approx([0.96, -0.96, 0])
    assert position[0] == pytest.approx(0.97986, abs=1e-5)


def test_fusion_rejects_bad_and_out_of_order_data_and_keeps_sensor_stamp():
    published = []
    sink = SimpleNamespace(publish=published.append)
    time = SimpleNamespace(nanoseconds=1_050_000_000)
    f = SimpleNamespace(home_fix=NavSatFix(), last_gps_enu=None, last_gps_time_sec=None,
                        last_imu_time_sec=None, last_path_pos=np.zeros(3), gps_alpha=0.35,
                        velocity=np.zeros(3), position=np.zeros(3), min_path_step=0.15,
                        frame_id="map", child_frame_id="base_link", pose_pub=sink, odom_pub=sink,
                        get_clock=lambda: SimpleNamespace(now=lambda: time))
    callbacks = fusion.GpsImuFusionNode
    gps = NavSatFix()
    gps.status.status = 0
    gps.header.stamp.sec = 1
    gps.latitude = 95.0
    callbacks._gps_callback(f, gps)
    assert f.last_gps_time_sec is None
    gps.latitude = 0.0
    callbacks._gps_callback(f, gps)
    old = NavSatFix(latitude=1.0)
    old.status.status = 0
    callbacks._gps_callback(f, old)
    assert f.position[1] == 0 and f.last_gps_time_sec == 1
    imu = Imu()
    imu.orientation.w = 0.0
    imu.header.stamp.sec = 1
    imu.header.stamp.nanosec = 40_000_000
    callbacks._imu_callback(f, imu)
    assert f.last_imu_time_sec is None
    imu.orientation.w = 1.0
    callbacks._imu_callback(f, imu)
    callbacks._publish_state(f)
    assert len(published) == 2 and published[-1].header.stamp == gps.header.stamp
    time.nanoseconds = 1_310_000_000
    callbacks._publish_state(f)
    assert len(published) == 2
