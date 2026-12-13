"""Synthetic stamped samples exercise the feedback policy without a ROS graph."""

import math
from types import SimpleNamespace as Obj

import pytest

from robonika_control.feedback import Feedback, fresh


def message(sec, z=0.0, wz=0.1):
    zero = Obj(x=0.0, y=0.0, z=0.0)
    omega = Obj(x=0.0, y=0.0, z=wz)
    return Obj(header=Obj(stamp=Obj(sec=sec, nanosec=0)),
               pose=Obj(pose=Obj(position=Obj(x=1.0, y=1.0, z=z),
                                 orientation=Obj(x=0.0, y=0.0, z=0.0, w=1.0))),
               twist=Obj(twist=Obj(linear=zero, angular=omega)), angular_velocity=omega)


@pytest.mark.parametrize("now,valid", [(0.0, False), (1.0, True), (1.15, True), (1.31, False)])
def test_freshness(now, valid):
    assert fresh(message(1), now, 0.3) is valid


@pytest.mark.parametrize("fused", [False, True])
def test_calibrate_backup_before_takeoff_and_commit_to_it(fused):
    fb = Feedback(fused, 0.3)
    fb.odom, fb.estimate = message(1, 0.095), message(1, -0.25)
    assert fb.sample(1, airborne=False, settled=True) is None
    fb.imu = message(1, wz=0.4)
    start = fb.sample(1, airborne=False, settled=True)
    assert start.rates[2] == 0.4
    fb.imu = message(2)
    if fused:
        fb.odom = message(2, 1.695)
    else:
        fb.estimate = message(2, 1.35)
    backup = fb.sample(2, airborne=True, settled=True)
    assert backup.position[2] - start.position[2] == pytest.approx(1.6)
    assert fb.landing_source == ("/odom" if fused else "/gps_imu/odom")
    if fused:
        fb.estimate = message(2, 30)
    else:
        fb.odom = message(2, 30)
    assert fb.sample(2, airborne=True, settled=True) == backup
    assert fb.sample(3, airborne=True, settled=True) is None
    assert fb.sample(3, airborne=False, settled=False) is None
    assert fb.landing_source is fb.offset is None


def test_no_uncalibrated_switch_and_no_start_on_backup():
    fb = Feedback(True, 0.3)
    fb.odom = fb.imu = message(1)
    assert fb.sample(1, False, True) is None
    assert fb.sample(1, True, True) is None
    fb.estimate = message(1, math.nan)
    assert fb.sample(1, False, True) is None
    fb.estimate = message(1)
    fb.estimate.pose.pose.orientation.w = 0
    assert fb.sample(1, False, True) is None


def test_gyro_loss_uses_only_fresh_simulated_body_rates():
    fb = Feedback(False, 0.3)
    fb.odom = message(1, wz=0.2)
    fb.imu = message(1, wz=math.nan)
    assert fb.sample(1, False, True) is None
    assert fb.sample(1, True, True).rates == (0, 0, 0.2)
    assert fb.landing_source.startswith("/odom")
    fb.imu = message(2)
    assert fb.sample(2, True, True) is None


@pytest.mark.parametrize("fused", [True, False])
def test_short_gyro_delay_recovers_but_never_arms_on_backup(fused):
    fb = Feedback(fused, 0.3)
    fb.imu = message(1, wz=0.5)
    fb.estimate = message(1, z=1.6)
    fb.odom = message(1, z=1.7, wz=0.2)
    fb.odom.header.stamp.nanosec = 80_000_000
    assert fb.sample(1.08, False, True) is None
    assert fb.sample(1.08, True, True).rates[2] == 0.2
    assert fb.rate_backup and fb.landing_source is None
    fb.imu.header.stamp.nanosec = 80_000_000
    assert fb.sample(1.08, True, True).rates[2] == 0.5
    assert not fb.rate_backup and fb.landing_source is None


def test_joint_delay_uses_newer_sample_until_full_timeout():
    fb = Feedback(False, 0.3)
    fb.imu = message(1, wz=0.3)
    fb.odom = message(1, wz=0.4)
    fb.odom.header.stamp.nanosec = 10_000_000
    assert fb.sample(1.1, True, True).rates[2] == 0.4
    fb.imu.header.stamp.nanosec = 20_000_000
    assert fb.sample(1.11, True, True).rates[2] == 0.3
    assert not fb.rate_backup and fb.landing_source is None
