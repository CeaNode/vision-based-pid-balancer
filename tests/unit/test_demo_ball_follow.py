import time

import pytest

pytest.importorskip("cv2")

from scripts.demo_ball_follow import BallFollower, DemoSettings, desired_tilt, rate_limit
from src.kinematics.inverse_kinematics import PlateKinematics
from src.kinematics.kinematics_config import load_kinematics_config
from src.vision.vision_processor import BallMeasurement, BallStatus


class FakeServos:
    def __init__(self):
        self.targets = (0.0, 0.0, 0.0)
        self.centered = 0

    def set_targets(self, offsets):
        self.targets = tuple(offsets)

    def center(self):
        self.centered += 1
        self.targets = (0.0, 0.0, 0.0)


def ball(x, y, status=BallStatus.ON_PLATE):
    return BallMeasurement(1, time.time(), status, 0, 0, 10, x, y, x / 50, y / 50, (x * x + y * y) ** 0.5)


def follower(**settings):
    kinematics = PlateKinematics(load_kinematics_config())
    servos = FakeServos()
    return BallFollower(None, servos, kinematics, DemoSettings(**settings)), servos


def test_ball_on_positive_x_lifts_positive_x_edge():
    roll, pitch = desired_tilt(20.0, 0.0, DemoSettings(gain_deg_per_mm=0.1))
    assert roll == pytest.approx(2.0)
    assert pitch == 0.0


def test_signs_and_swap():
    assert desired_tilt(20.0, 10.0, DemoSettings(gain_deg_per_mm=0.1, sign_x=-1)) == pytest.approx((-2.0, 1.0))
    assert desired_tilt(20.0, 10.0, DemoSettings(gain_deg_per_mm=0.1, swap_xy=True)) == pytest.approx((1.0, 2.0))


def test_tilt_is_clamped():
    assert desired_tilt(500.0, -500.0, DemoSettings(max_tilt_deg=5.0)) == (5.0, -5.0)


def test_rate_limit():
    assert rate_limit((0.0, 0.0), (5.0, -5.0), 10.0, 0.1) == pytest.approx((1.0, -1.0))
    assert rate_limit((0.0, 0.0), (0.5, 0.0), 10.0, 0.1) == pytest.approx((0.5, 0.0))


def test_step_moves_servo_on_positive_x_up():
    demo, servos = follower(gain_deg_per_mm=0.1, max_tilt_rate_deg_s=1000.0)
    demo.step(ball(30.0, 0.0), now=1.0, dt=0.1)
    assert demo.tilt == pytest.approx((3.0, 0.0))
    assert servos.targets[0] > 0
    assert servos.targets[1] < 0
    assert servos.targets[2] < 0


def test_lost_ball_returns_to_neutral_after_timeout():
    demo, servos = follower(gain_deg_per_mm=0.1, max_tilt_rate_deg_s=1000.0, lost_timeout_s=0.3)
    demo.step(ball(30.0, 0.0), now=1.0, dt=0.1)
    demo.step(None, now=1.1, dt=0.1)
    assert demo.tilt == pytest.approx((3.0, 0.0))
    demo.step(None, now=1.5, dt=0.1)
    assert demo.tilt == pytest.approx((0.0, 0.0))
    assert servos.targets == pytest.approx((0.0, 0.0, 0.0), abs=0.05)


def test_ball_outside_plate_levels_the_plate():
    demo, _ = follower(gain_deg_per_mm=0.1, max_tilt_rate_deg_s=1000.0, lost_timeout_s=0.0)
    demo.step(ball(30.0, 0.0), now=1.0, dt=0.1)
    demo.step(ball(80.0, 0.0, BallStatus.OUTSIDE_PLATE), now=1.1, dt=0.1)
    assert demo.tilt == pytest.approx((0.0, 0.0))


def test_tilt_changes_gradually():
    demo, _ = follower(gain_deg_per_mm=0.1, max_tilt_rate_deg_s=10.0)
    demo.step(ball(50.0, 0.0), now=1.0, dt=0.1)
    assert demo.tilt == pytest.approx((1.0, 0.0))
