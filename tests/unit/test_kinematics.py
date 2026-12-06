import copy
import math

import pytest
import yaml

from src.kinematics.inverse_kinematics import PlateKinematics, UnreachableTiltError
from src.kinematics.kinematics_config import (
    DEFAULT_CONFIG_PATH,
    KinematicsConfigError,
    load_kinematics_config,
    parse_kinematics_config,
)


def symmetric_data():
    servos = []
    for index, azimuth in enumerate((0.0, 120.0, 240.0)):
        a = math.radians(azimuth)
        servos.append(
            {
                "name": f"servo_{index}",
                "channel": index,
                "pivot_mm": [40.5 * math.cos(a), 40.5 * math.sin(a), 0.0],
                "arm_direction_deg": azimuth,
                "arm_length_mm": 20.0,
                "rod_length_mm": 73.5,
                "plate_point_mm": [57.4 * math.cos(a), 57.4 * math.sin(a), 0.0],
                "angle_limits_deg": [-35, 35],
            }
        )
    return {
        "plate_center_height_mm": math.sqrt(73.5 ** 2 - 3.1 ** 2),
        "limits": {"max_roll_deg": 12, "max_pitch_deg": 12},
        "servos": servos,
    }


@pytest.fixture
def kinematics():
    return PlateKinematics(parse_kinematics_config(symmetric_data()))


def test_default_config_loads():
    kinematics = PlateKinematics(load_kinematics_config(DEFAULT_CONFIG_PATH))
    assert len(kinematics.neutral_angles_deg) == 3


def test_zero_tilt_gives_neutral_angles(kinematics):
    result = kinematics.solve(0.0, 0.0)
    assert result.angles_deg == pytest.approx((0.0, 0.0, 0.0), abs=1e-6)
    assert not result.limited


def test_zero_tilt_matches_neutral_for_asymmetric_geometry():
    data = symmetric_data()
    data["servos"][1]["rod_length_mm"] = 75.0
    kinematics = PlateKinematics(parse_kinematics_config(data))
    angles = kinematics.solve(0.0, 0.0).angles_deg
    assert angles == pytest.approx(kinematics.neutral_angles_deg)
    assert angles[1] < angles[0] - 1.0
    assert angles[0] == pytest.approx(angles[2])


def test_pure_roll_is_symmetric_between_servos_1_and_2(kinematics):
    angles = kinematics.solve(6.0, 0.0).angles_deg
    assert angles[1] == pytest.approx(angles[2], abs=1e-6)


def test_pure_pitch_is_antisymmetric_between_servos_1_and_2(kinematics):
    angles = kinematics.solve(0.0, 6.0).angles_deg
    assert angles[0] == pytest.approx(0.0, abs=0.05)
    assert angles[1] == pytest.approx(-angles[2], abs=0.5)


def test_tilt_rotated_by_120_degrees_permutes_servos(kinematics):
    magnitude = 6.0
    angles = []
    for direction in (0.0, 120.0, 240.0):
        d = math.radians(direction)
        angles.append(kinematics.solve(magnitude * math.cos(d), magnitude * math.sin(d)).angles_deg)
    assert angles[1] == pytest.approx((angles[0][2], angles[0][0], angles[0][1]), abs=0.05)
    assert angles[2] == pytest.approx((angles[0][1], angles[0][2], angles[0][0]), abs=0.05)


def test_positive_roll_raises_servo_on_positive_x(kinematics):
    angles = kinematics.solve(5.0, 0.0).angles_deg
    assert angles[0] > 0
    assert angles[1] < 0
    assert angles[2] < 0


def test_negative_roll_lowers_servo_on_positive_x(kinematics):
    angles = kinematics.solve(-5.0, 0.0).angles_deg
    assert angles[0] < 0
    assert angles[1] > 0


def test_positive_pitch_raises_servo_on_positive_y(kinematics):
    angles = kinematics.solve(0.0, 5.0).angles_deg
    assert angles[1] > 0
    assert angles[2] < 0


def test_tilt_above_limit_is_rejected(kinematics):
    with pytest.raises(UnreachableTiltError, match="roll"):
        kinematics.solve(20.0, 0.0)
    with pytest.raises(UnreachableTiltError, match="pitch"):
        kinematics.solve(0.0, -20.0)


def test_servo_limit_is_rejected(kinematics):
    with pytest.raises(UnreachableTiltError, match="outside"):
        kinematics.solve(12.0, 12.0)


def test_non_finite_tilt_is_rejected(kinematics):
    with pytest.raises(UnreachableTiltError):
        kinematics.solve(float("nan"), 0.0)


def test_limited_tilt_is_clamped_to_tilt_limit(kinematics):
    result = kinematics.solve_limited(0.0, 30.0)
    assert result.limited
    assert result.pitch_deg == pytest.approx(12.0)
    assert result.angles_deg == pytest.approx(kinematics.solve(0.0, 12.0).angles_deg)


def test_limited_tilt_respects_servo_limits_and_keeps_direction(kinematics):
    result = kinematics.solve_limited(12.0, 12.0)
    assert result.limited
    assert result.roll_deg == pytest.approx(result.pitch_deg)
    assert 0 < result.roll_deg < 12.0
    assert max(abs(angle) for angle in result.angles_deg) == pytest.approx(35.0, abs=0.01)


def test_limited_tilt_within_range_is_unchanged(kinematics):
    result = kinematics.solve_limited(3.0, -2.0)
    assert not result.limited
    assert result.angles_deg == pytest.approx(kinematics.solve(3.0, -2.0).angles_deg)


def test_solve_is_stateless(kinematics):
    first = kinematics.solve(4.0, -3.0)
    kinematics.solve_limited(30.0, 30.0)
    kinematics.solve(-7.0, 2.0)
    assert kinematics.solve(4.0, -3.0) == first


@pytest.mark.parametrize(
    "change, message",
    [
        (lambda d: d.pop("plate_center_height_mm"), "plate_center_height_mm"),
        (lambda d: d.update(plate_center_height_mm=-5), "positive"),
        (lambda d: d["limits"].update(max_roll_deg=0), "max_roll_deg"),
        (lambda d: d["servos"].pop(), "exactly 3"),
        (lambda d: d["servos"][0].update(arm_length_mm=0), r"servos\[0\].arm_length_mm"),
        (lambda d: d["servos"][1].update(pivot_mm=[1, 2]), r"servos\[1\].pivot_mm"),
        (lambda d: d["servos"][2].update(angle_limits_deg=[30, -30]), "min must be below max"),
        (lambda d: d["servos"][2].update(channel=0), "channels must be unique"),
        (lambda d: d["servos"][0].update(rod_length_mm="long"), "must be a number"),
    ],
)
def test_invalid_config_is_rejected(change, message):
    data = copy.deepcopy(symmetric_data())
    change(data)
    with pytest.raises(KinematicsConfigError, match=message):
        parse_kinematics_config(data)


def test_unreachable_neutral_is_rejected():
    data = symmetric_data()
    data["servos"][0]["rod_length_mm"] = 20.0
    with pytest.raises(KinematicsConfigError, match="zero tilt"):
        PlateKinematics(parse_kinematics_config(data))


def test_missing_file_is_reported(tmp_path):
    with pytest.raises(KinematicsConfigError, match="not found"):
        load_kinematics_config(tmp_path / "missing.yaml")


def test_invalid_yaml_is_reported(tmp_path):
    path = tmp_path / "bad.yaml"
    path.write_text("servos: [", encoding="utf-8")
    with pytest.raises(KinematicsConfigError, match="invalid YAML"):
        load_kinematics_config(path)


def test_yaml_round_trip(tmp_path):
    path = tmp_path / "kinematics.yaml"
    path.write_text(yaml.safe_dump(symmetric_data()), encoding="utf-8")
    assert load_kinematics_config(path) == parse_kinematics_config(symmetric_data())
