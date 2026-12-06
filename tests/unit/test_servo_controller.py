import copy

import pytest

from src.hardware.servo_config import (
    DEFAULT_CONFIG_PATH,
    ServoConfigError,
    ServoSettings,
    load_servo_config,
    parse_servo_config,
)
from src.hardware.servo_controller import ServoController
from src.hardware.servo_motion import (
    angle_to_pulse_us,
    clamp_offset,
    clamp_offsets,
    offset_to_angle,
    offset_to_ticks,
    pulse_to_ticks,
    step_all,
    step_towards,
)


def config_data():
    return {
        "i2c_bus": 1,
        "address": 0x40,
        "pwm_frequency_hz": 50,
        "update_rate_hz": 100,
        "max_speed_deg_s": 100,
        "servos": [
            {
                "name": f"servo_{index}",
                "channel": index,
                "neutral_deg": 90,
                "direction": 1,
                "min_pulse_us": 500,
                "max_pulse_us": 2500,
                "max_offset_deg": 30,
            }
            for index in range(3)
        ],
    }


def settings(**changes):
    values = dict(
        name="servo",
        channel=0,
        neutral_deg=90.0,
        direction=1,
        min_pulse_us=500.0,
        max_pulse_us=2500.0,
        max_offset_deg=30.0,
    )
    values.update(changes)
    return ServoSettings(**values)


class FakeDriver:
    def __init__(self, fail_on_frequency=False):
        self.fail_on_frequency = fail_on_frequency
        self.fail_writes = False
        self.ticks = {}
        self.writes = []
        self.disabled = False
        self.closed = False

    def set_frequency(self, frequency_hz):
        if self.fail_on_frequency:
            raise OSError("no device")
        self.frequency = frequency_hz

    def set_ticks(self, channel, ticks):
        if self.fail_writes:
            raise OSError("bus error")
        self.ticks[channel] = ticks
        self.writes.append((channel, ticks))

    def disable_all(self):
        self.disabled = True

    def close(self):
        self.closed = True


class FakeFactory:
    def __init__(self, fail=False, fail_on_frequency=False):
        self.fail = fail
        self.fail_on_frequency = fail_on_frequency
        self.drivers = []

    def __call__(self, bus, address):
        if self.fail:
            raise OSError("no I2C bus")
        driver = FakeDriver(self.fail_on_frequency)
        self.drivers.append(driver)
        return driver


def make_controller(factory=None):
    factory = factory or FakeFactory()
    return ServoController(parse_servo_config(config_data()), factory), factory


def test_default_config_loads():
    config = load_servo_config(DEFAULT_CONFIG_PATH)
    assert len(config.servos) == 3
    assert config.address == 0x40


def test_clamp_offset_limits_both_directions():
    s = settings(max_offset_deg=30)
    assert clamp_offset(s, 10) == 10
    assert clamp_offset(s, 45) == 30
    assert clamp_offset(s, -45) == -30


def test_clamp_offset_rejects_nan():
    with pytest.raises(ValueError):
        clamp_offset(settings(), float("nan"))


def test_clamp_offsets_checks_count():
    with pytest.raises(ValueError, match="expected 3"):
        clamp_offsets([settings()] * 3, [0.0, 0.0])


def test_independent_limits_per_servo():
    servos = [settings(max_offset_deg=10), settings(max_offset_deg=20), settings(max_offset_deg=30)]
    assert clamp_offsets(servos, [50, 50, -50]) == (10, 20, -30)


def test_step_towards_is_rate_limited():
    assert step_towards(0.0, 10.0, 3.0) == 3.0
    assert step_towards(0.0, -10.0, 3.0) == -3.0
    assert step_towards(9.0, 10.0, 3.0) == 10.0
    assert step_all((0.0, 5.0, 0.0), (10.0, 5.0, -1.0), 2.0) == (2.0, 5.0, -1.0)


def test_step_towards_rejects_negative_step():
    with pytest.raises(ValueError):
        step_towards(0.0, 1.0, -1.0)


def test_direction_flips_servo_angle():
    assert offset_to_angle(settings(direction=1), 10) == 100
    assert offset_to_angle(settings(direction=-1), 10) == 80


def test_offset_to_angle_respects_limit():
    assert offset_to_angle(settings(max_offset_deg=30), 90) == 120


def test_pulse_mapping():
    s = settings(min_pulse_us=500, max_pulse_us=2500)
    assert angle_to_pulse_us(s, 0) == 500
    assert angle_to_pulse_us(s, 90) == 1500
    assert angle_to_pulse_us(s, 180) == 2500
    assert pulse_to_ticks(1500, 50) == 307
    assert offset_to_ticks(s, 0, 50) == 307


def test_neutral_uses_configured_angle():
    s = settings(neutral_deg=80, min_pulse_us=500, max_pulse_us=2500)
    assert offset_to_ticks(s, 0, 50) == pulse_to_ticks(500 + 2000 * 80 / 180, 50)


def test_controller_clamps_targets():
    controller, _ = make_controller()
    assert controller.set_targets([50, -50, 10]) == (30, -30, 10)
    assert controller.set_target(2, 99) == 30
    assert controller.targets == (30, -30, 30)


def test_controller_moves_smoothly():
    controller, factory = make_controller()
    controller._connect()
    controller.set_targets([30, -30, 0])
    assert controller.update(0.1) == (10, -10, 0)
    assert controller.update(0.1) == (20, -20, 0)
    assert controller.update(1.0) == (30, -30, 0)
    driver = factory.drivers[0]
    assert driver.ticks[0] == offset_to_ticks(controller.config.servos[0], 30, 50)


def test_controller_writes_only_changed_channels():
    controller, factory = make_controller()
    controller._connect()
    controller.update(0.01)
    driver = factory.drivers[0]
    first = len(driver.writes)
    controller.update(0.01)
    assert len(driver.writes) == first
    controller.set_target(1, 5)
    controller.update(1.0)
    assert driver.writes[first:] == [(1, driver.ticks[1])]


def test_stop_moves_to_neutral_and_disables_pwm():
    controller, factory = make_controller()
    controller.start()
    controller.set_targets([20, 20, 20])
    controller._positions = (20.0, 20.0, 20.0)
    controller.stop()
    driver = factory.drivers[0]
    neutral = offset_to_ticks(controller.config.servos[0], 0, 50)
    assert controller.positions == (0, 0, 0)
    assert all(driver.ticks[channel] == neutral for channel in range(3))
    assert driver.disabled
    assert driver.closed
    assert not controller.connected


def test_missing_hardware_does_not_crash():
    controller, _ = make_controller(FakeFactory(fail=True))
    controller.start()
    assert not controller.connected
    controller.set_targets([10, 10, 10])
    controller.stop()


def test_failed_initialization_closes_driver():
    factory = FakeFactory(fail_on_frequency=True)
    controller, _ = make_controller(factory)
    controller.start()
    assert not controller.connected
    assert factory.drivers[0].closed
    controller.stop()


def test_write_error_disconnects_without_crashing():
    controller, factory = make_controller()
    controller._connect()
    factory.drivers[0].fail_writes = True
    controller.set_targets([10, 0, 0])
    controller.update(1.0)
    assert not controller.connected
    controller._connect()
    controller.update(1.0)
    assert factory.drivers[1].ticks[0] == offset_to_ticks(controller.config.servos[0], 10, 50)


@pytest.mark.parametrize(
    "change, message",
    [
        (lambda d: d.pop("address"), "address"),
        (lambda d: d.update(pwm_frequency_hz=5000), "pwm_frequency_hz"),
        (lambda d: d.update(max_speed_deg_s=0), "max_speed_deg_s"),
        (lambda d: d["servos"].pop(), "exactly 3"),
        (lambda d: d["servos"][0].update(direction=2), r"servos\[0\].direction"),
        (lambda d: d["servos"][1].update(channel=0), "channels must be unique"),
        (lambda d: d["servos"][1].update(channel=16), r"servos\[1\].channel"),
        (lambda d: d["servos"][2].update(min_pulse_us=3000), "pulses"),
        (lambda d: d["servos"][2].update(neutral_deg=170), "within 0-180"),
        (lambda d: d["servos"][0].update(max_offset_deg=-1), "max_offset_deg"),
    ],
)
def test_invalid_config_is_rejected(change, message):
    data = copy.deepcopy(config_data())
    change(data)
    with pytest.raises(ServoConfigError, match=message):
        parse_servo_config(data)


def test_missing_file_is_reported(tmp_path):
    with pytest.raises(ServoConfigError, match="not found"):
        load_servo_config(tmp_path / "missing.yaml")
