import time
from typing import Optional

MODE1 = 0x00
MODE2 = 0x01
LED0_ON_L = 0x06
ALL_LED_ON_L = 0xFA
PRESCALE = 0xFE

MODE1_RESTART = 0x80
MODE1_AUTO_INCREMENT = 0x20
MODE1_SLEEP = 0x10
MODE1_ALLCALL = 0x01
MODE2_OUTDRV = 0x04

FULL_OFF = 0x10
OSCILLATOR_HZ = 25_000_000


class PCA9685:
    def __init__(self, bus: int = 1, address: int = 0x40):
        from smbus2 import SMBus

        self.address = address
        self._bus: Optional[SMBus] = SMBus(bus)

    def set_frequency(self, frequency_hz: float) -> None:
        prescale = int(round(OSCILLATOR_HZ / (4096.0 * frequency_hz))) - 1
        prescale = max(3, min(255, prescale))
        self._write(MODE2, MODE2_OUTDRV)
        self._write(MODE1, MODE1_SLEEP | MODE1_ALLCALL)
        self._write(PRESCALE, prescale)
        self._write(MODE1, MODE1_AUTO_INCREMENT | MODE1_ALLCALL)
        time.sleep(0.005)
        self._write(MODE1, MODE1_RESTART | MODE1_AUTO_INCREMENT | MODE1_ALLCALL)

    def set_ticks(self, channel: int, ticks: int) -> None:
        ticks = max(0, min(4095, int(ticks)))
        self._write_block(LED0_ON_L + 4 * channel, [0, 0, ticks & 0xFF, ticks >> 8])

    def disable(self, channel: int) -> None:
        self._write_block(LED0_ON_L + 4 * channel, [0, 0, 0, FULL_OFF])

    def disable_all(self) -> None:
        self._write_block(ALL_LED_ON_L, [0, 0, 0, FULL_OFF])

    def close(self) -> None:
        if self._bus is not None:
            self._bus.close()
            self._bus = None

    def _write(self, register: int, value: int) -> None:
        self._require_bus().write_byte_data(self.address, register, value)

    def _write_block(self, register: int, values) -> None:
        self._require_bus().write_i2c_block_data(self.address, register, list(values))

    def _require_bus(self):
        if self._bus is None:
            raise OSError("PCA9685 bus is closed")
        return self._bus
