import math
import struct

import pytest
from rover_hardware.mpu6050 import ACCEL_RANGES, GYRO_RANGES, Mpu6050, decode_block


def test_decode_block_units():
    raw = struct.pack('>7h', 0, 0, 8192, 0, 0, 0, 6550)      # +1 g on z (+-4 g), 100 deg/s z (+-500)
    accel, gyro, temp = decode_block(raw, ACCEL_RANGES[4][1], GYRO_RANGES[500][1])
    assert accel[2] == pytest.approx(9.80665)
    assert gyro[2] == pytest.approx(math.radians(100.0))
    assert temp == pytest.approx(36.53)


class FakeBus:
    def __init__(self, _bus):
        self.writes = {}

    def read_byte_data(self, addr, reg):
        return 0x68

    def write_byte_data(self, addr, reg, val):
        self.writes[reg] = val

    def read_i2c_block_data(self, addr, reg, n):
        return list(struct.pack('>7h', 0, 0, 8192, 0, 0, 0, 0))

    def close(self):
        pass


def test_init_configures_ranges():
    imu = Mpu6050(accel_range_g=4, gyro_range_dps=500, dlpf_hz=44, bus_factory=FakeBus)
    assert imu.init() == 0x68
    assert imu.bus.writes[0x1B] == 0x08 and imu.bus.writes[0x1C] == 0x08 and imu.bus.writes[0x1A] == 3
    accel, _, _ = imu.read()
    assert accel[2] == pytest.approx(9.80665)


def test_bad_range():
    with pytest.raises(ValueError):
        Mpu6050(accel_range_g=3, bus_factory=FakeBus)
