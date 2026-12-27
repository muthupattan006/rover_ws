"""MPU6050 register access and unit conversion (pure, unit-tested parts).

The MPU6050 has NO magnetometer, so it can never provide compass data
(CAC rule). It gives angular rate and acceleration only. This driver
publishes no orientation (orientation_covariance[0] = -1).
"""
import math
import struct

ADDRESS = 0x68
REG_SMPLRT_DIV = 0x19
REG_CONFIG = 0x1A
REG_GYRO_CONFIG = 0x1B
REG_ACCEL_CONFIG = 0x1C
REG_ACCEL_XOUT_H = 0x3B
REG_PWR_MGMT_1 = 0x6B
REG_WHO_AM_I = 0x75

G = 9.80665
ACCEL_RANGES = {2: (0x00, 16384.0), 4: (0x08, 8192.0), 8: (0x10, 4096.0), 16: (0x18, 2048.0)}
GYRO_RANGES = {250: (0x00, 131.0), 500: (0x08, 65.5), 1000: (0x10, 32.8), 2000: (0x18, 16.4)}
DLPF = {260: 0, 184: 1, 94: 2, 44: 3, 21: 4, 10: 5, 5: 6}


def decode_block(data, accel_lsb, gyro_lsb):
    """14 raw bytes from 0x3B -> (accel m/s^2 xyz, gyro rad/s xyz, temp C)."""
    ax, ay, az, t, gx, gy, gz = struct.unpack('>7h', bytes(data[:14]))
    accel = tuple(v / accel_lsb * G for v in (ax, ay, az))
    gyro = tuple(math.radians(v / gyro_lsb) for v in (gx, gy, gz))
    return accel, gyro, t / 340.0 + 36.53


class Mpu6050:
    """Minimal I2C driver (smbus2 or smbus)."""

    def __init__(self, bus=1, address=ADDRESS, accel_range_g=4, gyro_range_dps=500, dlpf_hz=44,
                 bus_factory=None):
        if accel_range_g not in ACCEL_RANGES or gyro_range_dps not in GYRO_RANGES:
            raise ValueError('unsupported range')
        if dlpf_hz not in DLPF:
            raise ValueError('dlpf_hz must be one of %s' % sorted(DLPF))
        self.address = address
        self.accel_cfg, self.accel_lsb = ACCEL_RANGES[accel_range_g]
        self.gyro_cfg, self.gyro_lsb = GYRO_RANGES[gyro_range_dps]
        self.dlpf = DLPF[dlpf_hz]
        if bus_factory is None:
            try:
                from smbus2 import SMBus
            except ImportError:
                from smbus import SMBus
            bus_factory = SMBus
        self.bus = bus_factory(bus)

    def init(self):
        who = self.bus.read_byte_data(self.address, REG_WHO_AM_I)
        self.bus.write_byte_data(self.address, REG_PWR_MGMT_1, 0x01)   # wake, PLL with X gyro
        self.bus.write_byte_data(self.address, REG_CONFIG, self.dlpf)
        self.bus.write_byte_data(self.address, REG_SMPLRT_DIV, 0)
        self.bus.write_byte_data(self.address, REG_GYRO_CONFIG, self.gyro_cfg)
        self.bus.write_byte_data(self.address, REG_ACCEL_CONFIG, self.accel_cfg)
        return who

    def read(self):
        data = self.bus.read_i2c_block_data(self.address, REG_ACCEL_XOUT_H, 14)
        return decode_block(data, self.accel_lsb, self.gyro_lsb)

    def close(self):
        self.bus.close()
