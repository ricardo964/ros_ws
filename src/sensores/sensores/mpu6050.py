"""Minimal MPU-6050 I2C driver (accelerometer + gyroscope)."""

import math
import struct

from smbus2 import SMBus

GRAVITY = 9.80665  # m/s^2

REG_SMPLRT_DIV = 0x19
REG_CONFIG = 0x1A
REG_GYRO_CONFIG = 0x1B
REG_ACCEL_CONFIG = 0x1C
REG_ACCEL_XOUT_H = 0x3B
REG_PWR_MGMT_1 = 0x6B
REG_WHO_AM_I = 0x75

# full-scale range -> (register bits, LSB per unit)
ACCEL_RANGES_G = {2: (0x00, 16384.0), 4: (0x08, 8192.0), 8: (0x10, 4096.0), 16: (0x18, 2048.0)}
GYRO_RANGES_DPS = {250: (0x00, 131.0), 500: (0x08, 65.5), 1000: (0x10, 32.8), 2000: (0x18, 16.4)}
# digital low-pass filter (CONFIG.DLPF_CFG) by accelerometer bandwidth in Hz
DLPF_BANDWIDTHS_HZ = {260: 0, 184: 1, 94: 2, 44: 3, 21: 4, 10: 5, 5: 6}


def parse_sample(data, accel_lsb_per_g: float, gyro_lsb_per_dps: float):
    """14 bytes from ACCEL_XOUT_H -> (acc m/s^2, gyro rad/s, temperature °C), sensor axes."""
    ax, ay, az, temp, gx, gy, gz = struct.unpack(">7h", bytes(data))
    acc = tuple(v / accel_lsb_per_g * GRAVITY for v in (ax, ay, az))
    gyro = tuple(math.radians(v / gyro_lsb_per_dps) for v in (gx, gy, gz))
    return acc, gyro, temp / 340.0 + 36.53


class MPU6050:
    def __init__(self, bus: int = 1, address: int = 0x68, accel_range_g: int = 4,
                 gyro_range_dps: int = 500, dlpf_hz: int = 44, sample_rate_hz: int = 200):
        if accel_range_g not in ACCEL_RANGES_G:
            raise ValueError(f"accel_range_g must be one of {sorted(ACCEL_RANGES_G)}")
        if gyro_range_dps not in GYRO_RANGES_DPS:
            raise ValueError(f"gyro_range_dps must be one of {sorted(GYRO_RANGES_DPS)}")
        if dlpf_hz not in DLPF_BANDWIDTHS_HZ:
            raise ValueError(f"dlpf_hz must be one of {sorted(DLPF_BANDWIDTHS_HZ)}")
        self.address = address
        self.bus = SMBus(bus)
        accel_bits, self.accel_lsb_per_g = ACCEL_RANGES_G[accel_range_g]
        gyro_bits, self.gyro_lsb_per_dps = GYRO_RANGES_DPS[gyro_range_dps]

        self.who_am_i = self.bus.read_byte_data(address, REG_WHO_AM_I)
        self.bus.write_byte_data(address, REG_PWR_MGMT_1, 0x01)  # wake up, clock = gyro X PLL
        self.bus.write_byte_data(address, REG_CONFIG, DLPF_BANDWIDTHS_HZ[dlpf_hz])
        # with the DLPF on, the internal rate is 1 kHz / (1 + SMPLRT_DIV)
        divider = max(0, min(255, round(1000 / sample_rate_hz) - 1))
        self.bus.write_byte_data(address, REG_SMPLRT_DIV, divider)
        self.bus.write_byte_data(address, REG_ACCEL_CONFIG, accel_bits)
        self.bus.write_byte_data(address, REG_GYRO_CONFIG, gyro_bits)

    def read(self):
        """(acc m/s^2, gyro rad/s, temperature °C) in the sensor's own axes."""
        data = self.bus.read_i2c_block_data(self.address, REG_ACCEL_XOUT_H, 14)
        return parse_sample(data, self.accel_lsb_per_g, self.gyro_lsb_per_dps)

    def close(self):
        self.bus.close()
