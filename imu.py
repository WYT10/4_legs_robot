try:
    from machine import Pin, SoftI2C
except ImportError:
    Pin = None
    SoftI2C = None

try:
    from time import sleep_ms
except ImportError:
    from time import sleep

    def sleep_ms(ms):
        sleep(ms / 1000)


class MPU6050:
    PWR_MGMT_1 = 0x6B
    SMPLRT_DIV = 0x19
    CONFIG = 0x1A
    GYRO_CONFIG = 0x1B
    ACCEL_CONFIG = 0x1C
    ACCEL_XOUT_H = 0x3B
    WHO_AM_I = 0x75

    ACCEL_SCALE = 16384.0
    GYRO_SCALE = 131.0

    def __init__(
        self,
        sda_pin=20,
        scl_pin=21,
        i2c_freq=400000,
        address=0x68,
        accel_signs=(1, 1, 1),
        gyro_signs=(1, 1, 1),
    ):
        if SoftI2C is None:
            raise RuntimeError("SoftI2C is not available")

        self.address = address
        self.i2c = SoftI2C(sda=Pin(sda_pin), scl=Pin(scl_pin), freq=i2c_freq)
        self.gyro_offset = (0, 0, 0)
        self.accel_offset = (0, 0, 0)
        self.accel_signs = accel_signs
        self.gyro_signs = gyro_signs
        self.calibrated = False

        if address not in self.i2c.scan():
            raise RuntimeError("MPU6050 not found at 0x{:02x}".format(address))

        self.wake()
        self.who_am_i()

    def write_u8(self, register, value):
        last_error = None
        for _ in range(3):
            try:
                self.i2c.writeto_mem(self.address, register, bytes([value & 0xFF]))
                return
            except OSError as error:
                last_error = error
                sleep_ms(10)
        raise last_error

    def read_bytes(self, register, count):
        last_error = None
        for _ in range(3):
            try:
                return self.i2c.readfrom_mem(self.address, register, count)
            except OSError as error:
                last_error = error
                sleep_ms(10)
        raise last_error

    def wake(self):
        self.write_u8(self.PWR_MGMT_1, 0x00)
        sleep_ms(200)
        self.write_u8(self.SMPLRT_DIV, 0x07)
        self.write_u8(self.CONFIG, 0x03)
        self.write_u8(self.GYRO_CONFIG, 0x00)
        self.write_u8(self.ACCEL_CONFIG, 0x00)
        sleep_ms(50)

    def who_am_i(self):
        return self.read_bytes(self.WHO_AM_I, 1)[0]

    def signed_word(self, high, low):
        value = (high << 8) | low
        if value & 0x8000:
            value -= 65536
        return value

    def raw_reading(self):
        data = self.read_bytes(self.ACCEL_XOUT_H, 14)
        ax = self.signed_word(data[0], data[1])
        ay = self.signed_word(data[2], data[3])
        az = self.signed_word(data[4], data[5])
        temp = self.signed_word(data[6], data[7])
        gx = self.signed_word(data[8], data[9])
        gy = self.signed_word(data[10], data[11])
        gz = self.signed_word(data[12], data[13])
        return (ax, ay, az), (gx, gy, gz), temp

    def scaled_accel(self, raw):
        return tuple(value / self.ACCEL_SCALE for value in raw)

    def scaled_gyro(self, raw):
        return tuple(value / self.GYRO_SCALE for value in raw)

    def apply_signs(self, values, signs):
        return tuple(values[index] * signs[index] for index in range(3))

    def calibrate(self, samples=500, duration_ms=1000):
        accel_sum = [0, 0, 0]
        gyro_sum = [0, 0, 0]
        delay_ms = max(1, duration_ms // max(1, samples))

        print("MPU6050 calibration: keep robot still")
        for _ in range(samples):
            accel, gyro, _ = self.raw_reading()
            for index in range(3):
                accel_sum[index] += accel[index]
                gyro_sum[index] += gyro[index]
            sleep_ms(delay_ms)

        self.accel_offset = tuple(value / samples for value in accel_sum)
        self.gyro_offset = tuple(value / samples for value in gyro_sum)
        self.calibrated = True
        print("MPU6050 calibration done")

    def read(self):
        accel_raw, gyro_raw, temp_raw = self.raw_reading()
        accel_g = self.apply_signs(self.scaled_accel(accel_raw), self.accel_signs)
        gyro_dps = tuple(
            ((gyro_raw[index] - self.gyro_offset[index]) / self.GYRO_SCALE) * self.gyro_signs[index]
            for index in range(3)
        )
        temp_c = (temp_raw / 340.0) + 36.53

        return {
            "available": True,
            "calibrated": self.calibrated,
            "address": self.address,
            "accel_g": accel_g,
            "gyro_dps": gyro_dps,
            "temp_c": temp_c,
        }
