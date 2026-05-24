from machine import I2C, Pin
from time import sleep_ms


class PCA9685:
    MODE1 = 0x00
    MODE2 = 0x01
    PRESCALE = 0xFE
    LED0_ON_L = 0x06

    def __init__(self, i2c, address, frequency=50):
        self.i2c = i2c
        self.address = address
        self.frequency = frequency

        self._write_u8(self.MODE1, 0x00)
        self._write_u8(self.MODE2, 0x04)
        sleep_ms(10)
        self.set_pwm_frequency(frequency)

    def _read_u8(self, register):
        return self.i2c.readfrom_mem(self.address, register, 1)[0]

    def _write_u8(self, register, value):
        self.i2c.writeto_mem(self.address, register, bytes([value & 0xFF]))

    def set_pwm_frequency(self, frequency):
        self.frequency = frequency
        prescale = int((25000000.0 / (4096 * frequency)) - 1 + 0.5)

        old_mode = self._read_u8(self.MODE1)
        self._write_u8(self.MODE1, (old_mode & 0x7F) | 0x10)
        self._write_u8(self.PRESCALE, prescale)
        self._write_u8(self.MODE1, old_mode)
        sleep_ms(5)
        self._write_u8(self.MODE1, old_mode | 0xA0)

    def set_pwm(self, channel, on_tick, off_tick):
        if channel < 0 or channel > 15:
            raise ValueError("PCA9685 channel must be 0..15")

        register = self.LED0_ON_L + (4 * channel)
        data = bytes([
            on_tick & 0xFF,
            (on_tick >> 8) & 0x0F,
            off_tick & 0xFF,
            (off_tick >> 8) & 0x0F,
        ])
        self.i2c.writeto_mem(self.address, register, data)

    def set_pwm_us(self, channel, pulse_us):
        period_us = 1000000.0 / self.frequency
        off_tick = int((pulse_us * 4096.0 / period_us) + 0.5)
        off_tick = max(0, min(4095, off_tick))
        self.set_pwm(channel, 0, off_tick)

    def release(self, channel):
        self.set_pwm(channel, 0, 0)


class I2CBus:
    def __init__(
        self,
        i2c_id=0,
        sda_pin=0,
        scl_pin=1,
        i2c_freq=400000,
        pca_freq=50,
        expected_pca_addresses=(0x40, 0x41),
    ):
        self.i2c = I2C(i2c_id, sda=Pin(sda_pin), scl=Pin(scl_pin), freq=i2c_freq)
        self.pca_freq = pca_freq
        self.expected_pca_addresses = expected_pca_addresses
        self.devices = self.i2c.scan()
        self.boards = self._detect_boards()

    def _detect_boards(self):
        devices = set(self.devices)
        boards = []

        if self.expected_pca_addresses is None:
            addresses = [address for address in devices if 0x40 <= address <= 0x7F and address != 0x70]
        else:
            addresses = [address for address in self.expected_pca_addresses if address in devices]

        for address in addresses:
            boards.append(PCA9685(self.i2c, address, self.pca_freq))

        return boards

    def board(self, index=0):
        if index < 0 or index >= len(self.boards):
            raise RuntimeError("PCA9685 board {} was not detected".format(index))
        return self.boards[index]

    def set_servo_us(self, channel, pulse_us, board=0):
        self.board(board).set_pwm_us(channel, pulse_us)

    def release_servo(self, channel, board=0):
        self.board(board).release(channel)
