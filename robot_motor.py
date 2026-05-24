try:
    from time import sleep_ms
except ImportError:
    from time import sleep

    def sleep_ms(ms):
        sleep(ms / 1000)

from ik_math import solve_leg_ik


class ServoMotor:
    def __init__(
        self,
        bus,
        channel,
        board=0,
        min_us=600,
        center_us=1500,
        max_us=2400,
        min_degrees=-90,
        max_degrees=90,
        reversed=False,
        offset_degrees=0,
    ):
        self.bus = bus
        self.channel = channel
        self.board = board
        self.min_us = min_us
        self.center_us = center_us
        self.max_us = max_us
        self.min_degrees = min_degrees
        self.max_degrees = max_degrees
        self.reversed = reversed
        self.offset_degrees = offset_degrees
        self.current_degrees = None

    def clamp(self, degrees):
        return max(self.min_degrees, min(self.max_degrees, degrees))

    def pulse_from_degrees(self, degrees):
        degrees = self.clamp(degrees)
        if self.reversed:
            degrees = -degrees
        degrees = self.clamp(degrees + self.offset_degrees)

        if degrees >= 0:
            ratio = degrees / self.max_degrees if self.max_degrees else 0
            return self.center_us + ((self.max_us - self.center_us) * ratio)

        ratio = abs(degrees / self.min_degrees) if self.min_degrees else 0
        return self.center_us - ((self.center_us - self.min_us) * ratio)

    def write_degrees_now(self, degrees):
        degrees = self.clamp(degrees)
        self.bus.set_servo_us(self.channel, self.pulse_from_degrees(degrees), self.board)
        self.current_degrees = degrees

    def set_degrees(self, degrees, dps=None, step_degrees=1):
        degrees = self.clamp(degrees)

        if dps is None or dps <= 0 or self.current_degrees is None:
            self.write_degrees_now(degrees)
            return

        current = self.current_degrees
        direction = 1 if degrees > current else -1
        step = abs(step_degrees) * direction
        delay_ms = max(1, int((abs(step_degrees) / dps) * 1000))

        while (direction == 1 and current < degrees) or (direction == -1 and current > degrees):
            current += step
            current = min(current, degrees) if direction == 1 else max(current, degrees)
            self.bus.set_servo_us(self.channel, self.pulse_from_degrees(current), self.board)
            self.current_degrees = current
            sleep_ms(delay_ms)

    def set_position(self, position, dps=None):
        position = max(-1, min(1, position))
        degrees = position * self.max_degrees if position >= 0 else abs(position) * self.min_degrees
        self.set_degrees(degrees, dps=dps)

    def center(self, dps=None):
        self.set_position(0, dps=dps)

    def release(self):
        self.bus.release_servo(self.channel, self.board)
        self.current_degrees = None


class RobotLeg:
    JOINT_NAMES = ("coxa", "femur", "tibia")

    def __init__(
        self,
        motors,
        geometry,
        knee_direction=-1,
        joint_offsets=(0, 0, 0),
        joint_signs=(1, 1, 1),
    ):
        self.motors = motors
        self.geometry = geometry
        self.knee_direction = knee_direction
        self.joint_offsets = joint_offsets
        self.joint_signs = joint_signs
        self.current_xyz = None

    @classmethod
    def from_config(cls, bus, config):
        board = config.get("board", 0)
        channels = config["channels"]
        reversed_flags = config.get("servo_reversed", (False, False, False))
        offsets = config.get("servo_offsets", (0, 0, 0))

        motors = []
        for index in range(3):
            motors.append(ServoMotor(
                bus,
                channel=channels[index],
                board=board,
                reversed=reversed_flags[index],
                offset_degrees=offsets[index],
            ))

        return cls(
            motors,
            geometry=config["geometry"],
            knee_direction=config.get("knee_direction", -1),
            joint_offsets=config.get("joint_offsets", (0, 0, 0)),
            joint_signs=config.get("joint_signs", (1, 1, 1)),
        )

    def center_all(self, dps=None):
        for motor in self.motors:
            motor.center(dps=dps)

    def set_degrees(self, degrees, dps=None):
        self.validate_degrees(degrees)
        if dps is None or dps <= 0:
            self.write_degrees_now(degrees)
            return

        for index in range(3):
            self.motors[index].set_degrees(degrees[index], dps=dps)

    def set_positions(self, positions, dps=None):
        for index in range(3):
            self.motors[index].set_position(positions[index], dps=dps)

    def write_degrees_now(self, degrees):
        self.validate_degrees(degrees)
        pulses = []

        for index in range(3):
            motor = self.motors[index]
            degree = motor.clamp(degrees[index])
            pulses.append((motor, degree, motor.pulse_from_degrees(degree)))

        for motor, degree, pulse_us in pulses:
            motor.bus.set_servo_us(motor.channel, pulse_us, motor.board)
            motor.current_degrees = degree

    def raw_ik_degrees(self, x, y, z):
        return solve_leg_ik(x, y, z, self.geometry, self.knee_direction).degrees()

    def ik_degrees(self, x, y, z):
        raw = self.raw_ik_degrees(x, y, z)
        return tuple(
            self.joint_offsets[index] + (self.joint_signs[index] * raw[index])
            for index in range(3)
        )

    def validate_degrees(self, degrees):
        for index in range(3):
            motor = self.motors[index]
            degree = degrees[index]
            if degree < motor.min_degrees or degree > motor.max_degrees:
                raise ValueError("{} angle outside servo range: {}".format(self.JOINT_NAMES[index], degree))

    def validate_xyz(self, x, y, z):
        self.validate_degrees(self.ik_degrees(x, y, z))

    def move_to_xyz(self, x, y, z, dps=None):
        degrees = self.ik_degrees(x, y, z)
        self.set_degrees(degrees, dps=dps)
        self.current_xyz = (x, y, z)

    def move_line_xyz(self, start_xyz, end_xyz, steps=20, step_delay_ms=30):
        if steps < 1:
            raise ValueError("steps must be 1 or more")

        planned = []
        for step in range(steps + 1):
            t = step / steps
            xyz = (
                start_xyz[0] + ((end_xyz[0] - start_xyz[0]) * t),
                start_xyz[1] + ((end_xyz[1] - start_xyz[1]) * t),
                start_xyz[2] + ((end_xyz[2] - start_xyz[2]) * t),
            )
            degrees = self.ik_degrees(xyz[0], xyz[1], xyz[2])
            self.validate_degrees(degrees)
            planned.append((xyz, degrees))

        for xyz, degrees in planned:
            self.set_degrees(degrees)
            self.current_xyz = xyz
            sleep_ms(step_delay_ms)

    def line_to_xyz(self, x, y, z, steps=20, step_delay_ms=30):
        if self.current_xyz is None:
            raise RuntimeError("Move to a known XYZ first")

        self.move_line_xyz(self.current_xyz, (x, y, z), steps, step_delay_ms)

    def release_all(self):
        for motor in self.motors:
            motor.release()
