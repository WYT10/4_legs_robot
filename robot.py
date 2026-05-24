from time import sleep

from config import (
    BOOT_CENTER_CONFIG,
    CRAWL_CONFIG,
    DEFAULT_DEBUG_LEG,
    I2C_CONFIG,
    INSTALLED_LEGS,
    LEG_CONFIGS,
    STAND_CONFIG,
    STARTUP_CONFIG,
    WEB_CONFIG,
)
from gait import CrawlGait
from i2c_bus import I2CBus
from ik_math import forward_kinematics, is_reachable, within_servo_limits
from robot_motor import RobotLeg


class Robot:
    def __init__(self):
        self.bus = None
        self.legs = {}
        self.gait = None
        self.selected_leg_name = DEFAULT_DEBUG_LEG

    def setup(self):
        if self.ready():
            print("Robot already ready")
            return

        self.bus = I2CBus(**I2C_CONFIG)
        self.print_i2c_status()
        self.require_boards()
        self.validate_config()
        self.build_legs()
        self.select_leg(DEFAULT_DEBUG_LEG)
        self.gait = CrawlGait(self.legs, LEG_CONFIGS, CRAWL_CONFIG)

    def startup(self):
        self.setup()

        if STARTUP_CONFIG["center_all_channels"]:
            self.center_all_channels()

        if STARTUP_CONFIG["center_installed_legs"]:
            self.center_legs()

        if STARTUP_CONFIG["center_all_channels"] or STARTUP_CONFIG["center_installed_legs"]:
            sleep(STARTUP_CONFIG["center_delay_s"])

        if STARTUP_CONFIG["stand_on_boot"]:
            self.move_all_xyz(*STARTUP_CONFIG["stand_xyz"])

        if WEB_CONFIG["enabled"] and WEB_CONFIG["auto_start"]:
            self.start_web()

    def ready(self):
        return self.bus is not None and bool(self.legs) and self.gait is not None

    def require_ready(self):
        if not self.ready():
            raise RuntimeError("Robot is not ready. Run robot.setup() first.")

    def require_boards(self):
        if not self.bus.boards:
            raise RuntimeError("No PCA9685 board found. Check SDA/SCL, power, ground, and address pins.")

    def print_i2c_status(self):
        print("I2C devices:", [hex(address) for address in self.bus.devices])
        print("PCA9685 boards:", [hex(board.address) for board in self.bus.boards])

    def validate_config(self):
        used_channels = {}

        for name in INSTALLED_LEGS:
            if name not in LEG_CONFIGS:
                raise RuntimeError("Installed leg missing from LEG_CONFIGS: {}".format(name))
            if name not in STAND_CONFIG:
                raise RuntimeError("Installed leg missing from STAND_CONFIG: {}".format(name))

            config = LEG_CONFIGS[name]
            channels = config["channels"]
            if len(channels) != 3:
                raise RuntimeError("{} must have exactly 3 channels".format(name))

            for channel in channels:
                key = (config.get("board", 0), channel)
                if key in used_channels:
                    raise RuntimeError("{} and {} share board/channel {}".format(name, used_channels[key], key))
                used_channels[key] = name

            phase_offset = config.get("phase_offset", 0)
            if phase_offset < 0 or phase_offset >= 1:
                raise RuntimeError("{} phase_offset must be >= 0 and < 1".format(name))

    def build_legs(self):
        self.legs = {}
        for name in INSTALLED_LEGS:
            self.legs[name] = RobotLeg.from_config(self.bus, LEG_CONFIGS[name])

    def center_all_channels(self):
        pulse_us = BOOT_CENTER_CONFIG["pulse_us"]
        channel_count = BOOT_CENTER_CONFIG["channel_count"]

        for board_index in range(len(self.bus.boards)):
            for channel in range(channel_count):
                self.bus.set_servo_us(channel, pulse_us, board=board_index)

        print("Centered all PCA channels at", pulse_us, "us")

    def center_legs(self, dps=None):
        self.require_ready()

        for leg in self.legs.values():
            leg.center_all(dps=dps)

        print("Centered installed leg servos")

    def select_leg(self, name):
        if name not in self.legs:
            raise RuntimeError("Unknown leg: {}".format(name))

        self.selected_leg_name = name
        print("Selected leg:", name)

    def selected_leg(self):
        self.require_ready()
        return self.legs[self.selected_leg_name]

    def selected_config(self):
        return LEG_CONFIGS[self.selected_leg_name]

    def leg_config(self, name):
        return LEG_CONFIGS[name]

    def move_leg_xyz(self, name, x, y, z, dps=None):
        self.require_ready()
        self.legs[name].move_to_xyz(x, y, z, dps=dps)

    def move_selected_xyz(self, x, y, z, dps=None):
        self.move_leg_xyz(self.selected_leg_name, x, y, z, dps=dps)

    def move_all_xyz(self, x, y, z, dps=None):
        self.require_ready()

        for name in INSTALLED_LEGS:
            self.legs[name].validate_xyz(x, y, z)

        for name in INSTALLED_LEGS:
            print("Move", name, "to", (x, y, z))
            self.legs[name].move_to_xyz(x, y, z, dps=dps)

    def move_all_to_xyz(self, x, y, z, dps=None):
        self.move_all_xyz(x, y, z, dps=dps)

    def stand_leg(self, name=None):
        self.require_ready()
        name = name or self.selected_leg_name
        self.move_leg_xyz(name, *STAND_CONFIG[name])

    def stand_all(self):
        self.require_ready()

        for name in INSTALLED_LEGS:
            self.legs[name].validate_xyz(*STAND_CONFIG[name])

        for name in INSTALLED_LEGS:
            self.stand_leg(name)

    def set_stand_xyz(self, name, x, y, z, move_now=True):
        self.require_ready()
        if name not in self.legs:
            raise RuntimeError("Unknown leg: {}".format(name))

        STAND_CONFIG[name] = (x, y, z)
        if move_now:
            self.move_leg_xyz(name, x, y, z)

    def show_ik(self, x, y, z, name=None):
        self.require_ready()
        name = name or self.selected_leg_name
        leg = self.legs[name]
        geometry = LEG_CONFIGS[name]["geometry"]
        reachable = is_reachable(x, y, z, geometry)

        print("leg:", name)
        print("target:", (x, y, z))
        print("reachable:", reachable)
        if not reachable:
            return

        raw = leg.raw_ik_degrees(x, y, z)
        servo = leg.ik_degrees(x, y, z)
        print("raw degrees:", raw)
        print("within +/-90:", within_servo_limits(*raw))
        print("servo degrees:", servo)
        print("fk:", forward_kinematics(raw[0], raw[1], raw[2], geometry))

    def motor_sign_test(self, motor_index=None):
        from config import TEST_CONFIG

        self.require_ready()
        indexes = range(3) if motor_index is None else (motor_index,)
        leg = self.selected_leg()
        dps = TEST_CONFIG["sign_test_dps"]

        for index in indexes:
            print("Testing motor", index)
            leg.center_all(dps=dps)
            sleep(1)
            leg.motors[index].set_position(-1, dps=dps)
            sleep(1)
            leg.motors[index].set_position(0, dps=dps)
            sleep(1)
            leg.motors[index].set_position(1, dps=dps)
            sleep(1)
            leg.motors[index].set_position(0, dps=dps)
            sleep(1)

    def crawl_home(self):
        self.require_ready()
        self.gait.home_all()

    def default_walk_delta(self):
        return lambda name: self.gait.walk_delta(name, CRAWL_CONFIG["stride_x"], 0)

    def crawl_swing(self, name=None):
        self.require_ready()
        self.gait.crawl_phase(name or self.selected_leg_name, self.default_walk_delta())

    def crawl_step(self, name=None):
        self.require_ready()
        self.gait.crawl_phase(name or self.selected_leg_name, self.default_walk_delta())

    def crawl_cycle(self, cycles=1):
        self.require_ready()
        self.gait.crawl_cycle(cycles)

    def walk_cycle(self, cycles=1, stride_mm=10, heading_deg=0):
        self.require_ready()
        self.gait.walk_cycle(cycles=cycles, stride_mm=stride_mm, heading_deg=heading_deg)

    def turn_cycle(self, cycles=1, turn_stride_mm=8):
        self.require_ready()
        self.gait.turn_cycle(cycles=cycles, turn_stride_mm=turn_stride_mm)

    def phased_walk_cycle(self, cycles=1, stride_mm=10, heading_deg=0):
        self.require_ready()
        self.gait.phased_walk_cycle(cycles=cycles, stride_mm=stride_mm, heading_deg=heading_deg)

    def phased_turn_cycle(self, cycles=1, turn_stride_mm=8):
        self.require_ready()
        self.gait.phased_turn_cycle(cycles=cycles, turn_stride_mm=turn_stride_mm)

    def phased_move_cycle(self, cycles=1, stride_mm=5, heading_deg=0, turn_stride_mm=0):
        self.require_ready()
        self.gait.phased_move_cycle(
            cycles=cycles,
            stride_mm=stride_mm,
            heading_deg=heading_deg,
            turn_stride_mm=turn_stride_mm,
        )

    def status(self):
        print("ready:", self.ready())
        print("selected leg:", self.selected_leg_name)
        print("installed legs:", tuple(self.legs.keys()))
        if self.ready():
            print("gait phases:")
            self.gait.print_phases()
        if self.ready():
            for name in INSTALLED_LEGS:
                print(name, "xyz:", self.legs[name].current_xyz)

    def list_legs(self):
        for name in INSTALLED_LEGS:
            config = LEG_CONFIGS[name]
            print(
                name,
                "board", config.get("board", 0),
                "channels", config["channels"],
                "mount", config["mount_yaw_degrees"],
                "phase", config.get("phase_offset", 0),
                "offsets", config["servo_offsets"],
            )

    def start_web(self):
        self.require_ready()

        if not WEB_CONFIG["enabled"]:
            raise RuntimeError("Web controller is disabled in config.py")

        from web_controller import run_web_controller

        run_web_controller(self, WEB_CONFIG)

    def start_web_controller(self):
        self.start_web()
