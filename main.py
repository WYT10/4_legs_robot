from config import CRAWL_CONFIG, LEG_CONFIGS, STARTUP_CONFIG
from robot import Robot


DEFAULT_STRIDE_MM = CRAWL_CONFIG["stride_x"]
DEFAULT_TURN_STRIDE_MM = 10


robot = Robot()


def home():
    robot.require_ready()
    robot.gait.home_all()


def status():
    robot.status()


def web():
    robot.start_web()


def show_phases():
    robot.require_ready()
    robot.gait.print_phases()


def _set_phase_map(phase_map):
    robot.require_ready()

    for name, phase_offset in phase_map.items():
        if name not in LEG_CONFIGS:
            raise RuntimeError("Unknown leg: {}".format(name))
        if phase_offset < 0 or phase_offset >= 1:
            raise RuntimeError("phase_offset must be >= 0 and < 1")

    for name, phase_offset in phase_map.items():
        LEG_CONFIGS[name]["phase_offset"] = phase_offset

    robot.gait.leg_order = robot.gait.phase_order()
    show_phases()


def crawl_phases():
    _set_phase_map(
        {
            "front_left": 0.00,
            "rear_right": 0.25,
            "front_right": 0.50,
            "rear_left": 0.75,
        }
    )


def trot_phases():
    _set_phase_map(
        {
            "front_left": 0.00,
            "rear_right": 0.00,
            "front_right": 0.50,
            "rear_left": 0.50,
        }
    )


def set_leg_phase(name, phase_offset):
    _set_phase_map({name: phase_offset})


def set_gait(
    phase_entry_steps=None,
    phase_steps=None,
    step_delay_ms=None,
    settle_ms=None,
    swing_lift_z=None,
    support_press_z=None,
    swing_fraction=None,
    swing_lift_fraction=None,
    swing_drop_fraction=None,
):
    robot.require_ready()

    if phase_entry_steps is not None:
        CRAWL_CONFIG["phase_entry_steps"] = phase_entry_steps
    if phase_steps is not None:
        CRAWL_CONFIG["phase_steps"] = phase_steps
    if step_delay_ms is not None:
        CRAWL_CONFIG["step_delay_ms"] = step_delay_ms
    if settle_ms is not None:
        CRAWL_CONFIG["settle_ms"] = settle_ms
    if swing_lift_z is not None:
        CRAWL_CONFIG["swing_lift_z"] = swing_lift_z
    if support_press_z is not None:
        CRAWL_CONFIG["support_press_z"] = support_press_z
    if swing_fraction is not None:
        CRAWL_CONFIG["swing_fraction"] = swing_fraction
    if swing_lift_fraction is not None:
        CRAWL_CONFIG["swing_lift_fraction"] = swing_lift_fraction
    if swing_drop_fraction is not None:
        CRAWL_CONFIG["swing_drop_fraction"] = swing_drop_fraction

    print_gait()


def print_gait():
    print("phase_entry_steps:", CRAWL_CONFIG["phase_entry_steps"])
    print("phase_steps:", CRAWL_CONFIG["phase_steps"])
    print("step_delay_ms:", CRAWL_CONFIG["step_delay_ms"])
    print("settle_ms:", CRAWL_CONFIG["settle_ms"])
    print("swing_lift_z:", CRAWL_CONFIG["swing_lift_z"])
    print("support_press_z:", CRAWL_CONFIG["support_press_z"])
    print("swing_fraction:", CRAWL_CONFIG["swing_fraction"])
    print("swing_lift_fraction:", CRAWL_CONFIG["swing_lift_fraction"])
    print("swing_drop_fraction:", CRAWL_CONFIG["swing_drop_fraction"])


def move(cycles=1, stride_mm=DEFAULT_STRIDE_MM, heading_deg=0, turn_stride_mm=0):
    robot.require_ready()
    robot.gait.home_all()
    print("move cycles:", cycles)
    print("stride mm:", stride_mm)
    print("heading deg:", heading_deg)
    print("turn stride mm:", turn_stride_mm)
    robot.phased_move_cycle(
        cycles=cycles,
        stride_mm=stride_mm,
        heading_deg=heading_deg,
        turn_stride_mm=turn_stride_mm,
    )


def trot(cycles=1, stride_mm=DEFAULT_STRIDE_MM, heading_deg=0, turn_stride_mm=0):
    trot_phases()
    move(cycles, stride_mm, heading_deg, turn_stride_mm)


def crawl(cycles=1, stride_mm=DEFAULT_STRIDE_MM, heading_deg=0, turn_stride_mm=0):
    crawl_phases()
    move(cycles, stride_mm, heading_deg, turn_stride_mm)


def forward(cycles=1, stride_mm=DEFAULT_STRIDE_MM):
    trot(cycles, stride_mm, 0, 0)


def backward(cycles=1, stride_mm=DEFAULT_STRIDE_MM):
    trot(cycles, -stride_mm, 0, 0)


def right(cycles=1, stride_mm=DEFAULT_STRIDE_MM):
    trot(cycles, stride_mm, 90, 0)


def left(cycles=1, stride_mm=DEFAULT_STRIDE_MM):
    trot(cycles, stride_mm, -90, 0)


def turn_right(cycles=1, turn_stride_mm=DEFAULT_TURN_STRIDE_MM):
    trot(cycles, 0, 0, turn_stride_mm)


def turn_left(cycles=1, turn_stride_mm=DEFAULT_TURN_STRIDE_MM):
    trot(cycles, 0, 0, -turn_stride_mm)


def diagonal(cycles=1, heading_deg=45, stride_mm=DEFAULT_STRIDE_MM):
    trot(cycles, stride_mm, heading_deg, 0)


if STARTUP_CONFIG["run_on_import"]:
    robot.startup()
    trot_phases()
else:
    print("Auto startup is off. Run robot.startup() when ready.")
