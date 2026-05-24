from config import CRAWL_CONFIG, INSTALLED_LEGS, LEG_CONFIGS, STARTUP_CONFIG, TEST_CONFIG
from ik_math import body_xyz_to_leg_xyz
from robot import Robot


robot = Robot()


def _stand_xyz():
    return STARTUP_CONFIG["stand_xyz"]


def _add_xyz(xyz, dx=0, dy=0, dz=0):
    return (xyz[0] + dx, xyz[1] + dy, xyz[2] + dz)


def _line_leg_to(leg, target, steps=None, step_delay_ms=None):
    if steps is None:
        steps = TEST_CONFIG["line_steps"]
    if step_delay_ms is None:
        step_delay_ms = TEST_CONFIG["line_step_delay_ms"]

    if leg.current_xyz is None:
        leg.move_to_xyz(*target)
    else:
        leg.line_to_xyz(target[0], target[1], target[2], steps, step_delay_ms)


def _loop_points(stand_xyz, local_dx, local_dy, lift_mm):
    lifted = _add_xyz(stand_xyz, dz=lift_mm)
    moved_lifted = _add_xyz(stand_xyz, dx=local_dx, dy=local_dy, dz=lift_mm)
    moved_down = _add_xyz(stand_xyz, dx=local_dx, dy=local_dy)
    return (stand_xyz, lifted, moved_lifted, moved_down, stand_xyz)


def _single_leg_delta_points(stand_xyz, local_dx, local_dy, lift_mm):
    lifted = _add_xyz(stand_xyz, dz=lift_mm)
    moved_lifted = _add_xyz(stand_xyz, dx=local_dx, dy=local_dy, dz=lift_mm)
    moved_down = _add_xyz(stand_xyz, dx=local_dx, dy=local_dy)
    return (stand_xyz, lifted, moved_lifted, moved_down, stand_xyz)


def _validate_leg_path(leg, points):
    for point in points:
        leg.validate_xyz(point[0], point[1], point[2])


def test_all_xyz(x=150, y=0, z=-120, dps=None):
    robot.require_ready()
    robot.move_all_xyz(x, y, z, dps=dps)


def test_each_leg_forward_loop(forward_mm=10, lift_mm=0, cycles=1):
    test_each_leg_direction_loop(forward_mm, 0, lift_mm, cycles)


def test_each_leg_direction_loop(body_dx=10, body_dy=0, lift_mm=0, cycles=1):
    robot.require_ready()

    stand_xyz = _stand_xyz()
    robot.move_all_xyz(*stand_xyz)

    for name in INSTALLED_LEGS:
        leg = robot.legs[name]
        mount_yaw = LEG_CONFIGS[name]["mount_yaw_degrees"]
        local_dx, local_dy, local_dz = body_xyz_to_leg_xyz(body_dx, body_dy, 0, mount_yaw)
        points = _loop_points(stand_xyz, local_dx, local_dy, lift_mm)

        _validate_leg_path(leg, points)

        print("test leg:", name)
        print("mount yaw:", mount_yaw)
        print("body delta:", (body_dx, body_dy, 0))
        print("local delta:", (local_dx, local_dy, local_dz))

        for _ in range(cycles):
            _line_leg_to(leg, stand_xyz)
            for point in points[1:]:
                _line_leg_to(leg, point)

        _line_leg_to(leg, stand_xyz)


def test_leg_heading_delta(name=None, heading_deg=0, stride_mm=30, lift_mm=0, cycles=1):
    robot.require_ready()

    name = name or robot.selected_leg_name
    if name not in robot.legs:
        raise RuntimeError("Unknown leg: {}".format(name))

    stand_xyz = _stand_xyz()
    robot.move_all_xyz(*stand_xyz)

    leg = robot.legs[name]
    mount_yaw = LEG_CONFIGS[name]["mount_yaw_degrees"]
    local_dx, local_dy = robot.gait.walk_delta(name, stride_mm, heading_deg)
    points = _single_leg_delta_points(stand_xyz, local_dx, local_dy, lift_mm)

    _validate_leg_path(leg, points)

    print("test leg:", name)
    print("heading:", heading_deg)
    print("stride mm:", stride_mm)
    print("mount yaw:", mount_yaw)
    print("local delta:", (local_dx, local_dy, 0))
    print("target xyz:", _add_xyz(stand_xyz, dx=local_dx, dy=local_dy))

    for _ in range(cycles):
        for point in points:
            _line_leg_to(leg, point)

    _line_leg_to(leg, stand_xyz)


def test_leg_heading_sweep(name=None, headings=(0, 45, 90, -90, 180), stride_mm=30, lift_mm=0, cycles=1):
    for heading in headings:
        test_leg_heading_delta(name, heading, stride_mm, lift_mm, cycles)


def test_each_leg_heading_delta(heading_deg=0, stride_mm=30, lift_mm=0, cycles=1):
    for name in INSTALLED_LEGS:
        test_leg_heading_delta(name, heading_deg, stride_mm, lift_mm, cycles)


def test_each_leg_heading_sweep(headings=(0, 45, 90, -90, 180), stride_mm=30, lift_mm=0, cycles=1):
    for name in INSTALLED_LEGS:
        test_leg_heading_sweep(name, headings, stride_mm, lift_mm, cycles)


def test_leg_z_range(name=None, z_high=-115, z_low=-140, cycles=2, steps=None, step_delay_ms=None):
    robot.require_ready()

    name = name or robot.selected_leg_name
    if name not in robot.legs:
        raise RuntimeError("Unknown leg: {}".format(name))

    stand_xyz = _stand_xyz()
    robot.move_all_xyz(*stand_xyz)

    leg = robot.legs[name]
    x, y, _ = stand_xyz
    high = (x, y, z_high)
    low = (x, y, z_low)
    points = (stand_xyz, high, low, high, stand_xyz)

    _validate_leg_path(leg, points)

    print("test leg:", name)
    print("z high:", z_high)
    print("z low:", z_low)
    print("xy:", (x, y))

    for _ in range(cycles):
        for point in points:
            _line_leg_to(leg, point, steps, step_delay_ms)

    _line_leg_to(leg, stand_xyz, steps, step_delay_ms)


def test_each_leg_z_range(z_high=-115, z_low=-140, cycles=1, steps=None, step_delay_ms=None):
    for name in INSTALLED_LEGS:
        test_leg_z_range(name, z_high, z_low, cycles, steps, step_delay_ms)


def set_gait_speed(
    swing_steps=None,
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

    if swing_steps is not None:
        CRAWL_CONFIG["swing_steps"] = swing_steps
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

    print("gait speed:")
    print("swing_steps:", CRAWL_CONFIG["swing_steps"])
    print("phase_steps:", CRAWL_CONFIG["phase_steps"])
    print("step_delay_ms:", CRAWL_CONFIG["step_delay_ms"])
    print("settle_ms:", CRAWL_CONFIG["settle_ms"])
    print("swing_lift_z:", CRAWL_CONFIG["swing_lift_z"])
    print("support_press_z:", CRAWL_CONFIG["support_press_z"])
    print("swing_fraction:", CRAWL_CONFIG["swing_fraction"])
    print("swing_lift_fraction:", CRAWL_CONFIG["swing_lift_fraction"])
    print("swing_drop_fraction:", CRAWL_CONFIG["swing_drop_fraction"])


def show_gait_phases():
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
    show_gait_phases()


def set_leg_phase(name, phase_offset):
    _set_phase_map({name: phase_offset})


def set_crawl_phases():
    _set_phase_map(
        {
            "front_left": 0.00,
            "rear_right": 0.25,
            "front_right": 0.50,
            "rear_left": 0.75,
        }
    )


def set_trot_phases():
    _set_phase_map(
        {
            "front_left": 0.00,
            "rear_right": 0.00,
            "front_right": 0.50,
            "rear_left": 0.50,
        }
    )


def test_walk_forward(cycles=1, stride_mm=5, heading_deg=0):
    robot.require_ready()
    robot.gait.home_all()
    print("walk test cycles:", cycles)
    print("stride mm:", stride_mm)
    print("heading deg:", heading_deg)
    robot.walk_cycle(cycles=cycles, stride_mm=stride_mm, heading_deg=heading_deg)


def test_walk_right(cycles=1, stride_mm=5):
    test_walk_forward(cycles=cycles, stride_mm=stride_mm, heading_deg=90)


def test_walk_left(cycles=1, stride_mm=5):
    test_walk_forward(cycles=cycles, stride_mm=stride_mm, heading_deg=-90)


def test_phased_walk_forward(cycles=1, stride_mm=5, heading_deg=0):
    robot.require_ready()
    robot.gait.home_all()
    print("phased walk test cycles:", cycles)
    print("stride mm:", stride_mm)
    print("heading deg:", heading_deg)
    robot.phased_walk_cycle(cycles=cycles, stride_mm=stride_mm, heading_deg=heading_deg)


def test_phased_walk_right(cycles=1, stride_mm=5):
    test_phased_walk_forward(cycles=cycles, stride_mm=stride_mm, heading_deg=90)


def test_phased_walk_left(cycles=1, stride_mm=5):
    test_phased_walk_forward(cycles=cycles, stride_mm=stride_mm, heading_deg=-90)


def test_trot_forward(cycles=1, stride_mm=5, heading_deg=0):
    set_trot_phases()
    test_phased_walk_forward(cycles=cycles, stride_mm=stride_mm, heading_deg=heading_deg)


def test_trot_right(cycles=1, stride_mm=5):
    test_trot_forward(cycles=cycles, stride_mm=stride_mm, heading_deg=90)


def test_trot_left(cycles=1, stride_mm=5):
    test_trot_forward(cycles=cycles, stride_mm=stride_mm, heading_deg=-90)


def test_phased_move(cycles=1, stride_mm=3, heading_deg=0, turn_stride_mm=0):
    robot.require_ready()
    robot.gait.home_all()
    print("phased move test cycles:", cycles)
    print("stride mm:", stride_mm)
    print("heading deg:", heading_deg)
    print("turn stride mm:", turn_stride_mm)
    robot.phased_move_cycle(
        cycles=cycles,
        stride_mm=stride_mm,
        heading_deg=heading_deg,
        turn_stride_mm=turn_stride_mm,
    )


def test_trot_move(cycles=1, stride_mm=3, heading_deg=0, turn_stride_mm=0):
    set_trot_phases()
    test_phased_move(
        cycles=cycles,
        stride_mm=stride_mm,
        heading_deg=heading_deg,
        turn_stride_mm=turn_stride_mm,
    )


def test_move_directions(cycles=1, stride_mm=3):
    headings = (0, 45, 90, 135, 180, -135, -90, -45)

    for heading in headings:
        test_phased_move(cycles=cycles, stride_mm=stride_mm, heading_deg=heading, turn_stride_mm=0)


def test_turn_right(cycles=1, turn_stride_mm=5):
    robot.require_ready()
    robot.gait.home_all()
    print("turn right test cycles:", cycles)
    print("turn stride mm:", turn_stride_mm)
    robot.turn_cycle(cycles=cycles, turn_stride_mm=turn_stride_mm)


def test_turn_left(cycles=1, turn_stride_mm=5):
    test_turn_right(cycles=cycles, turn_stride_mm=-turn_stride_mm)


def test_phased_turn_right(cycles=1, turn_stride_mm=5):
    robot.require_ready()
    robot.gait.home_all()
    print("phased turn right test cycles:", cycles)
    print("turn stride mm:", turn_stride_mm)
    robot.phased_turn_cycle(cycles=cycles, turn_stride_mm=turn_stride_mm)


def test_phased_turn_left(cycles=1, turn_stride_mm=5):
    test_phased_turn_right(cycles=cycles, turn_stride_mm=-turn_stride_mm)


if STARTUP_CONFIG["run_on_import"]:
    robot.startup()
else:
    print("Auto startup is off. Run robot.setup() when ready.")
