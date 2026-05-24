try:
    from time import sleep_ms
except ImportError:
    from time import sleep

    def sleep_ms(ms):
        sleep(ms / 1000)

from math import cos, sin, sqrt

from ik_math import body_xyz_to_leg_xyz


DEG_TO_RAD = 0.017453292519943295

BODY_HALF_X = 70
BODY_HALF_Y = 70

LEG_ANCHORS = {
    "front_left": (BODY_HALF_X, -BODY_HALF_Y),
    "front_right": (BODY_HALF_X, BODY_HALF_Y),
    "rear_left": (-BODY_HALF_X, -BODY_HALF_Y),
    "rear_right": (-BODY_HALF_X, BODY_HALF_Y),
}


def add_scaled_delta(home, dx, dy, scale, dz=0):
    return (
        home[0] + (dx * scale),
        home[1] + (dy * scale),
        home[2] + dz,
    )


def lerp(a, b, t):
    return a + ((b - a) * t)


def lerp_xyz(a, b, t):
    return (
        lerp(a[0], b[0], t),
        lerp(a[1], b[1], t),
        lerp(a[2], b[2], t),
    )


def raised_xyz(xyz, lift_z):
    return (xyz[0], xyz[1], xyz[2] + lift_z)


def lowered_xyz(xyz, press_z):
    return (xyz[0], xyz[1], xyz[2] - press_z)


def clamp_fraction(value, fallback):
    if value < 0:
        return fallback
    if value > 0.9:
        return fallback
    return value


class CrawlGait:
    def __init__(self, legs, leg_configs, config):
        self.legs = legs
        self.leg_configs = leg_configs
        self.leg_order = self.phase_order()
        self.config = config
        self.active_action = None

    def phase_order(self):
        return tuple(
            sorted(
                self.legs,
                key=lambda name: self.leg_configs[name].get("phase_offset", 0),
            )
        )

    def print_phases(self):
        for name in self.leg_order:
            print(name, "phase:", self.leg_configs[name].get("phase_offset", 0))

    def home_xyz(self, leg_name):
        return self.leg_configs[leg_name]["home_xyz"]

    def mount_yaw(self, leg_name):
        return self.leg_configs[leg_name].get("mount_yaw_degrees", 0)

    def body_delta_to_leg_delta(self, leg_name, dx_body, dy_body):
        dx_body *= self.leg_configs[leg_name].get("body_x_sign", 1)
        dx_leg, dy_leg, _ = body_xyz_to_leg_xyz(
            dx_body,
            dy_body,
            0,
            self.mount_yaw(leg_name),
        )
        return dx_leg, dy_leg

    def walk_delta(self, leg_name, stride_mm, heading_deg):
        angle = heading_deg * DEG_TO_RAD
        dx_body = stride_mm * cos(angle)
        dy_body = stride_mm * sin(angle)
        return self.body_delta_to_leg_delta(leg_name, dx_body, dy_body)

    def turn_delta(self, leg_name, turn_stride_mm):
        anchor_x, anchor_y = LEG_ANCHORS[leg_name]
        tangent_x = -anchor_y
        tangent_y = anchor_x
        length = sqrt((tangent_x * tangent_x) + (tangent_y * tangent_y))

        if length <= 0.000001:
            return (0, 0)

        dx_body = turn_stride_mm * tangent_x / length
        dy_body = turn_stride_mm * tangent_y / length
        return self.body_delta_to_leg_delta(leg_name, dx_body, dy_body)

    def move_delta(self, leg_name, stride_mm, heading_deg, turn_stride_mm):
        walk_dx, walk_dy = self.walk_delta(leg_name, stride_mm, heading_deg)
        turn_dx, turn_dy = self.turn_delta(leg_name, turn_stride_mm)
        return (walk_dx + turn_dx, walk_dy + turn_dy)

    def leg_phase(self, leg_name, cycle_t):
        phase_offset = self.leg_configs[leg_name].get("phase_offset", 0)
        return (cycle_t - phase_offset) % 1

    def endpoints_from_delta(self, leg_name, dx_leg, dy_leg):
        home = self.home_xyz(leg_name)
        rear = add_scaled_delta(home, dx_leg, dy_leg, -0.5)
        front = add_scaled_delta(home, dx_leg, dy_leg, 0.5)
        return rear, front

    def line_points(self, start, end, steps):
        return [lerp_xyz(start, end, index / steps) for index in range(steps + 1)]

    def segment_points(self, start, end, steps, include_start):
        first_index = 0 if include_start else 1
        return [lerp_xyz(start, end, index / steps) for index in range(first_index, steps + 1)]

    def swing_sections(self, steps):
        lift_fraction = clamp_fraction(self.config.get("swing_lift_fraction", 0.25), 0.25)
        drop_fraction = clamp_fraction(self.config.get("swing_drop_fraction", 0.25), 0.25)

        lift_steps = max(1, int(steps * lift_fraction))
        drop_steps = max(1, int(steps * drop_fraction))

        if lift_steps + drop_steps >= steps:
            lift_steps = max(1, (steps - 1) // 2)
            drop_steps = max(1, (steps - 1) // 2)

        move_steps = max(1, steps - lift_steps - drop_steps)
        return lift_steps, move_steps, drop_steps

    def swing_points(self, start, home, end, lift_z, steps):
        if lift_z <= 0:
            return self.line_points(start, end, steps)

        lift_steps, move_steps, drop_steps = self.swing_sections(steps)

        lifted_start = (start[0], start[1], home[2] + lift_z)
        lifted_end = raised_xyz(end, lift_z)

        points = []
        points.extend(self.segment_points(start, lifted_start, lift_steps, True))
        points.extend(self.segment_points(lifted_start, lifted_end, move_steps, False))
        points.extend(self.segment_points(lifted_end, end, drop_steps, False))
        return points

    def press_support_legs(self, swing_leg_name, press_z, steps, delay_ms):
        if press_z <= 0:
            return

        for leg_name in self.leg_order:
            if leg_name == swing_leg_name:
                continue

            leg = self.legs[leg_name]
            home = self.home_xyz(leg_name)
            current = leg.current_xyz or home
            target = lowered_xyz(home, press_z)
            plan = ((leg, self.line_points(current, target, steps)),)

            self.validate_plan(plan)
            self.execute_plan(plan, delay_ms)

    def phased_leg_xyz(self, leg_name, cycle_t, delta_fn):
        lift_z = self.config.get("swing_lift_z", 0)
        press_z = self.config.get("support_press_z", 0)
        swing_fraction = self.config.get("swing_fraction", 0.25)
        lift_fraction = clamp_fraction(self.config.get("swing_lift_fraction", 0.25), 0.25)
        drop_fraction = clamp_fraction(self.config.get("swing_drop_fraction", 0.25), 0.25)

        if swing_fraction <= 0:
            swing_fraction = 0.25
        if swing_fraction >= 1:
            swing_fraction = 0.99
        if lift_fraction + drop_fraction >= 0.95:
            lift_fraction = 0.35
            drop_fraction = 0.35

        phase = self.leg_phase(leg_name, cycle_t)
        dx_leg, dy_leg = delta_fn(leg_name)
        rear, front = self.endpoints_from_delta(leg_name, dx_leg, dy_leg)
        home_z = self.home_xyz(leg_name)[2]
        lift_z_target = home_z + lift_z

        if phase < swing_fraction:
            t = phase / swing_fraction
            move_start = lift_fraction
            move_end = 1 - drop_fraction

            if t < move_start:
                lift_t = t / move_start
                z = lerp(home_z - press_z, lift_z_target, lift_t)
                return (rear[0], rear[1], z)

            if t > move_end:
                drop_t = (t - move_end) / drop_fraction
                z = lerp(lift_z_target, home_z, drop_t)
                return (front[0], front[1], z)

            move_t = (t - move_start) / (move_end - move_start)
            x = lerp(rear[0], front[0], move_t)
            y = lerp(rear[1], front[1], move_t)
            return (x, y, lift_z_target)

        t = (phase - swing_fraction) / (1 - swing_fraction)
        x = lerp(front[0], rear[0], t)
        y = lerp(front[1], rear[1], t)
        z = home_z - press_z
        return (x, y, z)

    def phased_cycle(self, cycles, delta_fn):
        phase_steps = self.config.get("phase_steps", self.config["swing_steps"] * len(self.leg_order))
        entry_steps = self.config.get("phase_entry_steps", self.config["swing_steps"])
        phase_steps = max(1, phase_steps)
        entry_steps = max(1, entry_steps)
        delay_ms = self.config["step_delay_ms"]
        total_steps = max(1, phase_steps * cycles)
        entry_targets = []

        for leg_name in self.leg_order:
            leg = self.legs[leg_name]
            home = self.home_xyz(leg_name)
            current = leg.current_xyz or home
            first_target = self.phased_leg_xyz(leg_name, 0, delta_fn)
            entry_targets.append((leg, current, first_target))

        for step in range(entry_steps + 1):
            t = step / entry_steps
            frame = []
            for leg, current, first_target in entry_targets:
                frame.append((leg, lerp_xyz(current, first_target, t)))
            self.execute_frame(frame)
            sleep_ms(delay_ms)

        for step in range(1, total_steps + 1):
            cycle_t = (step % phase_steps) / phase_steps
            frame = []
            for leg_name in self.leg_order:
                frame.append((self.legs[leg_name], self.phased_leg_xyz(leg_name, cycle_t, delta_fn)))
            self.execute_frame(frame)
            sleep_ms(delay_ms)

        sleep_ms(self.config["settle_ms"])

    def validate_plan(self, plan):
        for leg, points in plan:
            for x, y, z in points:
                leg.validate_degrees(leg.ik_degrees(x, y, z))

    def prepare_plan(self, plan):
        prepared = []

        for leg, points in plan:
            leg_plan = []
            for x, y, z in points:
                degrees = leg.ik_degrees(x, y, z)
                leg.validate_degrees(degrees)
                leg_plan.append(((x, y, z), degrees))
            prepared.append((leg, leg_plan))

        return prepared

    def execute_frame(self, frame):
        prepared = []

        for leg, xyz in frame:
            degrees = leg.ik_degrees(xyz[0], xyz[1], xyz[2])
            leg.validate_degrees(degrees)
            prepared.append((leg, xyz, degrees))

        for leg, xyz, degrees in prepared:
            leg.set_degrees(degrees)
            leg.current_xyz = xyz

    def execute_plan(self, plan, delay_ms):
        prepared = self.prepare_plan(plan)
        steps = len(prepared[0][1])

        for step in range(steps):
            for leg, leg_plan in prepared:
                xyz, degrees = leg_plan[step]
                leg.set_degrees(degrees)
                leg.current_xyz = xyz
            sleep_ms(delay_ms)

    def initialize_for_delta_function(self, delta_fn, action_key):
        self.active_action = action_key

    def crawl_phase(self, swing_leg_name, delta_fn):
        steps = self.config["swing_steps"]
        delay_ms = self.config["step_delay_ms"]
        lift_z = self.config.get("swing_lift_z", 0)
        press_z = self.config.get("support_press_z", 0)

        self.press_support_legs(swing_leg_name, press_z, steps, delay_ms)

        leg = self.legs[swing_leg_name]
        home = self.home_xyz(swing_leg_name)
        dx_leg, dy_leg = delta_fn(swing_leg_name)
        current = leg.current_xyz or home
        _, front = self.endpoints_from_delta(swing_leg_name, dx_leg, dy_leg)

        points = []
        points.extend(self.swing_points(current, home, front, lift_z, steps))
        points.extend(self.segment_points(front, home, steps, False))
        plan = ((leg, points),)

        self.validate_plan(plan)
        self.execute_plan(plan, delay_ms)
        sleep_ms(self.config["settle_ms"])

    def walk_cycle(self, cycles=1, stride_mm=10, heading_deg=0):
        def delta_fn(name):
            return self.walk_delta(name, stride_mm, heading_deg)

        action_key = ("walk", stride_mm, heading_deg)
        self.initialize_for_delta_function(delta_fn, action_key)

        for _ in range(cycles):
            for leg_name in self.leg_order:
                self.crawl_phase(leg_name, delta_fn)

    def turn_cycle(self, cycles=1, turn_stride_mm=8):
        def delta_fn(name):
            return self.turn_delta(name, turn_stride_mm)

        action_key = ("turn", turn_stride_mm)
        self.initialize_for_delta_function(delta_fn, action_key)

        for _ in range(cycles):
            for leg_name in self.leg_order:
                self.crawl_phase(leg_name, delta_fn)

    def phased_walk_cycle(self, cycles=1, stride_mm=10, heading_deg=0):
        def delta_fn(name):
            return self.walk_delta(name, stride_mm, heading_deg)

        self.active_action = ("phased_walk", stride_mm, heading_deg)
        self.phased_cycle(cycles, delta_fn)

    def phased_turn_cycle(self, cycles=1, turn_stride_mm=8):
        def delta_fn(name):
            return self.turn_delta(name, turn_stride_mm)

        self.active_action = ("phased_turn", turn_stride_mm)
        self.phased_cycle(cycles, delta_fn)

    def phased_move_cycle(self, cycles=1, stride_mm=5, heading_deg=0, turn_stride_mm=0):
        def delta_fn(name):
            return self.move_delta(name, stride_mm, heading_deg, turn_stride_mm)

        self.active_action = ("phased_move", stride_mm, heading_deg, turn_stride_mm)
        self.phased_cycle(cycles, delta_fn)

    def home_all(self):
        for name in self.legs:
            self.legs[name].move_to_xyz(*self.home_xyz(name))

        self.active_action = None

    def crawl_cycle(self, cycles=1):
        self.walk_cycle(cycles=cycles, stride_mm=self.config["stride_x"], heading_deg=0)
