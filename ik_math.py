from math import atan2, cos, sin, sqrt


RAD_TO_DEG = 57.29577951308232
DEG_TO_RAD = 0.017453292519943295
SERVO_LIMIT_DEG = 90


class LegGeometry:
    def __init__(self, coxa, femur, tibia):
        if coxa <= 0 or femur <= 0 or tibia <= 0:
            raise ValueError("Leg lengths must be greater than 0")

        self.coxa = coxa
        self.femur = femur
        self.tibia = tibia


class IKResult:
    def __init__(self, coxa, femur, tibia, distance):
        self.coxa = coxa
        self.femur = femur
        self.tibia = tibia
        self.distance = distance

    def degrees(self):
        return (self.coxa, self.femur, self.tibia)


def clamp(value, low, high):
    return max(low, min(high, value))


def rotate_xy(x, y, yaw_degrees):
    yaw = yaw_degrees * DEG_TO_RAD
    c = cos(yaw)
    s = sin(yaw)
    return ((x * c) - (y * s), (x * s) + (y * c))


def body_xyz_to_leg_xyz(x, y, z, mount_yaw_degrees):
    lx, ly = rotate_xy(x, y, -mount_yaw_degrees)
    return (lx, ly, z)


def leg_xyz_to_body_xyz(x, y, z, mount_yaw_degrees):
    bx, by = rotate_xy(x, y, mount_yaw_degrees)
    return (bx, by, z)


def leg_target_distance(x, y, z, geometry):
    horizontal = sqrt((x * x) + (y * y))
    planar_x = horizontal - geometry.coxa
    return sqrt((planar_x * planar_x) + (z * z))


def is_reachable(x, y, z, geometry):
    distance = leg_target_distance(x, y, z, geometry)
    return abs(geometry.femur - geometry.tibia) <= distance <= geometry.femur + geometry.tibia


def within_servo_limits(theta1, theta2, theta3, limit_degrees=SERVO_LIMIT_DEG):
    return abs(theta1) <= limit_degrees and abs(theta2) <= limit_degrees and abs(theta3) <= limit_degrees


def forward_kinematics(theta1, theta2, theta3, geometry, degrees=True):
    if degrees:
        theta1 *= DEG_TO_RAD
        theta2 *= DEG_TO_RAD
        theta3 *= DEG_TO_RAD

    radius = geometry.coxa + (geometry.femur * cos(theta2)) + (geometry.tibia * cos(theta2 + theta3))
    x = radius * cos(theta1)
    y = radius * sin(theta1)
    z = (geometry.femur * sin(theta2)) + (geometry.tibia * sin(theta2 + theta3))
    return (x, y, z)


def solve_leg_ik(x, y, z, geometry, knee_direction=-1):
    if knee_direction not in (-1, 1):
        raise ValueError("knee_direction must be -1 or 1")

    distance = leg_target_distance(x, y, z, geometry)
    if not is_reachable(x, y, z, geometry):
        raise ValueError("Target is outside leg reach")

    coxa_angle = atan2(y, x)
    horizontal = sqrt((x * x) + (y * y))
    planar_x = horizontal - geometry.coxa

    d = (
        (planar_x * planar_x)
        + (z * z)
        - (geometry.femur * geometry.femur)
        - (geometry.tibia * geometry.tibia)
    ) / (2 * geometry.femur * geometry.tibia)
    d = clamp(d, -1.0, 1.0)

    tibia_angle = atan2(knee_direction * sqrt(1 - (d * d)), d)
    femur_angle = atan2(z, planar_x) - atan2(
        geometry.tibia * sin(tibia_angle),
        geometry.femur + (geometry.tibia * cos(tibia_angle)),
    )

    return IKResult(
        coxa_angle * RAD_TO_DEG,
        femur_angle * RAD_TO_DEG,
        tibia_angle * RAD_TO_DEG,
        distance,
    )
