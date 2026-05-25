from ik_math import LegGeometry


# I2C / PCA9685 ------------------------------------------------------------

I2C_CONFIG = {
    "i2c_id": 0,
    "sda_pin": 0,
    "scl_pin": 1,
    "i2c_freq": 400000,
    "pca_freq": 50,
    "expected_pca_addresses": (0x40, 0x41),
}

IMU_CONFIG = {
    "enabled": True,
    "sda_pin": 20,
    "scl_pin": 21,
    "i2c_freq": 100000,
    "address": 0x68,
    "calibration_samples": 500,
    "calibration_duration_ms": 1000,
    "accel_signs": (-1, -1, 1),
    "gyro_signs": (1, -1, 1),
}

BOOT_CENTER_CONFIG = {
    "pulse_us": 1500,
    "channel_count": 16,
}


# Startup ------------------------------------------------------------------

STARTUP_CONFIG = {
    "run_on_import": True,
    "center_all_channels": True,
    "center_installed_legs": True,
    "stand_on_boot": True,
    "stand_xyz": (90, 0, -140),
    "center_delay_s": 1,
    "imu_settle_s": 3,
}


# Web controller ------------------------------------------------------------

WEB_CONFIG = {
    "enabled": True,
    "auto_start": True,
    "mode": "sta",
    "ssid": "ABCD",
    "password": "00000000",
    "host": "0.0.0.0",
    "port": 80,
    "user_html_file": "user.html",
    "debug_html_file": "debug.html",
    "camera_stream_url": "http://10.149.135.234/stream",
}

CONTROL_CONFIG = {
    "stride_mm": 60,
    "turn_stride_mm": 60,
}


# Robot geometry ------------------------------------------------------------

LEG_GEOMETRY = LegGeometry(
    coxa=75,
    femur=76,
    tibia=82,
)

DEFAULT_HOME_XYZ = (90, 0, -140)


# Leg installation ----------------------------------------------------------

INSTALLED_LEGS = (
    "front_left",
    "front_right",
    "rear_left",
    "rear_right",
)

DEFAULT_DEBUG_LEG = "front_left"

# Channel order is always: coxa, femur, tibia.
# mount_yaw_degrees uses robot body frame:
#   0 = front, +90 = right, -90 = left, 180/-180 = rear.
# servo_offsets are physical trim values in degrees.
# phase_offset controls gait order: lower phase moves earlier in the crawl cycle.
LEG_CONFIGS = {
    "front_left": {
        "board": 0,
        "channels": (0, 1, 2),
        "mount_yaw_degrees": -45,
        "body_x_sign": 1,
        "servo_reversed": (True, False, True),
        "servo_offsets": (0, 0, 0),
        "geometry": LEG_GEOMETRY,
        "home_xyz": DEFAULT_HOME_XYZ,
        "phase_offset": 0.00,
    },
    "front_right": {
        "board": 0,
        "channels": (4, 5, 6),
        "mount_yaw_degrees": 45,
        "body_x_sign": 1,
        "servo_reversed": (True, False, True),
        "servo_offsets": (5, 0, 0),
        "geometry": LEG_GEOMETRY,
        "home_xyz": DEFAULT_HOME_XYZ,
        "phase_offset": 0.50,
    },
    "rear_left": {
        "board": 0,
        "channels": (8, 9, 10),
        "mount_yaw_degrees": -45,
        "body_x_sign": -1,
        "servo_reversed": (False, True, False),
        "servo_offsets": (5, -5, -5),
        "geometry": LEG_GEOMETRY,
        "home_xyz": DEFAULT_HOME_XYZ,
        "phase_offset": 0.75,
    },
    "rear_right": {
        "board": 0,
        "channels": (12, 13, 14),
        "mount_yaw_degrees": 45,
        "body_x_sign": -1,
        "servo_reversed": (False, True, False),
        "servo_offsets": (10, 0, -5),
        "geometry": LEG_GEOMETRY,
        "home_xyz": DEFAULT_HOME_XYZ,
        "phase_offset": 0.25,
    },
}

STAND_CONFIG = {
    "front_left": (90, 0, -140),
    "front_right": (90, 0, -140),
    "rear_left": (90, 0, -140),
    "rear_right": (90, 0, -140),
}


# Gait ----------------------------------------------------------------------

CRAWL_CONFIG = {
    "stride_x": 50,
    "body_z_range": 20,
    "swing_lift_z": 5,
    "support_press_z": 3,
    "swing_fraction": 0.25,
    "swing_lift_fraction": 0.35,
    "swing_drop_fraction": 0.35,
    "phase_entry_steps": 24,
    "phase_steps": 48,
    "step_delay_ms": 30,
    "settle_ms": 150,
}


# Manual testing ------------------------------------------------------------

TEST_CONFIG = {
    "axis_step": 10,
    "test_dps": 35,
    "sign_test_dps": 45,
    "line_steps": 50,
    "line_step_delay_ms": 15,
}
