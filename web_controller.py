from math import atan2, sqrt

from config import CONTROL_CONFIG, STAND_CONFIG, TEST_CONFIG


RAD_TO_DEG = 57.29577951308232


FALLBACK_HTML = """<!doctype html>
<html>
<head><meta name="viewport" content="width=device-width,initial-scale=1"><title>Pico Robot</title></head>
<body>
<h1>Pico Robot Controller</h1>
<p>The requested HTML file was not found on the Pico.</p>
</body>
</html>
"""


def url_decode(value):
    value = value.replace("+", " ")
    parts = value.split("%")
    if len(parts) == 1:
        return value

    decoded = [parts[0]]
    for part in parts[1:]:
        if len(part) >= 2:
            try:
                decoded.append(chr(int(part[:2], 16)))
                decoded.append(part[2:])
            except ValueError:
                decoded.append("%" + part)
        else:
            decoded.append("%" + part)

    return "".join(decoded)


def parse_request_path(request_line):
    pieces = request_line.split(" ")
    if len(pieces) < 2:
        return "/", {}

    url = pieces[1]
    if "?" not in url:
        return url, {}

    path, query = url.split("?", 1)
    params = {}
    for item in query.split("&"):
        if not item:
            continue
        if "=" in item:
            key, value = item.split("=", 1)
        else:
            key, value = item, ""
        params[url_decode(key)] = url_decode(value)

    return path, params


def float_param(params, name, default=None):
    if name not in params or params[name] == "":
        return default
    return float(params[name])


def int_param(params, name, default=None):
    if name not in params or params[name] == "":
        return default
    return int(params[name])


def clamp(value, low, high):
    return max(low, min(high, value))


def json_value(value):
    if isinstance(value, str):
        return '"{}"'.format(value)
    if isinstance(value, bool):
        return "true" if value else "false"
    if value is None:
        return "null"
    return str(value)


def json_pair(key, value):
    return '"{}":{}'.format(key, json_value(value))


def json_tuple(values):
    if values is None:
        return "null"
    return "[" + ",".join(str(round(value, 3)) for value in values) + "]"


def load_html(filename):
    try:
        with open(filename, "r") as file:
            return file.read()
    except OSError:
        return FALLBACK_HTML


class WebController:
    def __init__(self, robot, config):
        self.robot = robot
        self.config = config
        self.wlan = None

    def leg_json(self, name):
        config = self.robot.leg_config(name)
        geometry = config["geometry"]
        return "{" + ",".join([
            '"channels":{}'.format(json_tuple(config["channels"])),
            '"home_xyz":{}'.format(json_tuple(config["home_xyz"])),
            '"stand_xyz":{}'.format(json_tuple(STAND_CONFIG[name])),
            json_pair("mount_yaw_degrees", config.get("mount_yaw_degrees", 0)),
            '"geometry":{' + ",".join([
                json_pair("coxa", geometry.coxa),
                json_pair("femur", geometry.femur),
                json_pair("tibia", geometry.tibia),
            ]) + "}",
        ]) + "}"

    def status_json(self):
        names = sorted(self.robot.legs.keys())
        legs = "[" + ",".join('"{}"'.format(name) for name in names) + "]"
        current = []
        configs = []

        for name in names:
            current.append('"{}":{}'.format(name, json_tuple(self.robot.legs[name].current_xyz)))
            configs.append('"{}":{}'.format(name, self.leg_json(name)))

        return "{" + ",".join([
            json_pair("ok", True),
            json_pair("debug_leg", self.robot.selected_leg_name),
            '"legs":{}'.format(legs),
            '"current_xyz":{' + ",".join(current) + "}",
            '"configs":{' + ",".join(configs) + "}",
            '"control":{}'.format(self.control_json()),
            json_pair("camera_stream_url", self.config.get("camera_stream_url", "")),
            '"imu":{}'.format(self.imu_json()),
        ]) + "}"

    def control_json(self):
        return "{" + ",".join([
            json_pair("stride_mm", CONTROL_CONFIG["stride_mm"]),
            json_pair("turn_stride_mm", CONTROL_CONFIG["turn_stride_mm"]),
        ]) + "}"

    def imu_json(self):
        data = self.robot.imu_status()
        if data is None or not data.get("available", False):
            error = None if data is None else data.get("error")
            return "{" + ",".join([
                json_pair("ok", False),
                json_pair("available", False),
                json_pair("error", error),
            ]) + "}"

        return "{" + ",".join([
            json_pair("ok", True),
            json_pair("available", True),
            json_pair("calibrated", data.get("calibrated", False)),
            json_pair("address", data.get("address")),
            '"accel_g":{}'.format(json_tuple(data.get("accel_g"))),
            '"gyro_dps":{}'.format(json_tuple(data.get("gyro_dps"))),
            json_pair("temp_c", round(data.get("temp_c", 0), 2)),
            json_pair("error", data.get("error")),
        ]) + "}"

    def selected_leg_name(self, params):
        name = params.get("leg", self.robot.selected_leg_name)
        self.robot.select_leg(name)
        return name

    def move_json(self, params):
        name = self.selected_leg_name(params)
        x = float_param(params, "x")
        y = float_param(params, "y")
        z = float_param(params, "z")
        if x is None or y is None or z is None:
            raise ValueError("x, y, and z are required")

        leg = self.robot.legs[name]
        steps = int_param(params, "steps", TEST_CONFIG["line_steps"])
        delay = int_param(params, "delay", TEST_CONFIG["line_step_delay_ms"])
        line = params.get("line", "1") != "0"

        if line and leg.current_xyz is not None:
            leg.line_to_xyz(x, y, z, steps, delay)
        else:
            leg.move_to_xyz(x, y, z)

        return "{" + ",".join([
            json_pair("ok", True),
            json_pair("leg", name),
            '"target":{}'.format(json_tuple((x, y, z))),
            '"current":{}'.format(json_tuple(leg.current_xyz)),
        ]) + "}"

    def home_json(self, params):
        name = self.selected_leg_name(params)
        x, y, z = self.robot.leg_config(name)["home_xyz"]
        self.robot.move_leg_xyz(name, x, y, z)
        return "{" + ",".join([json_pair("ok", True), json_pair("leg", name), '"home":{}'.format(json_tuple((x, y, z)))]) + "}"

    def home_all_json(self, params):
        self.robot.gait.home_all()
        return "{" + ",".join([json_pair("ok", True), json_pair("home_all", True)]) + "}"

    def stand_json(self, params):
        name = self.selected_leg_name(params)
        self.robot.stand_leg(name)
        return "{" + ",".join([json_pair("ok", True), json_pair("leg", name)]) + "}"

    def ik_json(self, params):
        name = self.selected_leg_name(params)
        x = float_param(params, "x")
        y = float_param(params, "y")
        z = float_param(params, "z")
        if x is None or y is None or z is None:
            raise ValueError("x, y, and z are required")

        leg = self.robot.legs[name]
        return "{" + ",".join([
            json_pair("ok", True),
            json_pair("leg", name),
            '"raw":{}'.format(json_tuple(leg.raw_ik_degrees(x, y, z))),
            '"servo":{}'.format(json_tuple(leg.ik_degrees(x, y, z))),
        ]) + "}"

    def servo_json(self, params):
        name = self.selected_leg_name(params)
        index = int_param(params, "index")
        degrees = float_param(params, "deg")
        if index is None or degrees is None:
            raise ValueError("index and deg are required")

        self.robot.legs[name].motors[index].set_degrees(degrees)
        return "{" + ",".join([json_pair("ok", True), json_pair("leg", name), json_pair("index", index), json_pair("degrees", degrees)]) + "}"

    def control_update_json(self, params):
        stride = float_param(params, "stride_mm", CONTROL_CONFIG["stride_mm"])
        turn_stride = float_param(params, "turn_stride_mm", CONTROL_CONFIG["turn_stride_mm"])

        if stride < 0 or turn_stride < 0:
            raise ValueError("control values must be >= 0")

        CONTROL_CONFIG["stride_mm"] = stride
        CONTROL_CONFIG["turn_stride_mm"] = turn_stride
        return "{" + ",".join([json_pair("ok", True), '"control":{}'.format(self.control_json())]) + "}"

    def drive_json(self, params):
        move_x = float_param(params, "move_x", 0)
        move_y = float_param(params, "move_y", 0)
        body_z = float_param(params, "body_z", 0)
        turn = float_param(params, "turn", 0)
        cycles = int_param(params, "cycles", 1)
        max_stride = float_param(params, "max_stride", CONTROL_CONFIG["stride_mm"])
        max_turn = float_param(params, "max_turn", CONTROL_CONFIG["turn_stride_mm"])

        magnitude = sqrt((move_x * move_x) + (move_y * move_y))
        if magnitude > 1:
            move_x /= magnitude
            move_y /= magnitude
            magnitude = 1

        stride_mm = max_stride * magnitude
        turn_stride_mm = max_turn * turn
        body_z_offset = 0
        heading_deg = 0
        self.robot.set_body_z_offset(body_z_offset)

        if magnitude > 0.05:
            heading_deg = atan2(move_x, move_y) * RAD_TO_DEG
        elif abs(turn_stride_mm) <= 0.05:
            if abs(body_z_offset) > 0.05:
                self.robot.gait.home_all()
                return "{" + ",".join([
                    json_pair("ok", True),
                    json_pair("body_z_only", True),
                    json_pair("body_z_offset", round(body_z_offset, 3)),
                ]) + "}"
            return "{" + ",".join([json_pair("ok", True), json_pair("idle", True)]) + "}"

        self.robot.phased_move_cycle(
            cycles=cycles,
            stride_mm=stride_mm,
            heading_deg=heading_deg,
            turn_stride_mm=turn_stride_mm,
        )

        return "{" + ",".join([
            json_pair("ok", True),
            json_pair("cycles", cycles),
            json_pair("stride_mm", round(stride_mm, 3)),
            json_pair("heading_deg", round(heading_deg, 3)),
            json_pair("turn_stride_mm", round(turn_stride_mm, 3)),
            json_pair("body_z_offset", round(body_z_offset, 3)),
        ]) + "}"

    def drive_event_json(self, params):
        event = params.get("event", "drive")
        heading_deg = float_param(params, "heading_deg", 0)
        stride_scale = clamp(float_param(params, "stride_scale", 0), 0, 1)
        turn_scale = clamp(float_param(params, "turn_scale", 0), -1, 1)
        cycles = int_param(params, "cycles", 1)

        stride_mm = CONTROL_CONFIG["stride_mm"] * stride_scale
        turn_stride_mm = CONTROL_CONFIG["turn_stride_mm"] * turn_scale
        body_z_offset = 0

        self.robot.set_body_z_offset(body_z_offset)

        if stride_mm <= 0.05 and abs(turn_stride_mm) <= 0.05:
            if abs(body_z_offset) > 0.05:
                self.robot.gait.home_all()
                return "{" + ",".join([
                    json_pair("ok", True),
                    json_pair("event", event),
                    json_pair("body_z_only", True),
                    json_pair("body_z_offset", round(body_z_offset, 3)),
                ]) + "}"
            return "{" + ",".join([
                json_pair("ok", True),
                json_pair("event", "idle"),
            ]) + "}"

        self.robot.phased_move_cycle(
            cycles=cycles,
            stride_mm=stride_mm,
            heading_deg=heading_deg,
            turn_stride_mm=turn_stride_mm,
        )

        return "{" + ",".join([
            json_pair("ok", True),
            json_pair("event", event),
            json_pair("heading_deg", round(heading_deg, 3)),
            json_pair("stride_scale", round(stride_scale, 3)),
            json_pair("stride_mm", round(stride_mm, 3)),
            json_pair("turn_scale", round(turn_scale, 3)),
            json_pair("turn_stride_mm", round(turn_stride_mm, 3)),
            json_pair("body_z_offset", round(body_z_offset, 3)),
        ]) + "}"

    def api_response(self, path, params):
        try:
            if path == "/api/status":
                return 200, "application/json", self.status_json()
            if path == "/api/move":
                return 200, "application/json", self.move_json(params)
            if path == "/api/home":
                return 200, "application/json", self.home_json(params)
            if path == "/api/home_all":
                return 200, "application/json", self.home_all_json(params)
            if path == "/api/stand":
                return 200, "application/json", self.stand_json(params)
            if path == "/api/ik":
                return 200, "application/json", self.ik_json(params)
            if path == "/api/servo":
                return 200, "application/json", self.servo_json(params)
            if path == "/api/control":
                return 200, "application/json", self.control_update_json(params)
            if path == "/api/drive":
                return 200, "application/json", self.drive_json(params)
            if path == "/api/drive_event":
                return 200, "application/json", self.drive_event_json(params)
            if path == "/api/imu":
                return 200, "application/json", "{" + ",".join([json_pair("ok", True), '"imu":{}'.format(self.imu_json())]) + "}"
            return 404, "application/json", '{"ok":false,"error":"Unknown API"}'
        except Exception as error:
            return 400, "application/json", '{"ok":false,"error":"' + str(error) + '"}'

    def http_response(self, status, content_type, body):
        reason = "OK" if status == 200 else "Error"
        content_length = len(body.encode())
        return (
            "HTTP/1.1 {} {}\r\n"
            "Content-Type: {}\r\n"
            "Connection: close\r\n"
            "Content-Length: {}\r\n"
            "\r\n"
            "{}"
        ).format(status, reason, content_type, content_length, body)

    def connect_wifi_sta(self):
        import network
        from time import sleep

        ssid = self.config["ssid"]
        password = self.config["password"]
        wlan = network.WLAN(network.STA_IF)
        wlan.active(True)

        while True:
            if wlan.isconnected():
                print("WiFi station IP:", wlan.ifconfig()[0])
                return wlan

            print("Connecting WiFi:", ssid)
            wlan.connect(ssid, password)
            for _ in range(30):
                if wlan.isconnected():
                    break
                sleep(1)
            if wlan.isconnected():
                print("WiFi station IP:", wlan.ifconfig()[0])
                return wlan
            print("WiFi station connection failed. Retrying...")
            sleep(3)

    def start_wifi(self):
        import network
        from time import sleep

        mode = self.config.get("mode", "ap")
        ssid = self.config["ssid"]
        password = self.config["password"]

        if mode == "sta":
            self.wlan = self.connect_wifi_sta()
            return self.wlan

        wlan = network.WLAN(network.AP_IF)
        wlan.active(True)
        wlan.config(essid=ssid, password=password)
        sleep(1)
        print("WiFi AP:", ssid)
        print("WiFi AP IP:", wlan.ifconfig()[0])
        self.wlan = wlan
        return wlan

    def ensure_wifi(self):
        if self.config.get("mode", "ap") != "sta":
            return
        if self.wlan is None or not self.wlan.isconnected():
            print("WiFi disconnected. Reconnecting...")
            self.wlan = self.connect_wifi_sta()

    def serve_forever(self):
        import socket

        self.start_wifi()
        address = socket.getaddrinfo(self.config.get("host", "0.0.0.0"), self.config.get("port", 80))[0][-1]

        server = socket.socket()
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind(address)
        server.listen(2)
        try:
            server.settimeout(2)
        except Exception:
            pass
        print("Web controller listening on", address)

        while True:
            self.ensure_wifi()
            try:
                client, _ = server.accept()
            except OSError:
                continue
            try:
                request = client.recv(1024).decode()
                request_line = request.split("\r\n", 1)[0]
                path, params = parse_request_path(request_line)

                if path.startswith("/api/"):
                    status, content_type, body = self.api_response(path, params)
                else:
                    status = 200
                    content_type = "text/html"
                    if path == "/debug":
                        filename = self.config.get("debug_html_file", "debug.html")
                    else:
                        filename = self.config.get("user_html_file", "user.html")
                    body = load_html(filename)

                client.sendall(self.http_response(status, content_type, body).encode())
            except Exception as error:
                body = '{"ok":false,"error":"' + str(error) + '"}'
                client.sendall(self.http_response(500, "application/json", body).encode())
            finally:
                client.close()


def run_web_controller(robot, config):
    WebController(robot, config).serve_forever()
