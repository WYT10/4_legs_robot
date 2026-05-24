from config import TEST_CONFIG


FALLBACK_HTML = """<!doctype html>
<html>
<head><meta name="viewport" content="width=device-width,initial-scale=1"><title>Pico Robot</title></head>
<body>
<h1>Pico Robot Controller</h1>
<p>mobile.html was not found on the Pico.</p>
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
        self.joystick = {
            "move_x": 0,
            "move_y": 0,
            "body_z": 0,
            "turn": 0,
        }

    def leg_json(self, name):
        config = self.robot.leg_config(name)
        geometry = config["geometry"]
        return "{" + ",".join([
            '"channels":{}'.format(json_tuple(config["channels"])),
            '"home_xyz":{}'.format(json_tuple(config["home_xyz"])),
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
            '"joystick":{}'.format(self.joystick_json()),
        ]) + "}"

    def joystick_json(self):
        return "{" + ",".join([
            json_pair("move_x", self.joystick["move_x"]),
            json_pair("move_y", self.joystick["move_y"]),
            json_pair("body_z", self.joystick["body_z"]),
            json_pair("turn", self.joystick["turn"]),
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

    def joystick_update_json(self, params):
        self.joystick["move_x"] = float_param(params, "move_x", 0)
        self.joystick["move_y"] = float_param(params, "move_y", 0)
        self.joystick["body_z"] = float_param(params, "body_z", 0)
        self.joystick["turn"] = float_param(params, "turn", 0)
        return "{" + ",".join([json_pair("ok", True), '"joystick":{}'.format(self.joystick_json())]) + "}"

    def api_response(self, path, params):
        try:
            if path == "/api/status":
                return 200, "application/json", self.status_json()
            if path == "/api/move":
                return 200, "application/json", self.move_json(params)
            if path == "/api/home":
                return 200, "application/json", self.home_json(params)
            if path == "/api/stand":
                return 200, "application/json", self.stand_json(params)
            if path == "/api/ik":
                return 200, "application/json", self.ik_json(params)
            if path == "/api/servo":
                return 200, "application/json", self.servo_json(params)
            if path == "/api/joystick":
                return 200, "application/json", self.joystick_update_json(params)
            return 404, "application/json", '{"ok":false,"error":"Unknown API"}'
        except Exception as error:
            return 400, "application/json", '{"ok":false,"error":"' + str(error) + '"}'

    def http_response(self, status, content_type, body):
        reason = "OK" if status == 200 else "Error"
        return (
            "HTTP/1.1 {} {}\r\n"
            "Content-Type: {}\r\n"
            "Connection: close\r\n"
            "Content-Length: {}\r\n"
            "\r\n"
            "{}"
        ).format(status, reason, content_type, len(body), body)

    def start_wifi(self):
        import network
        from time import sleep

        mode = self.config.get("mode", "ap")
        ssid = self.config["ssid"]
        password = self.config["password"]

        if mode == "sta":
            wlan = network.WLAN(network.STA_IF)
            wlan.active(True)
            wlan.connect(ssid, password)
            for _ in range(30):
                if wlan.isconnected():
                    break
                sleep(1)
            if not wlan.isconnected():
                raise RuntimeError("WiFi station connection failed")
            print("WiFi station IP:", wlan.ifconfig()[0])
            return wlan

        wlan = network.WLAN(network.AP_IF)
        wlan.active(True)
        wlan.config(essid=ssid, password=password)
        sleep(1)
        print("WiFi AP:", ssid)
        print("WiFi AP IP:", wlan.ifconfig()[0])
        return wlan

    def serve_forever(self):
        import socket

        self.start_wifi()
        address = socket.getaddrinfo(self.config.get("host", "0.0.0.0"), self.config.get("port", 80))[0][-1]

        server = socket.socket()
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind(address)
        server.listen(2)
        print("Web controller listening on", address)

        while True:
            client, _ = server.accept()
            try:
                request = client.recv(1024).decode()
                request_line = request.split("\r\n", 1)[0]
                path, params = parse_request_path(request_line)

                if path.startswith("/api/"):
                    status, content_type, body = self.api_response(path, params)
                else:
                    status = 200
                    content_type = "text/html"
                    body = load_html(self.config.get("html_file", "mobile.html"))

                client.sendall(self.http_response(status, content_type, body).encode())
            except Exception as error:
                body = '{"ok":false,"error":"' + str(error) + '"}'
                client.sendall(self.http_response(500, "application/json", body).encode())
            finally:
                client.close()


def run_web_controller(robot, config):
    WebController(robot, config).serve_forever()
