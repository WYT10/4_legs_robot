import camera
import socket
import gc
from time import sleep
import cam_config as cc
from auth import AP, PW
from wifi_connection import wifi_connect

# Minimal local stream:
#   http://<printed-ip>/stream
#
# This keeps your old driver API:
#   camera.conf(integer_key, value)
#   camera.init()
#
# Main stability change:
#   WiFi connects first while camera is off.
#   This avoids the exact brownout transition you just saw:
#   "Camera ready?: True" -> WiFi startup -> brownout.

STREAM_PATH = "/stream"
STREAM_PORT = 80
BOUNDARY = "frame"

# Start with old known-good frame size.
FRAME_SIZE = cc.FRAMESIZE_240X240

# Old code used config JPEG_QUALITY=10 then camera.quality(5).
# Use 10 at config, and 8 after init: still compact but less aggressive than 5.
JPEG_QUALITY_CONF = 10
JPEG_QUALITY_RUNTIME = 8


def write(sock, data):
    try:
        sock.write(data)
    except AttributeError:
        sock.send(data)


def request_path(req):
    try:
        line = req.split(b"\r\n", 1)[0]
        parts = line.split()
        if len(parts) >= 2:
            return parts[1].decode().split("?", 1)[0]
    except Exception:
        pass
    return ""


def init_camera():
    try:
        camera.deinit()
    except Exception:
        pass

    sleep(0.5)
    gc.collect()

    # Exact old camera configuration style.
    cc.configure(camera, cc.ai_thinker)
    camera.conf(cc.FRAMESIZE, FRAME_SIZE)
    camera.conf(cc.JPEG_QUALITY, JPEG_QUALITY_CONF)

    sleep(1)
    cam = camera.init()
    print("Camera ready?: ", cam)

    if cam:
        try:
            camera.contrast(1)
        except Exception:
            pass
        try:
            camera.speffect(0)
        except Exception:
            pass
        try:
            camera.quality(JPEG_QUALITY_RUNTIME)
        except Exception:
            pass

    gc.collect()
    return cam


def send_stream(client):
    write(client, (
        "HTTP/1.1 200 OK\r\n"
        "Content-Type: multipart/x-mixed-replace; boundary={}\r\n"
        "Cache-Control: no-store, no-cache, must-revalidate, max-age=0\r\n"
        "Pragma: no-cache\r\n"
        "Connection: close\r\n"
        "\r\n"
    ).format(BOUNDARY).encode())

    n = 0

    while True:
        img = camera.capture()
        if not img:
            continue

        write(client, (
            "--{}\r\n"
            "Content-Type: image/jpeg\r\n"
            "Content-Length: {}\r\n"
            "\r\n"
        ).format(BOUNDARY, len(img)).encode())

        write(client, img)
        write(client, b"\r\n")

        img = None
        n += 1
        if n & 31 == 0:
            gc.collect()


def serve_forever():
    # WiFi first. Camera is still off here.
    con = wifi_connect(AP, PW)

    if not con:
        print("WiFi not connected.")
        print("System not ready. Please restart")
        return

    print("WiFi ready")
    print(con)

    cam = init_camera()
    if not cam:
        print("Camera not ready. Please do machine.reset()")
        print("System not ready. Please restart")
        return

    addr = socket.getaddrinfo("0.0.0.0", STREAM_PORT)[0][-1]
    server = socket.socket()
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(addr)
    server.listen(1)

    print("Stream: http://{}{}".format(con[0], STREAM_PATH))
    print("Listening:", addr)

    while True:
        client = None
        try:
            client, remote = server.accept()
            print("client:", remote)
            req = client.recv(512)

            if request_path(req) == STREAM_PATH:
                send_stream(client)
            else:
                body = b"Use /stream\n"
                write(client, (
                    "HTTP/1.1 404 Not Found\r\n"
                    "Content-Type: text/plain\r\n"
                    "Content-Length: {}\r\n"
                    "Connection: close\r\n"
                    "\r\n"
                ).format(len(body)).encode())
                write(client, body)

        except Exception as e:
            print("client closed:", e)

        finally:
            try:
                if client:
                    client.close()
            except Exception:
                pass
            gc.collect()


serve_forever()
