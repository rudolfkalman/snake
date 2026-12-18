#!/usr/bin/env python3
"""Relay a Windows browser's Gamepad API input to ROS /joy for simulation tests.

Run ``serve`` in a port-published Docker container and ``publish`` in the
Gazebo container. No software needs to be installed on Windows.
"""

import argparse
import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.request import urlopen


PAGE = """<!doctype html><html lang=\"ja\"><meta charset=\"utf-8\">
<title>Snake controller bridge</title>
<h1>Snake controller bridge</h1>
<p>Windows に Bluetooth 接続したコントローラーのボタンを押してください。</p>
<p id=\"status\">コントローラーを待っています</p>
<pre id=\"echo\">axes / buttons: -</pre>
<p>このページを開いている間だけ /joy に入力を送ります。終了するときはページを閉じてください。</p>
<script>
const status = document.getElementById('status');
const echo = document.getElementById('echo');
let sending = false;
setInterval(async () => {
  if (sending) return;
  const pad = [...navigator.getGamepads()].find(p => p && p.connected);
  if (!pad) { status.textContent = 'コントローラーを待っています。ボタンを押してください。'; return; }
  if (pad.mapping !== 'standard') {
    status.textContent = `${pad.id}: 標準 Gamepad マッピングがありません`;
    return;
  }
  echo.textContent = `axes: ${[...pad.axes].map(v => v.toFixed(2)).join(', ')}\nbuttons: ${pad.buttons.map((b, i) => `${i}:${b.value.toFixed(2)}`).join(' ')}`;
  sending = true;
  try {
    const response = await fetch('/update', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({axes: [...pad.axes], buttons: pad.buttons.map(b => b.value)})
    });
    status.textContent = response.ok ? `${pad.id}: 送信中` : '送信エラー';
  } catch (error) { status.textContent = `接続エラー: ${error}`; }
  finally { sending = false; }
}, 50);
</script></html>""".encode("utf-8")


def clamp(value):
    value = float(value)
    if not math.isfinite(value):
        raise ValueError("non-finite gamepad value")
    return max(-1.0, min(1.0, value))


def convert_gamepad(raw):
    axes = raw["axes"]
    buttons = raw["buttons"]
    if len(axes) < 4 or len(buttons) < 17:
        raise ValueError("standard gamepad needs four axes and 17 buttons")
    a = [clamp(value) for value in axes[:4]]
    b = [clamp(value) for value in buttons[:17]]
    # Browser standard order differs from the SDL Joy order used by snake_controller.
    ros_axes = [a[0], a[1], 1 - 2 * max(0, b[6]), a[2], a[3],
                1 - 2 * max(0, b[7]), b[15] - b[14], b[12] - b[13]]
    ros_buttons = [int(b[i] >= 0.5) for i in
                   (0, 1, 3, 2, 4, 5, 6, 7, 8, 9, 16, 10, 11)]
    return {"axes": ros_axes, "buttons": ros_buttons}


class State:
    def __init__(self):
        self.lock = threading.Lock()
        self.joy = None
        self.updated = 0.0
        self.sequence = 0

    def update(self, joy):
        with self.lock:
            self.joy = joy
            self.updated = time.monotonic()
            self.sequence += 1

    def snapshot(self):
        with self.lock:
            return {"joy": self.joy,
                    "age_ms": (time.monotonic() - self.updated) * 1000,
                    "sequence": self.sequence}


def serve(port):
    state = State()

    class Handler(BaseHTTPRequestHandler):
        def send_bytes(self, status, data, content_type):
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if self.path == "/":
                self.send_bytes(200, PAGE, "text/html; charset=utf-8")
            elif self.path == "/state":
                self.send_bytes(200, json.dumps(state.snapshot()).encode(),
                                "application/json")
            else:
                self.send_error(404)

        def do_POST(self):
            if self.path != "/update":
                self.send_error(404)
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length <= 4096:
                    raise ValueError("invalid body length")
                joy = convert_gamepad(json.loads(self.rfile.read(length)))
            except (ValueError, KeyError, TypeError, json.JSONDecodeError):
                self.send_error(400)
                return
            state.update(joy)
            self.send_bytes(204, b"", "text/plain")

    server = ThreadingHTTPServer(("0.0.0.0", port), Handler)
    print(f"Gamepad browser server listening on port {port}", flush=True)
    server.serve_forever()


def publish(url, max_age_ms):
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Joy

    rclpy.init()
    node = Node("browser_joy_bridge")
    publisher = node.create_publisher(Joy, "/joy", 10)
    last_sequence = 0

    def poll():
        nonlocal last_sequence
        try:
            with urlopen(url, timeout=0.15) as response:
                state = json.load(response)
            if state["joy"] is None or state["age_ms"] > max_age_ms:
                return
            if state["sequence"] == last_sequence:
                return
            last_sequence = state["sequence"]
            message = Joy()
            message.header.stamp = node.get_clock().now().to_msg()
            message.axes = state["joy"]["axes"]
            message.buttons = state["joy"]["buttons"]
            publisher.publish(message)
        except (OSError, ValueError, KeyError) as error:
            node.get_logger().warn(f"Browser gamepad relay unavailable: {error}",
                                   throttle_duration_sec=5.0)

    node.create_timer(0.05, poll)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("serve", "publish"))
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--url", default="http://172.17.0.2:8765/state")
    parser.add_argument("--max-age-ms", type=float, default=1200)
    args = parser.parse_args()
    if args.mode == "serve":
        serve(args.port)
    else:
        publish(args.url, args.max_age_ms)
