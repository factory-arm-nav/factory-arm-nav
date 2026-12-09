#!/usr/bin/env python3
"""Display the sorting debug image in a browser without a Qt window."""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from threading import Thread

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def main():
    rclpy.init()
    node = rclpy.create_node("sorting_browser_preview")
    bridge = CvBridge()
    latest_frame = None

    def receive(message):
        nonlocal latest_frame
        image = bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
        success, encoded = cv2.imencode(".jpg", image)
        if success:
            latest_frame = encoded.tobytes()

    node.create_subscription(Image, "/vision/debug_image", receive, qos_profile_sensor_data)

    class PreviewHandler(BaseHTTPRequestHandler):
        def do_GET(self):
            frame = latest_frame
            if self.path == "/":
                body = b"""<!doctype html><title>Sorting camera</title>
<h1>Sorting camera</h1><p id="status">Waiting for /vision/debug_image</p>
<img id="camera" alt="Sorting debug camera" hidden>
<script>
const camera = document.getElementById('camera');
const status = document.getElementById('status');
camera.onload = () => { camera.hidden = false; status.hidden = true; };
camera.onerror = () => { status.hidden = false; };
setInterval(() => { camera.src = '/frame.jpg?' + Date.now(); }, 250);
</script>"""
                self.send_payload(200, "text/html; charset=utf-8", body)
            elif self.path.startswith("/frame.jpg") and frame is not None:
                self.send_payload(200, "image/jpeg", frame)
            else:
                self.send_payload(404, "text/plain", b"No frame available")

        def send_payload(self, status, content_type, body):
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *_):
            pass

    try:
        # Keep the preview available only through the local machine.
        with ThreadingHTTPServer(("127.0.0.1", 8765), PreviewHandler) as server:
            thread = Thread(target=server.serve_forever)
            thread.start()
            try:
                print("Open http://localhost:8765 in your Windows browser.", flush=True)
                rclpy.spin(node)
            finally:
                server.shutdown()
                thread.join()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
