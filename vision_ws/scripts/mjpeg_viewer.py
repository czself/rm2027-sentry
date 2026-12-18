#!/usr/bin/env python3
import http.server
import socketserver
import threading
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CompressedImage

latest_jpeg = None
latest_seq = 0
cond = threading.Condition()


class ImgSub(Node):
    def __init__(self):
        super().__init__("mjpeg_web_viewer")
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(
            CompressedImage, "/detector/result_img/compressed", self.cb, qos
        )

    def cb(self, msg):
        global latest_jpeg, latest_seq
        with cond:
            latest_jpeg = bytes(msg.data)
            latest_seq += 1
            cond.notify_all()


class Handler(http.server.BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        pass

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            html = (
                "<!doctype html><html><head><meta charset=utf-8>"
                "<title>RM Vision Live</title>"
                "<style>body{margin:0;background:#111;display:flex;"
                "justify-content:center;align-items:center;height:100vh;}"
                "img{max-width:100vw;max-height:100vh;object-fit:contain;}</style></head>"
                '<body><img src="/stream"></body></html>'
            ).encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(html)))
            self.end_headers()
            self.wfile.write(html)
            return
        if self.path == "/stream":
            self.send_response(200)
            self.send_header("Cache-Control", "no-cache, private")
            self.send_header("Pragma", "no-cache")
            self.send_header(
                "Content-Type", "multipart/x-mixed-replace; boundary=frame"
            )
            self.end_headers()
            last_sent = -1
            try:
                while True:
                    with cond:
                        if latest_seq == last_sent:
                            cond.wait(timeout=1.0)
                        frame = latest_jpeg
                        seq = latest_seq
                    if frame is None or seq == last_sent:
                        continue
                    last_sent = seq
                    header = (
                        b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                        + str(len(frame)).encode()
                        + b"\r\n\r\n"
                    )
                    self.wfile.write(header + frame + b"\r\n")
            except (BrokenPipeError, ConnectionResetError):
                return
        self.send_error(404)


class ThreadedHTTPServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
    allow_reuse_address = True
    daemon_threads = True


def main():
    rclpy.init()
    node = ImgSub()
    server = ThreadedHTTPServer(("0.0.0.0", 8080), Handler)
    t = threading.Thread(target=server.serve_forever, daemon=True)
    t.start()
    try:
        rclpy.spin(node)
    finally:
        server.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
