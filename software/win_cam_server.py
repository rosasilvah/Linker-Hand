#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Windows camera streaming (MJPEG over HTTP): run on the Windows PC to stream the camera feed to the LinkerHand GUI on Linux.

Install (Windows PowerShell / CMD, once):
    pip install opencv-python
Run:
    python win_cam_server.py               # default camera 0, port 8080, 640x480
    python win_cam_server.py --cam 1 --port 8080 --width 1280 --height 720
Then set  camera_url: http://<Windows LAN IP>:8080/video  in hand_config.yaml on the Linux side.
Open http://<Windows IP>:8080/ in a browser to preview. If it cannot connect, check that Windows Firewall allows the port (a prompt appears on first run; choose "Allow").
"""
import argparse
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2

ap = argparse.ArgumentParser()
ap.add_argument("--cam", type=int, default=0, help="camera index (0 = first)")
ap.add_argument("--port", type=int, default=8080)
ap.add_argument("--width", type=int, default=640)
ap.add_argument("--height", type=int, default=480)
ap.add_argument("--fps", type=int, default=30)
ap.add_argument("--quality", type=int, default=75, help="JPEG quality 1-100")
args = ap.parse_args()

_latest = {"jpg": None, "n": 0}
_lock = threading.Condition()


def capture_loop():
    # On Windows, CAP_DSHOW opens faster and is more stable
    cap = cv2.VideoCapture(args.cam, cv2.CAP_DSHOW)
    if not cap.isOpened():
        cap = cv2.VideoCapture(args.cam)
    if not cap.isOpened():
        raise SystemExit(f"Cannot open camera {args.cam}; try --cam 1 / 2")
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    cap.set(cv2.CAP_PROP_FPS, args.fps)
    period = 1.0 / max(1, args.fps)
    print(f"Camera {args.cam} opened: {int(cap.get(3))}x{int(cap.get(4))}")
    while True:
        t0 = time.time()
        ok, frame = cap.read()
        if not ok:
            time.sleep(0.05); continue
        ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, args.quality])
        if ok:
            with _lock:
                _latest["jpg"] = buf.tobytes(); _latest["n"] += 1
                _lock.notify_all()
        dt = time.time() - t0
        if dt < period:
            time.sleep(period - dt)


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):  # quiet
        pass

    def do_GET(self):
        if self.path.startswith("/video"):
            self.send_response(200)
            self.send_header("Age", "0"); self.send_header("Cache-Control", "no-cache, private")
            self.send_header("Pragma", "no-cache")
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=FRAME")
            self.end_headers()
            last = -1
            try:
                while True:
                    with _lock:
                        _lock.wait_for(lambda: _latest["n"] != last, timeout=1.0)
                        jpg, last = _latest["jpg"], _latest["n"]
                    if jpg is None:
                        continue
                    self.wfile.write(b"--FRAME\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(jpg)).encode() + b"\r\n\r\n")
                    self.wfile.write(jpg); self.wfile.write(b"\r\n")
            except (BrokenPipeError, ConnectionResetError):
                pass
        elif self.path.startswith("/snapshot"):
            with _lock:
                jpg = _latest["jpg"]
            if jpg is None:
                self.send_response(503); self.end_headers(); return
            self.send_response(200); self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(jpg))); self.end_headers(); self.wfile.write(jpg)
        else:
            html = b"<html><body style='margin:0;background:#111'><img src='/video' style='max-width:100%'></body></html>"
            self.send_response(200); self.send_header("Content-Type", "text/html")
            self.send_header("Content-Length", str(len(html))); self.end_headers(); self.wfile.write(html)


def lan_ips():
    ips = set()
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ips.add(info[4][0])
    except Exception:
        pass
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.connect(("8.8.8.8", 80)); ips.add(s.getsockname()[0]); s.close()
    except Exception:
        pass
    return sorted(i for i in ips if not i.startswith("127."))


if __name__ == "__main__":
    threading.Thread(target=capture_loop, daemon=True).start()
    srv = ThreadingHTTPServer(("0.0.0.0", args.port), Handler)
    print("Stream URL (set as camera_url in hand_config.yaml on the Linux side):")
    for ip in lan_ips() or ["<this-PC-IP>"]:
        print(f"    http://{ip}:{args.port}/video")
    print("Ctrl+C to stop")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
