# -*- coding: utf-8 -*-
"""
Hand-tracking sub-page: local camera (or Windows camera MJPEG stream) -> MediaPipe hand landmarks -> 6 joint targets -> drive LinkerHand.
"""
import os
import sys
import time
from typing import Dict, List, Optional

import numpy as np
from PyQt5.QtCore import Qt, QThread, pyqtSignal, QTimer
from PyQt5.QtGui import QImage, QPixmap
from PyQt5.QtWidgets import (QWidget, QVBoxLayout, QHBoxLayout, QGridLayout, QLabel, QPushButton, QLineEdit,
                             QCheckBox, QComboBox, QSlider, QGroupBox, QProgressBar, QSizePolicy, QSpinBox,
                             QApplication, QMessageBox)

try:
    import cv2
    HAS_CV = True
except Exception:
    HAS_CV = False

from hand_tracker import HandTracker, JOINT_NAMES, HAS_MP
import threading
import urllib.request


class MjpegReader(threading.Thread):
    """Background thread that keeps reading the MJPEG stream and keeps only the latest frame (drops backlog), avoiding VideoCapture buffering latency."""

    def __init__(self, url: str):
        super().__init__(daemon=True)
        self.url = url
        self.frame = None
        self.frame_id = 0
        self.error = None
        self.connected = False
        self._stop = False
        self._cv = threading.Condition()

    def stop(self):
        self._stop = True

    def latest(self, timeout=1.0):
        """Block until a new frame arrives (returns the frame or None)."""
        with self._cv:
            last = getattr(self, "_taken", -1)
            self._cv.wait_for(lambda: self.frame_id != last or self._stop, timeout=timeout)
            if self.frame_id == last or self.frame is None:
                return None
            self._taken = self.frame_id
            return self.frame

    def run(self):
        import numpy as np
        while not self._stop:
            try:
                req = urllib.request.Request(self.url, headers={"User-Agent": "linkerhand-gui"})
                opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))   # direct LAN connection, bypass system proxy
                resp = opener.open(req, timeout=5)
                self.connected = True; self.error = None
                buf = bytearray()
                while not self._stop:
                    chunk = resp.read(16384)
                    if not chunk:
                        raise ConnectionError("stream closed")
                    buf += chunk
                    # take the last complete JPEG in the buffer (drop older ones)
                    end = buf.rfind(b"\xff\xd9")
                    if end < 0:
                        if len(buf) > 4_000_000: buf.clear()
                        continue
                    start = buf.rfind(b"\xff\xd8", 0, end)
                    if start < 0:
                        continue
                    jpg = bytes(buf[start:end + 2]); del buf[:end + 2]
                    frame = cv2.imdecode(np.frombuffer(jpg, dtype=np.uint8), cv2.IMREAD_COLOR)
                    if frame is None:
                        continue
                    with self._cv:
                        self.frame = frame; self.frame_id += 1; self._cv.notify_all()
            except Exception as e:
                self.connected = False; self.error = str(e)
                for _ in range(20):
                    if self._stop: break
                    time.sleep(0.1)


JOINT_EN = ["Thumb flex", "Thumb abd.", "Index", "Middle", "Ring", "Pinky"]
VIDEO_HINT_EN = "Not connected\n\nClick \"Connect\" to use this computer's camera (source 0)\nAnother camera index or a Windows stream URL http://<IP>:8080/video also works"


class CameraWorker(QThread):
    frame_ready = pyqtSignal(QImage)
    values_ready = pyqtSignal(dict)
    status = pyqtSignal(str, str)      # level, msg

    def __init__(self, url: str, model_path: str, calib_path: str, parent=None, backend: str = "mediapipe", cfg: dict = None):
        super().__init__(parent)
        self.backend = backend
        self.cfg = cfg or {}
        self.url = url
        self.model_path = model_path
        self.calib_path = calib_path
        self.mirror = False
        self.want_hand = "any"
        self.ema = 0.5
        self._running = False
        self.tracker: Optional[HandTracker] = None
        self._pending_calib: Optional[str] = None
        self.frame_size = (0, 0)

    def request_calib(self, kind: str):
        self._pending_calib = kind

    def stop(self):
        self._running = False
        self.wait(3000)

    def run(self):
        self._running = True
        try:
            self.status.emit("info", f"Initializing detector backend {self.backend} (first run may download a model)…")
            self.tracker = HandTracker(self.model_path, num_hands=1, calib_path=self.calib_path, ema=self.ema,
                                       backend=self.backend, cfg=self.cfg)
        except Exception as e:
            self.status.emit("error", f"Detector backend {self.backend} failed to initialize" + f": {e}"); return
        while self._running:
            src = self.url
            reader = None; cap = None
            if src.isdigit():
                if sys.platform == "darwin":
                    cap = cv2.VideoCapture(int(src), cv2.CAP_AVFOUNDATION)
                else:
                    cap = cv2.VideoCapture(int(src))
                cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                if not cap.isOpened():
                    hint = " (macOS: System Settings → Privacy & Security → Camera, allow this app / Terminal)" if sys.platform == "darwin" else ""
                    self.status.emit("error", "Cannot open local camera" + f" {src}" + hint); time.sleep(3); continue
            else:
                reader = MjpegReader(src); reader.start()
                t0 = time.time()
                while self._running and not reader.connected and time.time() - t0 < 6:
                    time.sleep(0.1)
                if not reader.connected:
                    self.status.emit("error", f"Cannot open video source {src}: {reader.error} (check the Windows streaming script / IP / firewall), retrying…")
                    reader.stop(); time.sleep(2); continue
            self.status.emit("info", "Connected to video source" + f" {src}")
            fail = 0
            while self._running:
                if cap is not None:
                    ok, frame = cap.read()
                    if not ok: frame = None
                else:
                    frame = reader.latest(timeout=1.0)
                    if frame is None and not reader.connected:
                        self.status.emit("warning", f"Stream interrupted: {reader.error}, reconnecting…"); break
                if frame is None:
                    fail += 1
                    if fail > 50:
                        self.status.emit("warning", "No frames from the stream, reconnecting…"); break
                    continue
                fail = 0
                self.tracker.ema = self.ema
                annotated, res = self.tracker.process(frame, want_hand=self.want_hand, mirror=self.mirror)
                if self._pending_calib and self.tracker.last_angles:
                    kind = self._pending_calib; self._pending_calib = None
                    if kind == "open":
                        self.tracker.calib.set_open(self.tracker.last_angles)
                    elif kind == "fist":
                        self.tracker.calib.set_fist(self.tracker.last_angles)
                    elif kind == "reset":
                        self.tracker.calib.reset()
                    self.tracker.calib.save()
                    self.status.emit("info", f"Calibration [{kind}] recorded" + ": " +
                                     ", ".join(f"{k}={v[0]:.2f}~{v[1]:.2f}" for k, v in self.tracker.calib.ranges.items()))
                elif self._pending_calib == "reset":
                    self._pending_calib = None; self.tracker.calib.reset(); self.tracker.calib.save()
                    self.status.emit("info", "Calibration reset to defaults")
                h, w = annotated.shape[:2]
                self.frame_size = (w, h)
                rgb = cv2.cvtColor(annotated, cv2.COLOR_BGR2RGB)
                img = QImage(rgb.data, w, h, 3 * w, QImage.Format_RGB888).copy()
                self.frame_ready.emit(img)
                if res:
                    self.values_ready.emit(res)
            if reader: reader.stop()
            if cap: cap.release()
        if self.tracker:
            self.tracker.close()


class TrackingPage(QWidget):
    """set_actual(pos) is called by the main window during status polling; the drive_pose signal is connected to apply_tracked_pose by the main window."""
    drive_pose = pyqtSignal(list)
    values_seen = pyqtSignal(list, float)     # every tracker result (values 0–255, jitter σ), for the evaluation recorder

    def __init__(self, cfg: dict, model_dir: str, make_hand3d, log, parent=None):
        super().__init__(parent)
        self.cfg = cfg
        self.log = log
        self.model_path = os.path.join(model_dir, "hand_landmarker.task")
        self.calib_path = os.path.join(model_dir, "tracking_calib.json")
        self.worker: Optional[CameraWorker] = None
        self._mac_cam_ok = set()          # macOS camera indices already authorized and opened once
        self.last_values: Optional[List[int]] = None
        self._last_drive_t = 0.0
        self._last_sent = None
        self._dir = [0] * 6
        self.hand3d = None
        self.build(make_hand3d)

    # ---------------- UI ----------------
    def build(self, make_hand3d):
        root = QHBoxLayout(self); root.setContentsMargins(0, 0, 0, 0); root.setSpacing(12)

        # Left: video + controls
        left = QVBoxLayout(); left.setSpacing(10)
        vid_grp = QGroupBox(); vid_grp.setTitle("Camera (local camera → hand keypoints)")
        vl = QVBoxLayout(vid_grp)
        self.video = QLabel(VIDEO_HINT_EN)
        self.video.setAlignment(Qt.AlignCenter)
        self.video.setMinimumSize(640, 400)
        self.video.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.video.setStyleSheet("background:#1C1C1E; color:#8E8E93; border-radius:12px; font-size:14px;")
        vl.addWidget(self.video, 1)
        left.addWidget(vid_grp, 1)

        ctl = QGroupBox(); ctl.setTitle("Tracking controls")
        g = QGridLayout(ctl); g.setHorizontalSpacing(10); g.setVerticalSpacing(8)

        def L(en):
            w = QLabel(); w.setText(en); return w

        g.addWidget(L("Video source:"), 0, 0)
        self.url_edit = QLineEdit(str(self.cfg.get("camera_url", 0)))
        self.url_edit.setPlaceholderText("0 = this computer's camera (1, 2… others) or http://<IP>:8080/video")
        g.addWidget(self.url_edit, 0, 1, 1, 3)
        self.btn_conn = QPushButton("Connect"); self.btn_conn.setProperty("category", "primary"); self.btn_conn.clicked.connect(self.toggle_connect)
        g.addWidget(self.btn_conn, 0, 4)

        g.addWidget(L("Detector:"), 1, 0)
        self.algo_combo = QComboBox()
        for en, data in (("MediaPipe (3D, fast)", "mediapipe"),
                         ("RTMPose (2D, low noise)", "rtmpose"),
                         ("YOLO-pose (bring your own weights)", "yolo")):
            self.algo_combo.addItem(en, data)
        cur = str(self.cfg.get("tracker_backend", "mediapipe"))
        self.algo_combo.setCurrentIndex(max(0, self.algo_combo.findData(cur)))
        self.algo_combo.setToolTip("Takes effect on the next Connect. RTMPose needs pip install rtmlib onnxruntime; YOLO needs ultralytics + yolo_weights in hand_config.yaml")
        g.addWidget(self.algo_combo, 1, 1, 1, 2)
        self.algo_combo.currentIndexChanged.connect(
            lambda _i: self.status_lbl.setText("Selected " + self.algo_combo.currentText() +
                                               " — click Connect (or disconnect and reconnect) to apply"))
        g.addWidget(L("Track which hand:"), 2, 0)
        self.hand_combo = QComboBox(); self.hand_combo.addItems(["any", "left", "right"])
        self.hand_combo.setCurrentText(str(self.cfg.get("track_hand", "any")))
        self.hand_combo.currentTextChanged.connect(self._push_opts)
        g.addWidget(self.hand_combo, 2, 1)
        self.chk_mirror = QCheckBox(); self.chk_mirror.setText("Mirror image")
        self.chk_mirror.setChecked(bool(self.cfg.get("mirror", True))); self.chk_mirror.toggled.connect(self._push_opts)
        g.addWidget(self.chk_mirror, 2, 2)
        g.addWidget(L("Smoothing:"), 2, 3)
        self.ema_slider = QSlider(Qt.Horizontal); self.ema_slider.setRange(5, 100); self.ema_slider.setValue(int(float(self.cfg.get("ema", 0.6)) * 100))
        self.ema_slider.valueChanged.connect(self._push_opts)
        self.ema_slider.setToolTip("One-Euro filter cutoff: lower = smoother but laggier (20–40 recommended)")
        g.addWidget(self.ema_slider, 2, 4)

        g.addWidget(L("Calibration:"), 3, 0)
        b_open = QPushButton(); b_open.setText("Record \"open\"")
        b_open.setToolTip("Click with the palm fully open and the thumb spread out")
        b_open.clicked.connect(lambda: self._calib("open"))
        b_fist = QPushButton(); b_fist.setText("Record \"fist\"")
        b_fist.setToolTip("Click with a closed fist and the thumb against the palm")
        b_fist.clicked.connect(lambda: self._calib("fist"))
        b_reset = QPushButton(); b_reset.setText("Reset calibration"); b_reset.clicked.connect(lambda: self._calib("reset"))
        g.addWidget(b_open, 3, 1); g.addWidget(b_fist, 3, 2); g.addWidget(b_reset, 3, 3)

        self.chk_drive = QCheckBox(); self.chk_drive.setText("Drive the robot hand (send tracked values live)")
        self.chk_drive.setStyleSheet("font-weight:600;")
        g.addWidget(self.chk_drive, 4, 0, 1, 3)
        g.addWidget(L("Send rate Hz:"), 4, 3)
        self.rate_spin = QSpinBox(); self.rate_spin.setRange(1, 30); self.rate_spin.setValue(int(self.cfg.get("drive_rate_hz", 20)))
        g.addWidget(self.rate_spin, 4, 4)
        g.addWidget(L("Deadband (counts):"), 5, 0)
        self.dead_spin = QSpinBox(); self.dead_spin.setRange(0, 40); self.dead_spin.setValue(int(self.cfg.get("deadband", 4)))
        self.dead_spin.setToolTip("Changes smaller than this (vs. the last sent value) are not sent; suppresses jitter at rest")
        g.addWidget(self.dead_spin, 5, 1)
        g.addWidget(L("Max step:"), 5, 2)
        self.slew_spin = QSpinBox(); self.slew_spin.setRange(5, 255); self.slew_spin.setValue(int(self.cfg.get("slew", 80)))
        self.slew_spin.setToolTip("Maximum change per joint per send (slew limit; lower = gentler)")
        g.addWidget(self.slew_spin, 5, 3)
        self.status_lbl = QLabel("—"); self.status_lbl.setObjectName("Muted"); self.status_lbl.setWordWrap(True)
        g.addWidget(self.status_lbl, 6, 0, 1, 5)
        left.addWidget(ctl)
        root.addLayout(left, 3)

        # Right: 3D view + value comparison
        right = QVBoxLayout(); right.setSpacing(10)
        grp3d = QGroupBox(); grp3d.setTitle("3D (solid = robot measured, translucent = tracked target)")
        l3 = QVBoxLayout(grp3d); l3.setContentsMargins(6, 6, 6, 6)
        try:
            self.hand3d = make_hand3d()
            if self.hand3d is not None:
                l3.addWidget(self.hand3d, 1)
            else:
                l3.addWidget(L("3D unavailable"))
        except Exception as e:
            l3.addWidget(QLabel("3D unavailable" + f": {e}"))
        right.addWidget(grp3d, 2)

        tbl = QGroupBox(); tbl.setTitle("Tracked target / robot measured")
        tl = QGridLayout(tbl); tl.setHorizontalSpacing(8)
        self.bars_t: List[QProgressBar] = []; self.bars_a: List[QProgressBar] = []
        self.lbl_t: List[QLabel] = []; self.lbl_a: List[QLabel] = []
        tl.addWidget(QLabel(""), 0, 0); tl.addWidget(L("Tracked target"), 0, 1); tl.addWidget(L("Robot measured"), 0, 3)
        for i, en in enumerate(JOINT_EN):
            tl.addWidget(L(en), i + 1, 0)
            bt = QProgressBar(); bt.setRange(0, 255); bt.setFixedHeight(10); bt.setProperty("level", "warn")
            lt = QLabel("--"); lt.setMinimumWidth(30)
            ba = QProgressBar(); ba.setRange(0, 255); ba.setFixedHeight(10)
            la = QLabel("--"); la.setMinimumWidth(30)
            tl.addWidget(bt, i + 1, 1); tl.addWidget(lt, i + 1, 2); tl.addWidget(ba, i + 1, 3); tl.addWidget(la, i + 1, 4)
            self.bars_t.append(bt); self.lbl_t.append(lt); self.bars_a.append(ba); self.lbl_a.append(la)
        tl.setColumnStretch(1, 1); tl.setColumnStretch(3, 1)
        right.addWidget(tbl, 1)
        self.angle_lbl = QLabel("Features: --"); self.angle_lbl.setObjectName("Muted"); self.angle_lbl.setWordWrap(True)
        right.addWidget(self.angle_lbl)
        root.addLayout(right, 2)

    # ---------------- Logic ----------------
    def _mac_camera_ready(self, index: int) -> bool:
        """macOS: the camera permission prompt can only be triggered from the main thread (in a background thread OpenCV fails silently with no prompt).
        Open the camera once on the main thread to trigger the prompt (wait for the user to click "Allow"); on success, hand off to the background thread."""
        if index in self._mac_cam_ok:
            return True
        self.status_lbl.setText("Requesting camera access…")
        QApplication.processEvents()
        cap = cv2.VideoCapture(index, cv2.CAP_AVFOUNDATION)
        ok = cap.isOpened()
        cap.release()
        if ok:
            self._mac_cam_ok.add(index)
            return True
        msg = (f"Cannot open camera {index}.\n\nAllow \"LinkerHand Control\" (or Terminal / iTerm / VS Code when started "
                 f"from the command line) in System Settings → Privacy & Security → Camera, then click \"Connect\" again.\n\n"
                 f"The camera may also be in use by another app (Zoom, FaceTime…).")
        self.status_lbl.setText("Camera not authorized or unavailable")
        box = QMessageBox(QMessageBox.Warning, "Camera", msg, parent=self)
        open_btn = box.addButton("Open System Settings", QMessageBox.AcceptRole)
        box.addButton(QMessageBox.Close)
        box.exec_()
        if box.clickedButton() is open_btn:
            import subprocess
            subprocess.Popen(["open", "x-apple.systempreferences:com.apple.preference.security?Privacy_Camera"])
        return False

    def toggle_connect(self):
        if self.worker and self.worker.isRunning():
            self.worker.stop(); self.worker = None
            self.btn_conn.setText("Connect"); self.status_lbl.setText("Disconnected")
            self.video.setText(VIDEO_HINT_EN); return
        if not HAS_CV:
            self.status_lbl.setText("OpenCV missing (pip install opencv-python-headless)"); return
        if self.algo_combo.currentData() == "mediapipe" and (not HAS_MP or not os.path.exists(self.model_path)):
            self.status_lbl.setText("MediaPipe unavailable or model missing" + f" {self.model_path}"); return
        url = self.url_edit.text().strip()
        if sys.platform == "darwin" and url.isdigit() and not self._mac_camera_ready(int(url)):
            return
        backend = self.algo_combo.currentData()
        calib = self.calib_path.replace(".json", f"_{backend}.json")   # feature scales differ per backend, so calibration is stored separately
        self.worker = CameraWorker(url, self.model_path, calib, backend=backend, cfg=self.cfg)
        self.worker.frame_ready.connect(self.on_frame)
        self.worker.values_ready.connect(self.on_values)
        self.worker.status.connect(self.on_status)
        self._push_opts()
        self.worker.start()
        self.btn_conn.setText("Disconnect"); self.status_lbl.setText("Connecting to" + f" {url} …")

    def _push_opts(self, *_):
        if self.worker:
            self.worker.mirror = self.chk_mirror.isChecked()
            self.worker.want_hand = self.hand_combo.currentText()
            self.worker.ema = self.ema_slider.value() / 100.0

    def _calib(self, kind: str):
        if not self.worker:
            self.status_lbl.setText("Connect a video source first"); return
        self.worker.request_calib(kind)

    def on_status(self, level: str, msg: str):
        self.status_lbl.setText(msg)
        self.log(level, "[tracking] " + msg)

    def on_frame(self, img: QImage):
        pm = QPixmap.fromImage(img).scaled(self.video.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation)
        self.video.setPixmap(pm)

    def on_values(self, res: dict):
        vals = res["values"]
        self.last_values = vals
        self.values_seen.emit(list(vals), float(res.get("sigma", 0.0)))
        for i, v in enumerate(vals[:6]):
            self.bars_t[i].setValue(v); self.lbl_t[i].setText(str(v))
        ang = res.get("angles", {})
        names = JOINT_EN
        self.angle_lbl.setText(
            f"{res.get('backend', '?')} {res.get('infer_ms', 0):.0f}ms | {res.get('handedness', '?')} " + "hand" +
            f" | " + "jitter σ" + f"={res.get('sigma', 0):.1f} | " + "features" + ": " +
            "  ".join(f"{names[i]}={ang.get(k, 0):.2f}" for i, k in enumerate(JOINT_NAMES)))
        if self.hand3d is not None:
            self.hand3d.set_target(vals)
        if self.chk_drive.isChecked():
            now = time.time()
            if now - self._last_drive_t >= 1.0 / max(1, self.rate_spin.value()):
                dead, slew = self.dead_spin.value(), self.slew_spin.value()
                prev = self._last_sent
                if prev is None:
                    cmd = list(vals); self._dir = [0] * len(vals)
                else:
                    cmd = []
                    for i, (p, v) in enumerate(zip(prev, vals)):
                        d = v - p
                        s = (d > 0) - (d < 0)
                        # deadband + direction consistency: move only when past the deadband and in the same direction as the last trend, to suppress jitter
                        if abs(d) < dead or (s != self._dir[i] and abs(d) < 3 * dead):
                            cmd.append(p)
                        else:
                            step_ = max(-slew, min(slew, d))
                            nv = p + step_
                            nv = int(round(nv / 2.0) * 2)          # quantize to a multiple of 2
                            cmd.append(max(0, min(255, nv)))
                        self._dir[i] = s if abs(d) >= dead else self._dir[i]
                if prev is None or cmd != prev:
                    self._last_drive_t = now
                    self._last_sent = cmd
                    self.drive_pose.emit(list(cmd))

    def set_actual(self, pos: Optional[List[int]]):
        if not pos:
            return
        for i, v in enumerate(pos[:6]):
            self.bars_a[i].setValue(int(v)); self.lbl_a[i].setText(str(int(v)))
        if self.hand3d is not None:
            self.hand3d.set_actual(pos)

    def shutdown(self):
        if self.worker:
            self.worker.stop(); self.worker = None
