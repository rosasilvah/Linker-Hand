#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
LinkerHand control console (enhanced GUI) - this project's own code; the official SDK submodule is kept unmodified

Launch: bash tools/start_linkerhand_gui.sh   or   python3 gui_control.py
Config: hand_config.yaml
Refactored from the official example/gui_control/gui_control.py:
  * Per joint: target slider + spin box + actual-position bar + tracking error
  * Live status: position/torque/speed/touch readback, raw CAN frame monitor, link stats (tx/rx/errors/frame rate/response latency)
  * Grouped presets, adjustable cycle interval, pose record/replay, direct array send
  * Unified modern light theme
"""
import os, sys
sys.dont_write_bytecode = True   # do not write __pycache__ into the official SDK submodule
import time, json
import threading
from dataclasses import replace
from typing import List, Dict, Optional
from PyQt5.QtCore import Qt, pyqtSignal, QTimer, QObject
from PyQt5.QtWidgets import (
    QApplication, QWidget, QVBoxLayout, QHBoxLayout, QGridLayout, QFormLayout,
    QSlider, QLabel, QPushButton, QGroupBox, QScrollArea, QTabWidget,
    QFrame, QSplitter, QMessageBox, QTextEdit, QSpinBox, QProgressBar,
    QTableWidget, QTableWidgetItem, QHeaderView, QLineEdit, QListWidget,
    QAbstractItemView, QSizePolicy
)
from PyQt5.QtGui import QFont, QPainter, QColor, QBrush, QTextCursor
import yaml

current_dir = os.path.dirname(os.path.abspath(__file__))


def _find_dir(env_var, candidates, must_contain=None):
    """Locate a directory via env var -> candidate relative paths; supports both standalone-repo and monorepo layouts."""
    cands = []
    if os.environ.get(env_var):
        cands.append(os.environ[env_var])
    cands += [os.path.join(current_dir, c) for c in candidates]
    for d in cands:
        d = os.path.abspath(d)
        if os.path.isdir(d) and (must_contain is None or os.path.exists(os.path.join(d, must_contain))):
            return d
    return os.path.abspath(cands[-1])


# Official SDK (git submodule, kept unmodified)
#   standalone repo: third_party/linkerhand-python-sdk    monorepo: code/ecosystem/linkerhand-python-sdk
target_dir = _find_dir("LINKERHAND_SDK_DIR",
                       ["third_party/linkerhand-python-sdk", "../ecosystem/linkerhand-python-sdk"],
                       must_contain="LinkerHand")
sys.path.insert(0, target_dir)
sys.path.insert(0, os.path.join(target_dir, "example", "gui_control"))   # official preset table config/constants.py
sys.path.insert(0, current_dir)

from config.constants import _HAND_CONFIGS
from sdk_names import joint_en, preset_en, group_en
from hand3d_view import Hand3DView, find_urdf, HAS_GL
from tracking_page import TrackingPage
from motion_capture import MotionCapturePage
from eval_recorder import SessionRecorder, compute_metrics, summary_lines, compute_finger_test
from finger_test_page import FingerTestPage
from grasp_page import GraspPage
from PyQt5.QtWidgets import QStackedWidget, QButtonGroup
from LinkerHand.linker_hand_api import LinkerHandApi
from LinkerHand.utils.color_msg import ColorMsg
import l6_patch
l6_patch.apply(target_dir)

CONFIG_PATH = os.path.join(current_dir, "hand_config.yaml")


# ----------------------------------------------------------------------------
# Constants
# ----------------------------------------------------------------------------
LOOP_TIME_DEFAULT = 1000      # cycle action interval, ms
POLL_MS = 100                 # status polling period, ms
PUBLISH_MIN_MS = 30           # minimum position send interval, ms
KEEPALIVE_MS = 500            # keepalive send interval when position is unchanged, ms
BUS_STAT_MS = 1000            # link stats refresh period, ms
EVAL_POLL_MS = 25             # sampling period while recording (40 Hz, under the 50 Hz guidance). Sampling runs in its own thread:
                              # on the GUI thread a real-hand poll (~16 ms) plus redraws only managed one sample per ~85 ms
STEP_TEST = [("open", 255), ("half", 128)] * 3 + [("open", 255)]   # automatic step test: pose, value for every joint
STEP_HOLD_MS = 1200           # hold time of each step-test pose
FINGER_HOLD_MS = {50: 2500, 255: 1300}   # finger test: hold per close / open move, by speed setting (slow moves take longer)
# ---- Safety (added after the 2026-12-10 incident: a test drove thumb abduction into its mechanical stop) ----
# Measured on the real L6: thumb abduction physically stops at ~9 and thumb flex at ~5, so a target of 0 makes those
# motors push against the stop (stall) for as long as the command stands. Every command is clamped to this range.
SAFE_MIN = [10, 15, 5, 5, 5, 5]   # thumb flex, thumb abduction, index, middle, ring, pinky
SAFE_MAX = 250
STALL_ERR = 5                 # a joint this far from its target (rest jitter is ±2; today's stall was an error of 9) ...
STALL_STILL = 2               # ... that moved at most this much ...
STALL_S = 0.5                 # ... for this long (and whose target is older than this) is stalled: re-target it to where it is
TEST_TORQUE = 150             # torque limit used by the step test / finger test (slides: <= 200 while developing)
MAX_TORQUE = 150              # hard cap on any torque limit sent from this app
DEMO_OBJECT = {0: 150, 2: 120, 3: 115, 4: 120, 5: 135}   # demo only: where a simulated soft object stops each finger
RECORDINGS_DIR = os.path.join(current_dir, "recordings")

FRAME_NAMES_EN = {
    0x01: "Joint position", 0x02: "Torque limit A", 0x03: "Torque limit B", 0x04: "Joint position B",
    0x05: "Speed A", 0x06: "Speed B", 0x07: "Acceleration", 0x09: "Request all",
    0x20: "Normal force", 0x21: "Tangential force", 0x22: "Tangential dir.", 0x23: "Proximity",
    0x33: "Motor temp.", 0x34: "Motor temp. B", 0x35: "Fault code", 0x36: "Motor current",
    0x64: "Firmware ver.", 0xC0: "Serial number", 0xC1: "Hardware ver.", 0xC2: "Software ver.",
    0xB0: "Touch B0", 0xB1: "Thumb touch", 0xB2: "Index touch", 0xB3: "Middle touch",
    0xB4: "Ring touch", 0xB5: "Pinky touch",
}


def frame_name(ft: int) -> str:
    return FRAME_NAMES_EN.get(ft, "unknown")

# Theme colors (Apple style)
C_PRIMARY = "#007AFF"
C_PRIMARY_DARK = "#0062CC"
C_BG = "#F5F5F7"
C_CARD = "#FFFFFF"
C_BORDER = "#E5E5EA"
C_TEXT = "#1D1D1F"
C_MUTED = "#6E6E73"
C_OK = "#34C759"
C_WARN = "#FF9F0A"
C_ERR = "#FF3B30"
C_FILL = "#F2F2F7"      # secondary button / input background
C_FILL2 = "#E9E9EE"

STYLESHEET = f"""
QWidget {{
    font-family: 'SF Pro Text', 'SF Pro Display', 'Inter', 'Helvetica Neue', 'PingFang SC', 'Noto Sans CJK SC', 'Microsoft YaHei', sans-serif;
    font-size: 13px;
    color: {C_TEXT};
}}
QWidget#Root {{ background: {C_BG}; }}
QToolTip {{ background: {C_TEXT}; color: white; border: none; border-radius: 6px; padding: 5px 8px; }}

/* ---- Top bar ---- */
QFrame#Header {{ background: {C_CARD}; border: 1px solid {C_BORDER}; border-radius: 14px; }}
QLabel#HeaderTitle {{ color: {C_TEXT}; font-size: 19px; font-weight: 700; letter-spacing: -0.3px; }}
QLabel#HeaderSub   {{ color: {C_MUTED}; font-size: 12px; }}
QFrame#Segment {{ background: {C_FILL}; border-radius: 9px; }}
QPushButton#PageBtn {{
    color: {C_MUTED}; background: transparent; border: none; border-radius: 7px;
    padding: 5px 18px; font-weight: 600; min-width: 80px;
}}
QPushButton#PageBtn:checked {{ background: {C_CARD}; color: {C_TEXT}; border: 1px solid {C_BORDER}; }}
QPushButton#PageBtn:hover:!checked {{ color: {C_TEXT}; }}
QLabel#Badge {{
    color: {C_MUTED}; background: {C_FILL}; border: none; border-radius: 11px; padding: 4px 12px; font-weight: 600; font-size: 12px;
}}

/* ---- Cards ---- */
QGroupBox {{
    background: {C_CARD};
    border: 1px solid {C_BORDER};
    border-radius: 14px;
    margin-top: 16px;
    padding: 14px 12px 12px 12px;
}}
QGroupBox::title {{
    subcontrol-origin: margin; subcontrol-position: top left;
    left: 14px; padding: 0 6px;
    color: {C_MUTED}; font-weight: 600; font-size: 12px; letter-spacing: 0.2px;
}}
QGroupBox QGroupBox {{ background: {C_BG}; border: none; border-radius: 12px; margin-top: 14px; padding: 12px 10px 10px 10px; }}

/* ---- Sliders / progress ---- */
QSlider::groove:horizontal {{ height: 4px; border-radius: 2px; background: {C_FILL2}; }}
QSlider::sub-page:horizontal {{ background: {C_PRIMARY}; border-radius: 2px; }}
QSlider::handle:horizontal {{
    background: white; border: 1px solid #D1D1D6; width: 20px; height: 20px; margin: -8px 0; border-radius: 10px;
}}
QSlider::handle:horizontal:hover {{ border-color: #B8B8BE; }}
QSlider::handle:horizontal:pressed {{ background: #F7F7F9; }}
QProgressBar {{
    border: none; border-radius: 3px; background: {C_FILL2}; height: 6px; text-align: center; color: transparent;
}}
QProgressBar::chunk {{ background: {C_OK}; border-radius: 3px; }}
QProgressBar[level="warn"]::chunk {{ background: {C_WARN}; }}
QProgressBar[level="err"]::chunk  {{ background: {C_ERR}; }}

/* ---- Buttons ---- */
QPushButton {{
    background: {C_FILL}; color: {C_TEXT}; border: none; border-radius: 9px;
    padding: 7px 14px; min-width: 70px; font-weight: 500;
}}
QPushButton:hover {{ background: {C_FILL2}; }}
QPushButton:pressed {{ background: #DEDEE3; }}
QPushButton:disabled {{ color: #AEAEB2; }}
QPushButton[category="primary"] {{ background: {C_PRIMARY}; color: white; font-weight: 600; }}
QPushButton[category="primary"]:hover {{ background: #0A6EE6; }}
QPushButton[category="primary"]:pressed {{ background: {C_PRIMARY_DARK}; }}
QPushButton[category="preset"] {{ background: #EAF3FF; color: {C_PRIMARY}; font-weight: 600; }}
QPushButton[category="preset"]:hover {{ background: #D6E8FF; }}
QPushButton[category="preset"][active="true"] {{ background: {C_OK}; color: white; }}
QPushButton[category="action"] {{ background: #FFF3E0; color: #C77700; font-weight: 600; }}
QPushButton[category="action"]:hover {{ background: #FFE7C2; }}
QPushButton[category="danger"] {{ background: #FFECEB; color: {C_ERR}; font-weight: 600; }}
QPushButton[category="danger"]:hover {{ background: #FFD9D6; }}

/* ---- Inputs ---- */
QSpinBox, QLineEdit, QComboBox {{
    background: {C_FILL}; border: 1px solid transparent; border-radius: 8px; padding: 5px 8px;
    selection-background-color: {C_PRIMARY};
}}
QSpinBox:focus, QLineEdit:focus, QComboBox:focus {{ border-color: {C_PRIMARY}; background: white; }}
QSpinBox::up-button, QSpinBox::down-button {{ width: 14px; border: none; background: transparent; }}
QComboBox::drop-down {{ border: none; width: 22px; }}
QComboBox QAbstractItemView {{ background: white; border: 1px solid {C_BORDER}; border-radius: 8px; selection-background-color: #EAF3FF; selection-color: {C_TEXT}; }}
QCheckBox {{ spacing: 8px; }}
QCheckBox::indicator {{ width: 18px; height: 18px; border-radius: 5px; border: 1px solid #C7C7CC; background: white; }}
QCheckBox::indicator:checked {{ background: {C_PRIMARY}; border-color: {C_PRIMARY}; image: none; }}

/* ---- Tab ---- */
QTabWidget::pane {{ border: none; background: transparent; top: 8px; }}
QTabBar {{ background: {C_FILL}; border-radius: 9px; }}
QTabBar::tab {{
    background: transparent; color: {C_MUTED}; padding: 6px 16px; margin: 2px; border: none; border-radius: 7px; font-weight: 600;
}}
QTabBar::tab:selected {{ background: {C_CARD}; color: {C_TEXT}; }}
QTabBar::tab:hover:!selected {{ color: {C_TEXT}; }}

/* ---- Tables / lists ---- */
QTableWidget {{
    background: white; border: 1px solid {C_BORDER}; border-radius: 10px; gridline-color: transparent;
    alternate-background-color: #FAFAFC; selection-background-color: #EAF3FF; selection-color: {C_TEXT};
}}
QTableWidget::item {{ padding: 4px 6px; border-bottom: 1px solid #F0F0F3; }}
QHeaderView::section {{
    background: white; color: {C_MUTED}; padding: 7px 6px; border: none; border-bottom: 1px solid {C_BORDER}; font-weight: 600; font-size: 12px;
}}
QListWidget {{ background: white; border: 1px solid {C_BORDER}; border-radius: 10px; padding: 4px; }}
QListWidget::item {{ padding: 4px 6px; border-radius: 6px; }}
QListWidget::item:selected {{ background: #EAF3FF; color: {C_TEXT}; }}

/* ---- Misc ---- */
QTextEdit#Log {{
    background: #1C1C1E; color: #E5E5EA; border-radius: 12px; padding: 10px;
    font-family: 'SF Mono', 'JetBrains Mono', 'DejaVu Sans Mono', Consolas, monospace; font-size: 12px;
}}
QLabel.mono, QLineEdit#PoseLine {{ font-family: 'SF Mono', 'DejaVu Sans Mono', Consolas, monospace; }}
QLabel#Muted {{ color: {C_MUTED}; font-size: 12px; }}
QLabel#Kpi {{ font-size: 20px; font-weight: 700; color: {C_TEXT}; letter-spacing: -0.3px; }}
QLabel#KpiTitle {{ font-size: 11px; color: {C_MUTED}; font-weight: 600; }}
QFrame#KpiCard {{ background: {C_CARD}; border: 1px solid {C_BORDER}; border-radius: 12px; }}
QScrollArea {{ border: none; background: transparent; }}
QScrollBar:vertical {{ background: transparent; width: 10px; margin: 2px; }}
QScrollBar::handle:vertical {{ background: #C7C7CC; border-radius: 4px; min-height: 30px; }}
QScrollBar::handle:vertical:hover {{ background: #AEAEB2; }}
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {{ height: 0; }}
QScrollBar:horizontal {{ background: transparent; height: 10px; margin: 2px; }}
QScrollBar::handle:horizontal {{ background: #C7C7CC; border-radius: 4px; min-width: 30px; }}
QScrollBar::add-line:horizontal, QScrollBar::sub-line:horizontal {{ width: 0; }}
QSplitter::handle {{ background: transparent; width: 10px; height: 10px; }}
"""


# ----------------------------------------------------------------------------
# Tactile dot matrix (follows the official implementation)
# ----------------------------------------------------------------------------
class DotMatrixWidget(QWidget):
    def __init__(self, parent=None, rows=12, cols=6):
        super().__init__(parent)
        self.rows, self.cols = rows, cols
        self.dot_size, self.spacing = 7, 3
        self.data = None
        w = cols * (self.dot_size + self.spacing) + self.spacing + 2
        h = rows * (self.dot_size + self.spacing) + self.spacing + 2
        self.setFixedSize(w, h)

    def set_data(self, data):
        if data is not None and hasattr(data, "tolist"):
            data = data.tolist()
        self.data = data
        self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor("white"))
        flat = []
        if self.data is not None:
            for item in self.data:
                if isinstance(item, (list, tuple)):
                    flat.extend(item)
                else:
                    flat.append(item)
        for r in range(self.rows):
            for c in range(self.cols):
                i = r * self.cols + c
                v = flat[i] if i < len(flat) else 0
                try:
                    v = int(v)
                except Exception:
                    v = 0
                if v > 0:
                    v = max(0, min(255, v))
                    color = QColor(255, 255 - v * 200 // 255, 255 - v * 200 // 255)
                else:
                    color = QColor("#D9DEE8")
                p.setBrush(QBrush(color)); p.setPen(QColor("#B8C0CF"))
                x = self.spacing + c * (self.dot_size + self.spacing)
                y = self.spacing + r * (self.dot_size + self.spacing)
                p.drawEllipse(x, y, self.dot_size, self.dot_size)


class MatrixDisplayWidget(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.finger_matrices = {}
        lay = QGridLayout(self); lay.setSpacing(12)
        for i, (name, key) in enumerate([("Thumb", "thumb_matrix"), ("Index", "index_matrix"), ("Middle", "middle_matrix"),
                                         ("Ring", "ring_matrix"), ("Pinky", "little_matrix")]):
            box = QVBoxLayout()
            lbl = QLabel(); lbl.setText(name); lbl.setAlignment(Qt.AlignCenter); lbl.setStyleSheet("font-weight:600;")
            m = DotMatrixWidget()
            box.addWidget(lbl); box.addWidget(m, 0, Qt.AlignCenter)
            w = QWidget(); w.setLayout(box)
            lay.addWidget(w, i // 3, i % 3)
            self.finger_matrices[key] = m

    def update_matrix_data(self, key, data):
        if key in self.finger_matrices:
            self.finger_matrices[key].set_data(data)


# ----------------------------------------------------------------------------
# API manager: talks to LinkerHandApi, polls status, collects link stats
# ----------------------------------------------------------------------------
class HandApiManager(QObject):
    status_updated = pyqtSignal(str, str)        # level, message
    matrix_data_updated = pyqtSignal(dict)
    state_updated = pyqtSignal(dict)             # full state snapshot
    bus_stats_updated = pyqtSignal(dict)         # link stats

    def __init__(self, demo: bool = False):
        super().__init__()
        self.demo = bool(demo)                       # --demo: no hardware, use the simulated hand from demo_api
        self.fallback_reason = None                  # set when the real hardware failed and we fell back to demo
        self.hand_joint = None
        self.hand_type = None
        self.api = None
        self.tx_count = 0
        self.last_publish_time = 0.0
        self.last_positions: Optional[List[int]] = None
        self._prev_stats = None
        self._prev_stats_t = 0.0
        self._prev_rx_count = 0
        self._prev_rx_t = 0.0
        self.online = False
        self.poll_ms = POLL_MS                       # display polling period (GUI thread)
        self.joint_change_time: List[float] = []     # per joint: when its commanded value last changed (stall guard)
        self.stall_cap: Dict[int, int] = {}          # joint -> lowest value it may be commanded to after a stall
        self._sampler: Optional[threading.Thread] = None   # evaluation sampler thread (only while recording)
        self._sampler_stop = threading.Event()
        self._sample_lock = threading.Lock()
        self._samples: List[Dict] = []
        self._sampler_latest: Optional[Dict] = None
        self._init_linker_hand_type()
        self.init_api()

        self.poll_timer = QTimer(self); self.poll_timer.setTimerType(Qt.PreciseTimer)   # coarse timers may fire up to 5% early
        self.poll_timer.timeout.connect(self.poll_state); self.poll_timer.start(POLL_MS)
        self.bus_timer = QTimer(self); self.bus_timer.timeout.connect(self.poll_bus_stats); self.bus_timer.start(BUS_STAT_MS)
        self.matrix_timer = QTimer(self); self.matrix_timer.timeout.connect(self.update_matrix_data); self.matrix_timer.start(500)

    # ---------------- Config ----------------
    def _init_linker_hand_type(self):
        try:
            with open(CONFIG_PATH, encoding="utf-8") as f:
                cfg = yaml.safe_load(f) or {}
            self.cfg = cfg
            self.hand_type = str(cfg.get("hand_type", "left")).lower()
            self.hand_joint = str(cfg.get("hand_joint", "L6")).upper()
            self.is_touch = bool(cfg.get("touch", False))
            self.can = str(cfg.get("can", "can0"))
            self.modbus = str(cfg.get("modbus", "None"))
            self.default_speed = int(cfg.get("speed", 175))
            self.default_torque = int(cfg.get("torque", 200))
            self.urdf_dir = _find_dir("LINKERHAND_URDF_DIR",
                                      [str(cfg.get("urdf_dir", "")) or "third_party/linkerhand-urdf",
                                       "third_party/linkerhand-urdf", "../ecosystem/linkerhand-urdf"],
                                      must_contain="L6")
            try:
                with open(os.path.join(target_dir, "LinkerHand", "config", "setting.yaml"), encoding="utf-8") as f:
                    self.sdk_version = (yaml.safe_load(f) or {}).get("VERSION", "?")
            except Exception:
                self.sdk_version = "?"
        except Exception as e:
            ColorMsg(msg=f"Error: failed to read config file {CONFIG_PATH}: {e}", color="red")
            raise
        ColorMsg(msg=f"Current config: Linker Hand {self.hand_type} {self.hand_joint} touch:{self.is_touch} modbus:{self.modbus} CAN:{self.can}", color="green")

    def init_api(self):
        if self.demo:
            from demo_api import DemoApi
            self.can = "demo"                        # top bar / link stats show demo instead of can0
            self.api = DemoApi(hand_joint=self.hand_joint, hand_type=self.hand_type)
            return
        self.api = LinkerHandApi(hand_joint=self.hand_joint, hand_type=self.hand_type, modbus=self.modbus, can=self.can)
        if sys.platform != "linux" and getattr(self.api.hand, "bus_desc", None):
            self.can = self.api.hand.bus_desc            # macOS: show the actual serial port, e.g. slcan:/dev/cu.usbmodemXXXX
        self.status_updated.emit("info", "Hand API initialized" + f": {self.hand_type} {self.hand_joint} @ {self.can}")

    @property
    def hand_id(self) -> int:
        return getattr(self.api, "hand_id", 0x28 if self.hand_type == "left" else 0x27)

    # ---------------- Status polling ----------------
    def poll_state(self):
        if not self.api:
            return
        try:
            if self._sampler is not None:
                with self._sample_lock:
                    latest = self._sampler_latest
                if latest is None:
                    return
                snap = dict(latest)                  # the sampler thread is talking to the hand; just display its latest reading
            else:
                snap = self._read_status()
            now = time.time()
            last_rx = snap.get("last_rx_time", 0.0)
            was_online = self.online
            self.online = bool(last_rx) and (now - last_rx) < 1.0
            snap["online"] = self.online
            # Poll less often while offline (fewer un-ACKed frames, avoids a prolonged adapter bus-off); return to the normal rate on recovery
            want = self.poll_ms if self.online else 1000
            if self.poll_timer.interval() != want:
                self.poll_timer.setInterval(want)
            if was_online and not self.online and sys.platform != "linux":
                self.status_updated.emit("warning", ("Hand stopped replying. Check that it still has 24 V and the wiring is intact; if it does not recover, "
                    "quit this app, unplug and replug the USB-CAN adapter, then reopen"))
            elif was_online and not self.online:
                self.status_updated.emit("warning", ("Hand stopped replying. If it is still powered and wired, the USB-CAN adapter is probably stuck in bus-off: "
                    "sudo pkill slcand; sudo slcand -o -s8 /dev/ttyACM0 can0; sudo ip link set can0 up, then restart this program"))
            elif not was_online and self.online:
                self.status_updated.emit("info", "Hand is replying again")
            snap["tx_count"] = self.tx_count
            if "target" not in snap:
                snap["target"] = list(self.last_positions) if self.last_positions else None
                snap["target_time"] = self.last_publish_time
            self.state_updated.emit(snap)
        except Exception as e:
            self.status_updated.emit("error", "State read failed" + f": {e}")

    def _read_status(self) -> Dict:
        """One status read from the hand (GUI thread when idle, sampler thread while recording)."""
        hand = self.api.hand
        # extended queries every 2 s regardless of the polling rate
        if hasattr(hand, "request_extras") and self.online and time.time() - getattr(self, "_extras_t", 0.0) >= 2.0:
            self._extras_t = time.time()
            hand.request_extras()
        if hasattr(hand, "get_all_status"):
            snap = hand.get_all_status()
        else:
            snap = {"position": list(self.api.get_state() or []), "last_frames": {}, "rx_count": 0}
        snap["target"] = list(self.last_positions) if self.last_positions else None
        snap["target_time"] = self.last_publish_time   # when that target was sent (used by the evaluation tab)
        return snap

    # ---------------- Evaluation sampler ----------------
    def start_sampling(self, period_ms: int):
        """Read the hand at a fixed rate in a background thread; the GUI drains the readings with take_samples()."""
        if self._sampler is not None or not self.api:
            return
        with self._sample_lock:
            self._samples = []; self._sampler_latest = None
        self._sampler_stop.clear()
        self._sampler = threading.Thread(target=self._sample_loop, args=(period_ms / 1000.0,), daemon=True, name="eval-sampler")
        self._sampler.start()

    def stop_sampling(self):
        if self._sampler is None:
            return
        self._sampler_stop.set()
        self._sampler.join(timeout=1.0)
        self._sampler = None

    def latest_position(self):
        """(arrival time, positions) of the newest position frame read by the sampler, or None."""
        with self._sample_lock:
            sn = self._sampler_latest
        if not sn or not sn.get("position"):
            return None
        pf = (sn.get("last_frames") or {}).get(1)
        return (pf[0] if pf else sn.get("last_rx_time", time.time())), list(sn["position"])

    def take_samples(self) -> List[Dict]:
        with self._sample_lock:
            out, self._samples = self._samples, []
        return out

    def _sample_loop(self, period: float):
        min_gap = 0.020                              # hard floor between two queries: the README's 50 Hz limit
        nxt = time.perf_counter()
        while not self._sampler_stop.is_set():
            t_start = time.perf_counter()
            try:
                snap = self._read_status()
                snap["online"] = bool(snap.get("last_rx_time")) and time.time() - snap["last_rx_time"] < 1.0
                with self._sample_lock:
                    self._samples.append(snap); self._sampler_latest = snap
            except Exception as e:                   # keep sampling; the GUI thread reports errors on its own polls
                with self._sample_lock:
                    self._sampler_latest = None
                self._sampler_error = str(e)
            # keep a 40 Hz schedule on average, but never query sooner than 20 ms after the previous query
            nxt = max(nxt + period, t_start + min_gap)
            now = time.perf_counter()
            if nxt < now - period:
                nxt = now                            # fell far behind: restart the schedule instead of bursting
            self._sampler_stop.wait(max(0.0, nxt - now))

    def poll_bus_stats(self):
        stats = {}
        base = f"/sys/class/net/{self.can}"
        try:
            if self.demo and hasattr(self.api, "bus_stats"):
                stats = dict(self.api.bus_stats())   # simulator counters, same format as sysfs
            elif sys.platform != "linux" and hasattr(self.api.hand, "bus_stats"):
                stats = dict(self.api.hand.bus_stats())   # macOS/slcan: software counters, same format as sysfs
            else:
                with open(f"{base}/operstate") as f:
                    stats["operstate"] = f.read().strip()
                for k in ("rx_packets", "tx_packets", "rx_errors", "tx_errors", "rx_dropped", "tx_dropped"):
                    with open(f"{base}/statistics/{k}") as f:
                        stats[k] = int(f.read().strip())
        except Exception:
            stats["operstate"] = "n/a"
        now = time.time()
        if self._prev_stats and "rx_packets" in stats:
            dt = max(1e-3, now - self._prev_stats_t)
            stats["rx_rate"] = (stats["rx_packets"] - self._prev_stats["rx_packets"]) / dt
            stats["tx_rate"] = (stats["tx_packets"] - self._prev_stats["tx_packets"]) / dt
        self._prev_stats, self._prev_stats_t = dict(stats), now
        stats["online"] = self.online
        self.bus_stats_updated.emit(stats)

    def update_matrix_data(self):
        if not self.api or not self.is_touch:
            return
        try:
            self.matrix_data_updated.emit({
                "thumb_matrix": self.api.get_thumb_matrix_touch(),
                "index_matrix": self.api.get_index_matrix_touch(),
                "middle_matrix": self.api.get_middle_matrix_touch(),
                "ring_matrix": self.api.get_ring_matrix_touch(),
                "little_matrix": self.api.get_little_matrix_touch(),
            })
        except Exception:
            pass

    # ---------------- Sending ----------------
    def safe_pose(self, positions: List[int]) -> List[int]:
        """Clamp every joint into the range it can reach without pushing against a mechanical stop, and below no
        stall cap: after the stall guard fired on a joint it may not be commanded further closed than where it stuck,
        until a command opens it again (≥ cap + 5), which clears the cap."""
        out = []
        for i, p in enumerate(positions):
            lo = SAFE_MIN[i] if i < len(SAFE_MIN) else 0
            v = max(lo, min(SAFE_MAX, int(p)))
            cap = self.stall_cap.get(i)
            if cap is not None:
                if v >= cap + 5:
                    del self.stall_cap[i]
                else:
                    v = max(v, cap)
            out.append(v)
        return out

    def publish_joint_state(self, positions: List[int], force=False) -> bool:
        if not self.api:
            return False
        positions = self.safe_pose(positions)       # last line of defence: no command reaches a hard stop
        now = time.time()
        changed = positions != self.last_positions
        if not force and not changed and (now - self.last_publish_time) * 1000 < KEEPALIVE_MS:
            return False
        if not force and changed and (now - self.last_publish_time) * 1000 < PUBLISH_MIN_MS:
            return False
        try:
            self.api.finger_move(list(positions))
            self.tx_count += 1
            self.last_publish_time = now
            if changed:
                self.last_change_time = now          # keepalive re-sends do not count: used by the stall guard
                old = self.last_positions or []
                if len(self.joint_change_time) != len(positions):
                    self.joint_change_time = [now] * len(positions)
                for j, v in enumerate(positions):
                    if j >= len(old) or old[j] != v:
                        self.joint_change_time[j] = now
            self.last_positions = list(positions)
            return True
        except Exception as e:
            self.status_updated.emit("error", "Send failed" + f": {e}")
            return False

    def _joint_len(self):
        j = (self.hand_joint or "").upper()
        return {"O6": 6, "L6": 6, "L7": 7, "L10": 10, "L20": 20, "G20": 20, "L21": 25, "L25": 25}.get(j, 5)

    def publish_speed(self, val: int):
        try:
            vals = [val] * self._joint_len()
            self.api.set_speed(vals)
            self.status_updated.emit("info", "Speed sent" + f" {vals}" + " (readback on the Live status tab)")
        except Exception as e:
            self.status_updated.emit("error", "Speed set failed" + f": {e}")

    def publish_torque(self, val: int):
        try:
            val = max(0, min(MAX_TORQUE, int(val)))
            vals = [val] * self._joint_len()
            self.api.set_torque(vals)
            self.status_updated.emit("info", "Torque limit sent" + f" {vals}" + " (readback on the Live status tab)")
        except Exception as e:
            self.status_updated.emit("error", "Torque set failed" + f": {e}")

    def shutdown(self):
        self.stop_sampling()
        for t in (self.poll_timer, self.bus_timer, self.matrix_timer):
            if t.isActive():
                t.stop()
        if self.api:
            try:
                self.api.close_can()
            except Exception:
                pass
            if sys.platform != "linux" and not self.demo and hasattr(self.api.hand, "close_can_interface"):
                try:
                    self.api.hand.close_can_interface()    # close the slcan serial port (on Linux socketcan manages it)
                except Exception:
                    pass
            self.api = None


# ----------------------------------------------------------------------------
# Joint row: slider + spin box + actual-position bar + error
# ----------------------------------------------------------------------------
class JointRow(QWidget):
    valueChanged = pyqtSignal(int, int)   # index, value

    def __init__(self, index: int, name: str, init_val: int, parent=None):
        super().__init__(parent)
        self.index = index
        lay = QGridLayout(self); lay.setContentsMargins(4, 2, 4, 2); lay.setHorizontalSpacing(8); lay.setVerticalSpacing(2)

        self.name_lbl = QLabel(); self.name_lbl.setText(joint_en(name)); self.name_lbl.setMinimumWidth(80); self.name_lbl.setStyleSheet("font-weight:600;")
        self.slider = QSlider(Qt.Horizontal); self.slider.setRange(0, 255); self.slider.setValue(init_val)
        self.spin = QSpinBox(); self.spin.setRange(0, 255); self.spin.setValue(init_val); self.spin.setFixedWidth(64)
        self.actual_bar = QProgressBar(); self.actual_bar.setRange(0, 255); self.actual_bar.setValue(0); self.actual_bar.setFixedHeight(10)
        self.actual_lbl = QLabel("Actual" + " --"); self.actual_lbl.setObjectName("Muted"); self.actual_lbl.setMinimumWidth(64)
        self.err_lbl = QLabel("Δ --"); self.err_lbl.setObjectName("Muted"); self.err_lbl.setMinimumWidth(48)

        lay.addWidget(self.name_lbl, 0, 0)
        lay.addWidget(self.slider, 0, 1)
        lay.addWidget(self.spin, 0, 2)
        lay.addWidget(self.actual_bar, 1, 1)
        lay.addWidget(self.actual_lbl, 1, 2)
        lay.addWidget(self.err_lbl, 0, 3, 2, 1)
        lay.setColumnStretch(1, 1)

        self.slider.valueChanged.connect(self._from_slider)
        self.spin.valueChanged.connect(self._from_spin)

    def _from_slider(self, v):
        if self.spin.value() != v:
            self.spin.blockSignals(True); self.spin.setValue(v); self.spin.blockSignals(False)
        self.valueChanged.emit(self.index, v)

    def _from_spin(self, v):
        if self.slider.value() != v:
            self.slider.blockSignals(True); self.slider.setValue(v); self.slider.blockSignals(False)
        self.valueChanged.emit(self.index, v)

    def value(self) -> int:
        return self.slider.value()

    def set_value(self, v: int, emit=True):
        v = max(0, min(255, int(v)))
        if not emit:
            self.slider.blockSignals(True); self.spin.blockSignals(True)
        self.slider.setValue(v); self.spin.setValue(v)
        if not emit:
            self.slider.blockSignals(False); self.spin.blockSignals(False)

    def set_actual(self, actual: Optional[int]):
        if actual is None:
            self.actual_lbl.setText("Actual" + " --"); self.err_lbl.setText("Δ --"); return
        err = actual - self.value()
        self.actual_bar.setValue(actual)
        level = "ok" if abs(err) <= 5 else ("warn" if abs(err) <= 20 else "err")
        if self.actual_bar.property("level") != level:
            self.actual_bar.setProperty("level", level)
            self.actual_bar.style().unpolish(self.actual_bar); self.actual_bar.style().polish(self.actual_bar)
        self.actual_lbl.setText("Actual" + f" {actual}")
        self.err_lbl.setText(f"Δ {err:+d}")


# ----------------------------------------------------------------------------
# Small KPI card
# ----------------------------------------------------------------------------
class KpiCard(QFrame):
    def __init__(self, title: str, value: str = "--", parent=None):
        super().__init__(parent)
        self.setObjectName("KpiCard")
        lay = QVBoxLayout(self); lay.setContentsMargins(10, 6, 10, 6); lay.setSpacing(0)
        self.t = QLabel(); self.t.setObjectName("KpiTitle"); self.t.setText(title)
        self.v = QLabel(value); self.v.setObjectName("Kpi")
        lay.addWidget(self.t); lay.addWidget(self.v)

    def set(self, text: str, color: Optional[str] = None):
        self.v.setText(text)
        self.v.setStyleSheet(f"color:{color};" if color else "")


# ----------------------------------------------------------------------------
# Main window
# ----------------------------------------------------------------------------
class HandControlGUI(QWidget):
    def __init__(self, api_manager: HandApiManager):
        super().__init__()
        self.setObjectName("Root")
        self.api_manager = api_manager
        self.hand_joint = api_manager.hand_joint
        self.hand_type = api_manager.hand_type
        self.hand_config = _HAND_CONFIGS[self.hand_joint]
        if self.hand_joint == "L6":
            # The bundled L6 example config has ring/pinky reversed relative to the SDK's
            # get_finger_order() and the hardware position/status arrays.
            corrected_presets = {
                name: (list(pose[:4]) + [pose[5], pose[4]] if len(pose) == 6 else list(pose))
                for name, pose in (self.hand_config.preset_actions or {}).items()
            }
            self.hand_config = replace(
                self.hand_config,
                joint_names_en=["thumb_cmc_pitch", "thumb_cmc_yaw", "index_mcp_pitch",
                                "middle_mcp_pitch", "ring_mcp_pitch", "pinky_mcp_pitch"],
                joint_names=["大拇指弯曲", "大拇指横摆", "食指弯曲", "中指弯曲", "无名指弯曲", "小拇指弯曲"],
                preset_actions=corrected_presets,
            )
        self.joint_names = list(self.hand_config.joint_names)
        self.n_joints = len(self.joint_names)

        self.cycle_timer: Optional[QTimer] = None
        self.current_action_index = -1
        self.preset_buttons: List[QPushButton] = []
        self.recorded_poses: List[List[int]] = []
        self.playback_timer: Optional[QTimer] = None
        self.playback_index = 0
        self.last_snapshot: Dict = {}
        self._pose_dirty = True
        self.hand3d = None
        self.eval_names = [joint_en(n) for n in self.joint_names]   # English joint names for CSV headers / metrics
        self.recorder = SessionRecorder(self.eval_names)
        self.step_timer: Optional[QTimer] = None
        self.step_index = 0
        self.program: List[Dict] = []                 # motion program run by the step test / finger test
        self.program_kind = ""

        api_manager.status_updated.connect(self.log)
        api_manager.matrix_data_updated.connect(self.update_matrix_display)
        api_manager.state_updated.connect(self.on_state)
        api_manager.bus_stats_updated.connect(self.on_bus_stats)

        self.init_ui()

        self.publish_timer = QTimer(self); self.publish_timer.setInterval(PUBLISH_MIN_MS)
        self.publish_timer.timeout.connect(self.publish_joint_state)   # started with the speed/torque defaults
        # After a hand power cycle the speed/torque limits reset to 0 (no joint moves), so send them once at startup
        QTimer.singleShot(800, self.apply_speed_torque_defaults)
        self.log("info", f"UI ready: {self.hand_type} {self.hand_joint}, {self.n_joints} active joints, ID 0x{self.api_manager.hand_id:02X}")
        if self.api_manager.demo:
            self.log("warning", "Demo mode (--demo): no real hand connected; all data comes from a simulator (70 ms command latency and speed saturation modelled on the real hand)")

    # ================= UI construction =================
    def init_ui(self):
        if self.api_manager.fallback_reason:
            demo_en = "  [no hardware · simulated hand]"
        else:
            demo_en = "  [DEMO · no hardware]" if self.api_manager.demo else ""
        self.setWindowTitle(f"LinkerHand Console — {self.hand_type} {self.hand_joint}{demo_en}")
        self.setMinimumSize(1380, 860)
        self.setStyleSheet(STYLESHEET)

        root = QVBoxLayout(self); root.setContentsMargins(16, 16, 16, 16); root.setSpacing(14)
        root.addWidget(self.build_header())

        # ---- Page 0: manual control ----
        manual = QWidget(); ml = QVBoxLayout(manual); ml.setContentsMargins(0, 0, 0, 0); ml.setSpacing(12)
        splitter = QSplitter(Qt.Horizontal)
        self.joint_panel = self.build_joint_panel()
        splitter.addWidget(self.joint_panel)
        mid = QSplitter(Qt.Vertical)
        mid.addWidget(self.build_model_panel())
        mid.addWidget(self.build_preset_panel())
        mid.setSizes([520, 360])
        splitter.addWidget(mid)
        splitter.addWidget(self.build_monitor_panel())
        splitter.setSizes([480, 460, 500])
        ml.addWidget(splitter, 1)
        self.pose_bar = self.build_pose_bar()
        ml.addWidget(self.pose_bar)

        # ---- Page 1: hand tracking ----
        self.tracking_page = TrackingPage(self.api_manager.cfg, os.path.join(current_dir, "models"),
                                          self._make_hand3d, self.log)
        self.tracking_page.drive_pose.connect(self.apply_tracked_pose)
        self.tracking_page.values_seen.connect(self.recorder.set_tracking)

        # Reuse the 3D model's URDF limits to express targets in degrees.
        model = getattr(self.hand3d, "model", None)
        # Resolve URDF metadata by SDK joint name; the SDK/URDF order is ring before pinky.
        sdk_joint_names = getattr(self.hand_config, "joint_names_en", None) or []
        aliases = {"thumb_cmc_yaw": "thumb_cmc_roll"}
        joint_model = []
        for short_name in sdk_joint_names[:self.n_joints]:
            urdf_name = model.find_joint(aliases.get(short_name, short_name)) if model else None
            joint_model.append(model.joints.get(urdf_name) if model and urdf_name else None)
        if len(joint_model) != self.n_joints:
            joint_model = [None] * self.n_joints
        self.motion_capture_page = MotionCapturePage(self.joint_names, joint_model,
                                                    demo=self.api_manager.demo)
        self.motion_capture_page.command_pose.connect(lambda pose: self.apply_pose(pose, "Motion capture"))
        self.motion_capture_page.set_speed.connect(self.api_manager.publish_speed)

        self.pages = QStackedWidget()
        self.pages.addWidget(manual)
        self.pages.addWidget(self.tracking_page)
        self.pages.addWidget(self.motion_capture_page)
        self.finger_test_page = FingerTestPage(self.eval_names)
        self.finger_test_page.run_single.connect(lambda j, sp: self.start_finger_test([j], [sp], 1))
        self.finger_test_page.run_full.connect(lambda n: self.start_finger_test(list(range(self.n_joints)), [50, 255], n))
        self.finger_test_page.stop_requested.connect(self.on_stop_clicked)
        self.pages.addWidget(self.finger_test_page)
        self.grasp_page = GraspPage(self.eval_names, self.api_manager.latest_position, RECORDINGS_DIR, demo=self.api_manager.demo)
        self.grasp_page.send_pose.connect(lambda pose, label: self.apply_pose(pose, label))
        self.grasp_page.set_speed.connect(self.api_manager.publish_speed)
        self.grasp_page.set_torque.connect(self.api_manager.publish_torque)
        self.grasp_page.allowed = self._grasp_allowed
        self.grasp_page.trial_started.connect(self._grasp_started)
        self.grasp_page.trial_finished.connect(self._grasp_finished)
        self.grasp_page.demo_object.connect(self._set_demo_object)
        self._set_demo_object(False)                  # off until ticked on the Grasp & hold page
        self.pages.addWidget(self.grasp_page)
        root.addWidget(self.pages, 1)
        self.page_group.buttonClicked.connect(lambda b: self.pages.setCurrentIndex(self.page_group.id(b)))

    def build_header(self):
        hdr = QFrame(); hdr.setObjectName("Header")
        lay = QHBoxLayout(hdr); lay.setContentsMargins(20, 12, 16, 12); lay.setSpacing(10)
        left = QVBoxLayout(); left.setSpacing(2)
        title = QLabel(); title.setObjectName("HeaderTitle"); title.setText("LinkerHand Console")
        tail = f" · {self.hand_joint} · CAN ID 0x{self.api_manager.hand_id:02X} · {self.api_manager.can} · SDK {self.api_manager.sdk_version}"
        sub = QLabel(); sub.setObjectName("HeaderSub")
        sub.setText(("Left hand" if self.hand_type == "left" else "Right hand") + tail)
        left.addWidget(title); left.addWidget(sub)
        lay.addLayout(left); lay.addSpacing(24)

        seg = QFrame(); seg.setObjectName("Segment")
        sl = QHBoxLayout(seg); sl.setContentsMargins(3, 3, 3, 3); sl.setSpacing(2)
        self.page_group = QButtonGroup(self); self.page_group.setExclusive(True)
        for i, en in enumerate(("Manual", "Hand tracking", "Motion capture", "Finger test", "Grasp && hold")):
            b = QPushButton(); b.setObjectName("PageBtn"); b.setCheckable(True); b.setChecked(i == 0); b.setText(en)
            self.page_group.addButton(b, i); sl.addWidget(b)
        lay.addWidget(seg)
        lay.addStretch()


        self.badge_link = QLabel("● waiting"); self.badge_link.setObjectName("Badge")
        self.badge_lat = QLabel("Latency --"); self.badge_lat.setObjectName("Badge")
        self.badge_rate = QLabel("RX -- f/s"); self.badge_rate.setObjectName("Badge")
        if self.api_manager.demo:
            # Started without hardware: one click relaunches and tries the real hand again
            self.btn_reconnect = QPushButton("Connect hardware"); self.btn_reconnect.setProperty("category", "primary")
            self.btn_reconnect.setToolTip("Plug in the USB-CAN adapter (and power the hand), then click to reconnect")
            self.btn_reconnect.clicked.connect(self.reconnect_hardware)
            lay.addWidget(self.btn_reconnect)
        for b in (self.badge_link, self.badge_lat, self.badge_rate):
            lay.addWidget(b)
        return hdr

    def reconnect_hardware(self):
        """Relaunch this program without --demo so it opens the real hand (simplest way to rebuild every page)."""
        self.on_stop_clicked()
        if sys.platform == "darwin":
            try:
                from can_port import list_slcan_ports
                if not list_slcan_ports():
                    QMessageBox.warning(self, "No adapter",
                                        "No USB-CAN adapter found (/dev/cu.usbmodem*).\nPlug it in and try again.")
                    return
            except Exception:
                pass
        if self.recorder.active:
            self.stop_recording()                    # keep what was recorded
        for t in (self.cycle_timer, self.playback_timer, self.publish_timer, self.step_timer):
            if t and t.isActive():
                t.stop()
        if getattr(self, "tracking_page", None) is not None:
            self.tracking_page.shutdown()
        if getattr(self, "motion_capture_page", None) is not None:
            self.motion_capture_page.shutdown()
        self.api_manager.shutdown()
        args = [a for a in sys.argv[1:] if a != "--demo"]
        os.execv(sys.executable, [sys.executable, os.path.abspath(__file__)] + args)

    def build_joint_panel(self):
        panel = QWidget(); lay = QVBoxLayout(panel); lay.setContentsMargins(0, 0, 0, 0); lay.setSpacing(10)

        grp = QGroupBox(); grp.setTitle(f"Joint control ({self.n_joints} active DOF; 0 = fully bent, 255 = open)")
        glay = QVBoxLayout(grp); glay.setSpacing(4)
        scroll = QScrollArea(); scroll.setWidgetResizable(True)
        inner = QWidget(); ilay = QVBoxLayout(inner); ilay.setContentsMargins(0, 0, 0, 0); ilay.setSpacing(6)
        self.rows: List[JointRow] = []
        for i, (name, init) in enumerate(zip(self.joint_names, self.hand_config.init_pos)):
            row = JointRow(i, name, init)
            row.valueChanged.connect(self.on_joint_changed)
            ilay.addWidget(row)
            self.rows.append(row)
            if i < self.n_joints - 1:
                sep = QFrame(); sep.setFrameShape(QFrame.HLine); sep.setStyleSheet("color:#F0F0F3;")
                ilay.addWidget(sep)
        ilay.addStretch()
        scroll.setWidget(inner)
        glay.addWidget(scroll)

        btns = QGridLayout(); btns.setSpacing(8)
        b_open = QPushButton(); b_open.setText("Open all"); b_open.setProperty("category", "primary")
        b_open.clicked.connect(lambda: self.apply_pose([255] * self.n_joints, "Open all"))
        b_fist = QPushButton(); b_fist.setText("Bend all"); b_fist.setProperty("category", "action")
        b_fist.clicked.connect(lambda: self.apply_pose([0] * self.n_joints, "Bend all"))
        b_home = QPushButton(); b_home.setText("Home"); b_home.setProperty("category", "action"); b_home.clicked.connect(self.on_home_clicked)
        b_sync = QPushButton(); b_sync.setText("Sliders ← measured"); b_sync.clicked.connect(self.sync_sliders_to_actual)
        btns.addWidget(b_open, 0, 0); btns.addWidget(b_fist, 0, 1); btns.addWidget(b_home, 1, 0); btns.addWidget(b_sync, 1, 1)
        glay.addLayout(btns)
        lay.addWidget(grp, 1)

        quick = QGroupBox(); quick.setTitle("Speed / torque limit (reset to 0 on power cycle; auto-sent at startup)")
        ql = QGridLayout(quick); ql.setHorizontalSpacing(8)
        self.speed_slider, self.speed_lbl = self._mk_setting_row(ql, 0, "Speed", self.api_manager.default_speed, self.api_manager.publish_speed)
        self.torque_slider, self.torque_lbl = self._mk_setting_row(ql, 1, "Torque", self.api_manager.default_torque, self.api_manager.publish_torque)
        self.torque_slider.setMaximum(MAX_TORQUE)     # the app never sends more than MAX_TORQUE
        self.speed_rb = QLabel("readback --"); self.speed_rb.setObjectName("Muted")
        self.torque_rb = QLabel("readback --"); self.torque_rb.setObjectName("Muted")
        ql.addWidget(self.speed_rb, 0, 4); ql.addWidget(self.torque_rb, 1, 4)
        lay.addWidget(quick)
        return panel

    def apply_speed_torque_defaults(self):
        self.api_manager.publish_speed(self.speed_slider.value())
        self.api_manager.publish_torque(self.torque_slider.value())
        if not self.publish_timer.isActive():
            self.publish_timer.start()
        self.log("info", f"Auto-sent speed {self.speed_slider.value()} / torque limit {self.torque_slider.value()} (both reset to 0 on power cycle; without them the hand does not move)")

    def _mk_setting_row(self, grid, row, name, init, fn):
        nl = QLabel(); nl.setText(name + ":"); grid.addWidget(nl, row, 0)
        s = QSlider(Qt.Horizontal); s.setRange(0, 255); s.setValue(init); s.setMinimumWidth(140)
        l = QLabel(str(init)); l.setMinimumWidth(30); l.setProperty("class", "mono")
        s.valueChanged.connect(lambda v: l.setText(str(v)))
        b = QPushButton(); b.setText("Send"); b.clicked.connect(lambda: fn(s.value()))
        grid.addWidget(s, row, 1); grid.addWidget(l, row, 2); grid.addWidget(b, row, 3)
        grid.setColumnStretch(1, 1)
        return s, l

    def _make_hand3d(self):
        os.environ.setdefault("LINKERHAND_URDF_DIR", self.api_manager.urdf_dir)
        urdf = find_urdf(self.hand_joint, self.hand_type, target_dir)
        if urdf and HAS_GL:
            return Hand3DView(urdf, self.hand_joint)
        return None

    def apply_tracked_pose(self, positions):
        """Tracking-page send: update sliders (without per-slider signals) and send immediately"""
        gp = getattr(self, "grasp_page", None)
        if len(positions) != self.n_joints or self.step_timer is not None or (gp is not None and gp.active):
            return                                   # a test or a grasp owns the hand while it runs
        for r, p in zip(self.rows, positions):
            r.set_value(p, emit=False)
        self.refresh_pose_line()
        if self.hand3d is not None:
            self.hand3d.set_target(self.current_pose())
        self.api_manager.publish_joint_state(self.current_pose())

    def build_model_panel(self):
        grp = QGroupBox(); grp.setTitle("3D model (solid = measured, ghost = target; drag rotate / wheel zoom / middle-drag pan)")
        lay = QVBoxLayout(grp); lay.setContentsMargins(6, 6, 6, 6)
        self.hand3d = None
        os.environ.setdefault("LINKERHAND_URDF_DIR", self.api_manager.urdf_dir)
        urdf = find_urdf(self.hand_joint, self.hand_type, target_dir)
        if urdf and HAS_GL:
            try:
                self.hand3d = Hand3DView(urdf, self.hand_joint)
                lay.addWidget(self.hand3d, 1)
                self.log("info", "3D model loaded" + f": {urdf}")
            except Exception as e:
                import traceback; traceback.print_exc()
                self.hand3d = None
                lbl = QLabel("3D model failed to load" + f": {e}"); lbl.setWordWrap(True); lay.addWidget(lbl)
                self.log("error", "3D model failed to load" + f": {e}")
        else:
            msg = ("URDF not found" + f" (urdf_dir = {self.api_manager.urdf_dir})") if not urdf else "PyOpenGL missing"
            lbl = QLabel(msg); lbl.setObjectName("Muted"); lbl.setWordWrap(True); lay.addWidget(lbl)
        return grp

    def build_preset_panel(self):
        panel = QWidget(); lay = QVBoxLayout(panel); lay.setContentsMargins(0, 0, 0, 0); lay.setSpacing(10)

        grp = QGroupBox(); grp.setTitle("Preset gestures"); self.preset_group = grp
        glay = QVBoxLayout(grp)
        scroll = QScrollArea(); scroll.setWidgetResizable(True)
        inner = QWidget(); ilay = QVBoxLayout(inner); ilay.setContentsMargins(0, 0, 0, 0); ilay.setSpacing(8)
        self.preset_buttons = []
        groups = self._group_presets(self.hand_config.preset_actions or {})
        for gname, items in groups.items():
            sub = QGroupBox(); sub.setTitle(group_en(gname)); sl = QGridLayout(sub); sl.setSpacing(6)
            for i, (name, pos) in enumerate(items):
                b = QPushButton(); b.setText(preset_en(name)); b.setProperty("category", "preset")
                b.setProperty("preset_name", name); b.setToolTip(str(pos))
                b.clicked.connect(lambda _c, p=pos, n=name: self.apply_pose(p, "Preset [{}]".format(preset_en(n))))
                sl.addWidget(b, i // 3, i % 3)
                self.preset_buttons.append(b)
            ilay.addWidget(sub)
        ilay.addStretch()
        scroll.setWidget(inner); glay.addWidget(scroll)
        lay.addWidget(grp, 1)

        cyc = QGroupBox(); cyc.setTitle("Cycle / record / replay")
        cl = QGridLayout(cyc); cl.setSpacing(8)
        il = QLabel(); il.setText("Interval ms:"); cl.addWidget(il, 0, 0)
        self.loop_spin = QSpinBox(); self.loop_spin.setRange(100, 10000); self.loop_spin.setSingleStep(100); self.loop_spin.setValue(LOOP_TIME_DEFAULT)
        cl.addWidget(self.loop_spin, 0, 1)
        self.cycle_button = QPushButton("Cycle presets"); self.cycle_button.setProperty("category", "action"); self.cycle_button.clicked.connect(self.on_cycle_clicked)
        cl.addWidget(self.cycle_button, 0, 2)
        self.stop_button = QPushButton(); self.stop_button.setText("Stop all"); self.stop_button.setProperty("category", "danger"); self.stop_button.clicked.connect(self.on_stop_clicked)
        cl.addWidget(self.stop_button, 0, 3)

        self.rec_list = QListWidget(); self.rec_list.setSelectionMode(QAbstractItemView.SingleSelection); self.rec_list.setMaximumHeight(120)
        self.rec_list.itemDoubleClicked.connect(self.on_rec_item_activated)
        cl.addWidget(self.rec_list, 1, 0, 1, 4)
        b_rec = QPushButton(); b_rec.setText("Record pose"); b_rec.clicked.connect(self.record_pose)
        b_play = QPushButton(); b_play.setText("Replay"); b_play.setProperty("category", "action"); b_play.clicked.connect(self.play_recorded)
        self.play_button = b_play
        b_del = QPushButton(); b_del.setText("Delete"); b_del.clicked.connect(self.delete_recorded)
        b_clr = QPushButton(); b_clr.setText("Clear"); b_clr.setProperty("category", "danger"); b_clr.clicked.connect(lambda: (self.recorded_poses.clear(), self.rec_list.clear()))
        cl.addWidget(b_rec, 2, 0); cl.addWidget(b_play, 2, 1); cl.addWidget(b_del, 2, 2); cl.addWidget(b_clr, 2, 3)
        lay.addWidget(cyc)
        return panel

    @staticmethod
    def _group_presets(presets: Dict[str, List[int]]):
        # Classify on the English name (preset_en), since upstream preset names are Chinese
        groups: Dict[str, list] = {"Basic gestures": [], "Number gestures": [], "Sequences": [], "Touch tests": [], "Other": []}
        digits = ("One", "Two", "Three", "Four", "Five", "Six", "Seven", "Eight", "Nine")
        for name, pos in presets.items():
            en = preset_en(name)
            if en.startswith("Sequence"):
                groups["Sequences"].append((name, pos))
            elif " touch" in en:
                groups["Touch tests"].append((name, pos))
            elif en.split(" ")[0] in digits:
                groups["Number gestures"].append((name, pos))
            elif en in ("Open", "Fist", "OK", "Thumbs up"):
                groups["Basic gestures"].append((name, pos))
            else:
                groups["Other"].append((name, pos))
        return {k: v for k, v in groups.items() if v}

    def build_monitor_panel(self):
        panel = QWidget(); lay = QVBoxLayout(panel); lay.setContentsMargins(0, 0, 0, 0); lay.setSpacing(10)

        kpis = QHBoxLayout(); kpis.setSpacing(8)
        self.kpi_link = KpiCard("Link"); self.kpi_lat = KpiCard("Latency"); self.kpi_rx = KpiCard("RX frames/s")
        self.kpi_tx = KpiCard("TX frames/s"); self.kpi_err = KpiCard("Bus errors")
        for k in (self.kpi_link, self.kpi_lat, self.kpi_rx, self.kpi_tx, self.kpi_err):
            kpis.addWidget(k)
        lay.addLayout(kpis)

        tabs = QTabWidget()

        def add_tab(widget, en):
            i = tabs.addTab(widget, "")
            tabs.setTabText(i, en)

        add_tab(self.build_tab_state(), "Live status")
        add_tab(self.build_tab_frames(), "Frames")
        add_tab(self.build_tab_sysinfo(), "System")
        add_tab(self.build_tab_eval(), "Evaluation")
        if self.api_manager.is_touch:
            w = QWidget(); l = QVBoxLayout(w); self.matrix_display = MatrixDisplayWidget(); l.addWidget(self.matrix_display); l.addStretch()
            add_tab(w, "Touch map")
        add_tab(self.build_tab_log(), "Log")
        lay.addWidget(tabs, 1)
        return panel

    def build_tab_state(self):
        w = QWidget(); l = QVBoxLayout(w); l.setSpacing(8)
        self.joint_table = QTableWidget(self.n_joints, 5)
        self.joint_table.setHorizontalHeaderLabels(["Joint", "Target", "Actual", "Error", "Torque limit"])
        self.joint_table.verticalHeader().setVisible(False)
        self.joint_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.joint_table.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeToContents)
        self.joint_table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.joint_table.setSelectionMode(QAbstractItemView.NoSelection); self.joint_table.setAlternatingRowColors(True); self.joint_table.setShowGrid(False)
        for i, n in enumerate(self.joint_names):
            it0 = QTableWidgetItem(); self.joint_table.setItem(i, 0, it0); it0.setText(joint_en(n))
            for c in range(1, 5):
                it = QTableWidgetItem("--"); it.setTextAlignment(Qt.AlignCenter); self.joint_table.setItem(i, c, it)
        self.joint_table.setMaximumHeight(36 + 30 * self.n_joints)
        l.addWidget(self.joint_table)

        grp = QGroupBox(); grp.setTitle("Other readbacks")
        form = QFormLayout(grp); form.setLabelAlignment(Qt.AlignRight); form.setHorizontalSpacing(14)
        self.rb_labels: Dict[str, QLabel] = {}
        for key, en in [("speed", "Speed"), ("torque", "Torque limit"), ("normal_force", "Normal force"),
                        ("tangential_force", "Tangential force"), ("tangential_force_dir", "Tangential dir."),
                        ("approach_inc", "Proximity"), ("temperature", "Motor temp."),
                        ("current", "Motor current"), ("fault", "Fault code")]:
            lbl = QLabel("--"); lbl.setProperty("class", "mono"); lbl.setTextInteractionFlags(Qt.TextSelectableByMouse)
            tl_ = QLabel(); tl_.setText(en + ":")
            form.addRow(tl_, lbl); self.rb_labels[key] = lbl
        l.addWidget(grp)
        hint = QLabel(); hint.setText("Note: extended items are re-queried every 2 s; \"no reply\" = this firmware does not support the query. All-zero touch = no tactile sensor fitted. "
                              "Speed/torque queries always return 0 on this firmware — trust the \"sent\" values.")
        hint.setObjectName("Muted"); hint.setWordWrap(True)
        l.addWidget(hint)
        l.addStretch()
        return w

    def build_tab_frames(self):
        w = QWidget(); l = QVBoxLayout(w)
        self.frame_table = QTableWidget(0, 4)
        self.frame_table.setHorizontalHeaderLabels(["Type", "Meaning", "Age (s)", "Data (dec)"])
        self.frame_table.verticalHeader().setVisible(False)
        hh = self.frame_table.horizontalHeader()
        hh.setSectionResizeMode(0, QHeaderView.ResizeToContents); hh.setSectionResizeMode(1, QHeaderView.ResizeToContents)
        hh.setSectionResizeMode(2, QHeaderView.ResizeToContents); hh.setSectionResizeMode(3, QHeaderView.Stretch)
        self.frame_table.setEditTriggers(QAbstractItemView.NoEditTriggers); self.frame_table.setAlternatingRowColors(True); self.frame_table.setShowGrid(False)
        l.addWidget(self.frame_table)
        info = QLabel(); info.setText(f"Latest frame of each type received on ID 0x{self.api_manager.hand_id:02X} (and +8); polling sends 0x09 (request all).")
        info.setObjectName("Muted"); info.setWordWrap(True)
        l.addWidget(info)
        return w

    def build_tab_sysinfo(self):
        w = QWidget(); l = QVBoxLayout(w)
        grp = QGroupBox(); grp.setTitle("Hand / link")
        form = QFormLayout(grp); form.setLabelAlignment(Qt.AlignRight); form.setHorizontalSpacing(14)
        self.sys_labels: Dict[str, QLabel] = {}
        side = "Left hand" if self.hand_type == "left" else "Right hand"
        rows = [   # key, title, initial value (runtime values are updated in on_state / on_bus_stats)
            ("hand", "Hand", f"{side} {self.hand_joint}"),
            ("joints", "Active joints", f"{self.n_joints}: " + " / ".join(joint_en(n) for n in self.joint_names)),
            ("id", "CAN ID", f"0x{self.api_manager.hand_id:02X}"),
            ("can", "CAN channel", f"{self.api_manager.can} (classic CAN, 1 Mbps)"),
            ("sdk", "SDK version", str(self.api_manager.sdk_version)),
            ("touch", "Tactile", "enabled" if self.api_manager.is_touch else "disabled"),
            ("version", "Firmware", "--"), ("serial", "Serial", "--"),
            ("operstate", "Interface state", "--"), ("counters", "Interface counters", "--"),
            ("tx", "Commands sent", "0"),
        ]
        for key, title, value in rows:
            lbl = QLabel(value); lbl.setWordWrap(True); lbl.setTextInteractionFlags(Qt.TextSelectableByMouse)
            tl_ = QLabel(title + ":")
            form.addRow(tl_, lbl); self.sys_labels[key] = lbl
        l.addWidget(grp)
        note = QLabel(); note.setText("Firmware / serial showing -- means the hand did not answer 0x64 / 0xC2 / 0xC0 (known for this firmware).")
        note.setObjectName("Muted"); note.setWordWrap(True)
        l.addWidget(note); l.addStretch()
        return w

    def build_tab_eval(self):
        w = QWidget(); l = QVBoxLayout(w); l.setSpacing(8)
        btns = QHBoxLayout(); btns.setSpacing(8)
        self.btn_rec = QPushButton("Start recording"); self.btn_rec.setProperty("category", "primary")
        self.btn_rec.setToolTip("Samples target and measured position at 40 Hz in the background (plus tracked values when tracking drives the hand); stop to analyse and save a CSV")
        self.btn_rec.clicked.connect(self.toggle_recording)
        self.btn_step = QPushButton("Step test"); self.btn_step.setProperty("category", "action")
        self.btn_step.setToolTip("Records while moving every joint open → half → open three times, for a clean latency measurement")
        self.btn_step.clicked.connect(self.start_step_test)
        b_dir = QPushButton("Open folder"); b_dir.clicked.connect(self.open_recordings_dir)
        btns.addWidget(self.btn_rec); btns.addWidget(self.btn_step); btns.addWidget(b_dir); btns.addStretch()
        l.addLayout(btns)
        self.eval_status = QLabel("Not recording"); self.eval_status.setObjectName("Muted")
        l.addWidget(self.eval_status)
        self.eval_summary = QLabel("Record a session (manual, preset cycling or hand tracking), or run the step test.")
        self.eval_summary.setWordWrap(True); self.eval_summary.setTextInteractionFlags(Qt.TextSelectableByMouse)
        l.addWidget(self.eval_summary)
        self.eval_table = QTableWidget(self.n_joints, 5)
        self.eval_table.setHorizontalHeaderLabels(["Joint", "RMS err", "Max err", "Lag", "Onset"])
        self.eval_table.verticalHeader().setVisible(False)
        self.eval_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.eval_table.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeToContents)
        self.eval_table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.eval_table.setSelectionMode(QAbstractItemView.NoSelection); self.eval_table.setAlternatingRowColors(True); self.eval_table.setShowGrid(False)
        for i, n in enumerate(self.joint_names):
            it0 = QTableWidgetItem(joint_en(n)); self.eval_table.setItem(i, 0, it0)
            for c in range(1, 5):
                it = QTableWidgetItem("--"); it.setTextAlignment(Qt.AlignCenter); self.eval_table.setItem(i, c, it)
        self.eval_table.setFixedHeight(40 + 32 * self.n_joints)
        l.addWidget(self.eval_table)
        note = QLabel("Following error in counts (0–255 = full stroke; includes the transient after each step). "
                      "Lag = delay that best aligns the measured position with the command "
                      "(includes the time to travel); onset = command → joint starts moving, timed for steps of ≥ 20 counts from rest "
                      "(step test, presets, manual moves; not continuous tracking). "
                      "Joints whose target moved < 20 counts are shown as \"not moved\". Files go to recordings/ (CSV + JSON); "
                      "re-analyse offline with: python3 eval_recorder.py <file.csv>")
        note.setObjectName("Muted"); note.setWordWrap(True)
        l.addWidget(note); l.addStretch()
        self.eval_tick = QTimer(self); self.eval_tick.setInterval(500); self.eval_tick.timeout.connect(self._update_eval_status)
        return w

    # ---- evaluation recording ----
    def _record_source(self) -> str:
        tp = getattr(self, "tracking_page", None)
        if tp is not None and tp.chk_drive.isChecked():
            return "tracking"
        if self.step_timer is not None:
            return self.program_kind or "step_test"
        gp = getattr(self, "grasp_page", None)
        if gp is not None and gp.active:
            return "grasp"
        if (self.cycle_timer and self.cycle_timer.isActive()) or (self.playback_timer and self.playback_timer.isActive()):
            return "preset"
        return "manual"

    def toggle_recording(self):
        if self.recorder.active:
            self.stop_recording()
        else:
            self.start_recording()

    def start_recording(self):
        self.recorder.start()
        self.api_manager.start_sampling(EVAL_POLL_MS)
        self.btn_rec.setText("Stop && analyse"); self.btn_rec.setProperty("category", "danger")
        self.btn_rec.style().unpolish(self.btn_rec); self.btn_rec.style().polish(self.btn_rec)
        self.btn_step.setEnabled(False)
        self.eval_tick.start(); self._update_eval_status()
        self.log("info", f"Evaluation recording started (hand sampled at {1000 // EVAL_POLL_MS} Hz in the background)")

    def stop_recording(self):
        self.api_manager.stop_sampling()
        self._drain_samples()
        self.recorder.stop()
        self.eval_tick.stop()
        self.btn_rec.setText("Start recording"); self.btn_rec.setProperty("category", "primary")
        self.btn_rec.style().unpolish(self.btn_rec); self.btn_rec.style().polish(self.btn_rec)
        self.btn_step.setEnabled(True)
        if not self.recorder.samples:
            self.eval_status.setText("Nothing recorded (no status replies from the hand)")
            return None
        stamp = time.strftime("%Y%m%d_%H%M%S")
        base = os.path.join(RECORDINGS_DIR, f"eval_{stamp}")
        try:
            self.recorder.save_csv(base + ".csv")    # save the raw data first, whatever happens in the analysis
        except Exception as e:
            self.eval_status.setText(f"Save failed: {e}")
            self.log("error", f"Evaluation save failed: {e}")
            return None
        try:
            m = compute_metrics(self.eval_names, self.recorder.samples)
            self.show_metrics(m)
            meta = {"hand": f"{self.hand_type} {self.hand_joint}", "demo": bool(self.api_manager.demo),
                    "sources": sorted({s["source"] for s in self.recorder.samples}),
                    "speed_set": self.last_snapshot.get("speed_set"), "torque_set": self.last_snapshot.get("torque_set")}
            with open(base + ".json", "w", encoding="utf-8") as f:
                json.dump({"meta": meta, **m}, f, indent=1)
            self.eval_status.setText(f"Saved {os.path.relpath(base, current_dir)}.csv / .json")
            self.log("info", f"Evaluation saved: {base}.csv  |  " + "; ".join(summary_lines(m)))
        except Exception as e:
            self.eval_status.setText(f"Saved {os.path.relpath(base, current_dir)}.csv; analysis failed: {e}")
            self.log("error", f"Evaluation analysis failed (raw CSV kept): {e}")
        return base

    def _drain_samples(self):
        """Move the sampler thread's readings into the recorder (GUI thread only)."""
        src = self._record_source()
        for sn in self.api_manager.take_samples():
            pf = (sn.get("last_frames") or {}).get(1)        # (receive time, data) of the latest position frame
            ss = sn.get("speed_set")                         # speed limit that was sent (all joints get the same value)
            self.recorder.add_state(sn.get("target"), sn.get("position") or [], sn.get("online", False), src,
                                    cmd_time=sn.get("target_time"), pos_time=pf[0] if pf else None,
                                    speed=max(ss) if ss else None)

    def _update_eval_status(self):
        n = len(self.recorder.samples)
        dur = self.recorder.samples[-1]["t"] if n else 0.0
        self.eval_status.setText(f"● Recording [{self._record_source()}]  {dur:.1f} s, {n} samples")

    def show_metrics(self, m: Dict):
        self.eval_summary.setText("\n".join(summary_lines(m)))
        for i, n in enumerate(self.eval_names):
            j = m.get("joints", {}).get(n)
            cells, tips = ["--"] * 4, [""] * 4
            if j and not j["exercised"]:
                cells = ["not moved"] * 4
            elif j:
                ons = j["onset_ms"]
                cells = [str(j["rms_err"]), str(j["max_abs_err"]),
                         "--" if j["lag_ms"] is None else f"{j['lag_ms']} ms",
                         f"{sorted(ons)[len(ons) // 2]} ms" if ons else "--"]   # median: one late step should not dominate
                tips = [f"{j['rms_err_pct']}% of full stroke", "", "",
                        f"{len(ons)} steps: " + ", ".join(f"{x} ms" for x in ons) if ons else "no steps of ≥ 20 counts"]
            for c, (v, tip) in enumerate(zip(cells, tips), start=1):
                it = self.eval_table.item(i, c); it.setText(v); it.setToolTip(tip)

    def start_step_test(self):
        prog = [{"label": f"Step test ({name})", "pose": [v] * self.n_joints, "hold_ms": STEP_HOLD_MS} for name, v in STEP_TEST]
        self._run_program(prog, "step_test")

    def start_finger_test(self, joints: List[int], speeds: List[int], trials: int):
        """Each listed finger closes fully and opens again alone, at each speed, `trials` times; the others stay open."""
        prog = []
        for sp in speeds:
            hold = FINGER_HOLD_MS.get(sp, max(FINGER_HOLD_MS.values()))
            prog.append({"label": f"Finger test: all open, speed {sp}", "pose": [255] * self.n_joints, "speed": sp, "hold_ms": 1000})
            for j in joints:
                for k in range(trials):
                    close = [255] * self.n_joints; close[j] = 0
                    nm = self.eval_names[j]
                    prog.append({"label": f"Finger test: {nm} close, speed {sp}, trial {k + 1}", "pose": close, "hold_ms": hold})
                    prog.append({"label": f"Finger test: {nm} open, speed {sp}, trial {k + 1}", "pose": [255] * self.n_joints, "hold_ms": hold})
        secs = sum(p["hold_ms"] for p in prog) / 1000
        self.finger_test_page.set_running(True, f"Running {len(prog)} moves (≈ {secs:.0f} s). Stop aborts.")
        self._run_program(prog, "finger_test")

    def _run_program(self, program: List[Dict], kind: str):
        tp = getattr(self, "tracking_page", None)
        if tp is not None and tp.chk_drive.isChecked():
            QMessageBox.warning(self, "Tracking is driving the hand",
                                "Untick \"Drive the robot hand\" on the Hand tracking page before running a test.")
            if kind == "finger_test":
                self.finger_test_page.set_running(False, "Not started: hand tracking is driving the hand.")
            return
        if self.step_timer is not None:
            return
        if self.cycle_timer and self.cycle_timer.isActive() or self.playback_timer and self.playback_timer.isActive():
            self.on_stop_clicked()
        self.program, self.program_kind, self.step_index = program, kind, 0
        self.api_manager.publish_torque(min(TEST_TORQUE, self.torque_slider.value()))
        self.start_recording()
        self.btn_rec.setEnabled(False)
        self._lock_controls(True)
        self.step_timer = QTimer(self); self.step_timer.setSingleShot(True); self.step_timer.timeout.connect(self._step_test_next)
        self.log("info", f"{kind}: {len(program)} poses (Stop all aborts)")
        self._step_test_next()

    def _step_test_next(self):
        if self.step_timer is None:
            return
        if self.step_index >= len(self.program):
            self._end_step_test()
            return
        step = self.program[self.step_index]
        if step.get("speed") is not None:
            self.api_manager.publish_speed(step["speed"])
        self.apply_pose(step["pose"], f"{step['label']} [{self.step_index + 1}/{len(self.program)}]")
        self.step_index += 1
        self.step_timer.start(step["hold_ms"])

    def _end_step_test(self, aborted: bool = False):
        if self.step_timer is not None:
            self.step_timer.stop(); self.step_timer = None
        kind = self.program_kind
        self.api_manager.publish_torque(self.torque_slider.value())
        self.btn_rec.setEnabled(True)
        self._lock_controls(False)
        if kind == "finger_test":
            self.api_manager.publish_speed(self.speed_slider.value())   # back to the normal speed setting
        base = self.stop_recording() if self.recorder.active else None
        if kind == "finger_test":
            saved = ""
            try:
                r = compute_finger_test(self.eval_names, self.recorder.samples)
                if base:
                    with open(base + "_fingers.json", "w", encoding="utf-8") as f:
                        json.dump(r, f, indent=1)
                    saved = os.path.relpath(base, current_dir) + ".csv / _fingers.json"
                self.finger_test_page.show_results(r, saved)
            except Exception as e:
                self.log("error", f"Finger test analysis failed (raw CSV kept): {e}")
            self.finger_test_page.set_running(False, ("Aborted. " if aborted else "") + self.finger_test_page.status.text())
        self.program, self.program_kind = [], ""
        if aborted:
            self.log("warning", "Test aborted")

    def _lock_controls(self, locked: bool, owner: str = ""):
        """While the step test runs nothing else may command the hand: sliders, presets, cycling, replay, the pose bar
        and tracking drive are disabled. Stop all stays enabled (it aborts the test)."""
        for w in (self.joint_panel, self.preset_group, self.cycle_button, self.play_button, self.pose_bar):
            w.setEnabled(not locked)
        tp = getattr(self, "tracking_page", None)
        if tp is not None:
            tp.chk_drive.setEnabled(not locked)
        ftp = getattr(self, "finger_test_page", None)
        if ftp is not None:
            ftp.set_running(locked)                   # its Stop button stays usable and aborts whatever test runs
        gp = getattr(self, "grasp_page", None)
        if gp is not None and owner != "grasp":
            gp.set_locked(locked)
        mc = getattr(self, "motion_capture_page", None)
        if mc is not None:
            if locked:
                mc.stop_capture("Stopped: the evaluation step test is driving the hand.")
            mc.setEnabled(not locked)

    # ---- grasp and hold ----
    def _grasp_allowed(self) -> bool:
        tp = getattr(self, "tracking_page", None)
        if tp is not None and tp.chk_drive.isChecked():
            QMessageBox.warning(self, "Tracking is driving the hand",
                                "Untick \"Drive the robot hand\" on the Hand tracking page before grasping.")
            return False
        return self.step_timer is None

    def _grasp_started(self):
        if self.cycle_timer and self.cycle_timer.isActive() or self.playback_timer and self.playback_timer.isActive():
            self.on_stop_clicked()
        if not self.recorder.active:
            self.start_recording()
        self.btn_rec.setEnabled(False); self.btn_step.setEnabled(False)
        self._lock_controls(True, owner="grasp")

    def _grasp_finished(self, rec: Dict):
        self.api_manager.publish_speed(self.speed_slider.value())     # back to the normal settings
        self.api_manager.publish_torque(self.torque_slider.value())
        self._lock_controls(False, owner="grasp")
        self.btn_rec.setEnabled(True)
        if self.recorder.active:
            self.stop_recording()
        self.log("info", f"Grasp trial: {rec['result']}, contacts {rec['contacts']}, lost contact {rec['slipped']}")

    def _set_demo_object(self, on: bool):
        hand = getattr(getattr(self.api_manager, "api", None), "hand", None)
        if self.api_manager.demo and hand is not None and hasattr(hand, "obstacle"):
            hand.obstacle = dict(DEMO_OBJECT) if on else {}

    def open_recordings_dir(self):
        os.makedirs(RECORDINGS_DIR, exist_ok=True)
        from PyQt5.QtGui import QDesktopServices
        from PyQt5.QtCore import QUrl
        QDesktopServices.openUrl(QUrl.fromLocalFile(RECORDINGS_DIR))

    def build_tab_log(self):
        w = QWidget(); l = QVBoxLayout(w)
        self.log_view = QTextEdit(); self.log_view.setObjectName("Log"); self.log_view.setReadOnly(True)
        l.addWidget(self.log_view)
        b = QPushButton(); b.setText("Clear log"); b.clicked.connect(self.log_view.clear)
        l.addWidget(b, 0, Qt.AlignRight)
        return w

    def build_pose_bar(self):
        grp = QGroupBox(); grp.setTitle("Current target pose (edit the array, then Enter or \"Send array\")")
        l = QHBoxLayout(grp)
        self.pose_line = QLineEdit(); self.pose_line.setObjectName("PoseLine")
        self.pose_line.returnPressed.connect(self.apply_pose_from_line)
        b = QPushButton(); b.setText("Send array"); b.setProperty("category", "primary"); b.clicked.connect(self.apply_pose_from_line)
        c = QPushButton(); c.setText("Copy"); c.clicked.connect(lambda: QApplication.clipboard().setText(self.pose_line.text()))
        l.addWidget(self.pose_line, 1); l.addWidget(b); l.addWidget(c)
        self.refresh_pose_line()
        return grp

    # ================= Interaction =================
    def current_pose(self) -> List[int]:
        return [r.value() for r in self.rows]

    def refresh_pose_line(self):
        if not self.pose_line.hasFocus():
            self.pose_line.setText(json.dumps(self.current_pose()))

    def on_joint_changed(self, index: int, value: int):
        self._pose_dirty = True
        self.refresh_pose_line()
        if getattr(self, "hand3d", None) is not None:
            self.hand3d.set_target(self.current_pose())

    def _stall_guard(self, pos: List[int]):
        """If a joint has been pushing without moving (target unreachable: hard stop, blocked finger), stop pushing:
        re-target it to where it is and warn. Runs on every displayed status (10 Hz)."""
        tgt = self.api_manager.last_positions
        if not tgt or not pos or len(pos) < len(tgt):
            return
        now = time.time()
        hist = getattr(self, "_stall_hist", None)
        if hist is None or len(hist) != len(tgt):
            hist = self._stall_hist = [[] for _ in tgt]
        jct = self.api_manager.joint_change_time
        fix = []
        for j, (a, g) in enumerate(zip(pos, tgt)):
            cmd_age = now - (jct[j] if j < len(jct) else now)
            h = hist[j]; h.append((now, int(a)))
            while h and now - h[0][0] > STALL_S + 0.2:
                h.pop(0)
            win = [p for (t, p) in h if t >= now - STALL_S]
            if (abs(a - g) > STALL_ERR and cmd_age >= STALL_S and len(h) >= 4 and now - h[0][0] >= STALL_S
                    and max(win) - min(win) <= STALL_STILL):
                fix.append(j)
        if not fix:
            return
        new = list(tgt)
        for j in fix:
            new[j] = int(pos[j]); hist[j] = []
            if pos[j] > tgt[j]:
                self.api_manager.stall_cap[j] = int(pos[j])    # later commands may not push this joint closed again
        self.apply_pose(new, "Stall protection")
        self.log("warning", "Stall protection: " + ", ".join(f"{self.eval_names[j]} could not reach {tgt[j]}, held at {pos[j]}"
                                                           for j in fix))

    def apply_pose(self, positions: List[int], label: str = None):
        if label is None:
            label = "Pose"
        if len(positions) != self.n_joints:
            QMessageBox.warning(self, "Pose mismatch",
                                f"The pose has {len(positions)} values but the hand has {self.n_joints} joints")
            return
        for r, p in zip(self.rows, positions):
            r.set_value(p, emit=False)
        self._pose_dirty = True
        self.refresh_pose_line()
        self.api_manager.publish_joint_state(self.current_pose(), force=True)
        self.log("info", f"{label} → {positions}")

    def apply_pose_from_line(self):
        try:
            vals = json.loads(self.pose_line.text())
            vals = [int(v) for v in vals]
            assert all(0 <= v <= 255 for v in vals)
        except Exception:
            QMessageBox.warning(self, "Format error",
                                "Enter an array of 0–255 integers like [255, 199, 255, 255, 255, 255]")
            return
        self.apply_pose(vals, "Array")
        self.pose_line.clearFocus()

    def publish_joint_state(self):
        if self.api_manager.publish_joint_state(self.current_pose()):
            self._pose_dirty = False

    def on_home_clicked(self):
        self.apply_pose(list(self.hand_config.init_pos), "Home")

    def sync_sliders_to_actual(self):
        actual = self.last_snapshot.get("position")
        if not actual or len(actual) < self.n_joints:
            self.log("warning", "No measured position yet; cannot sync"); return
        for r, a in zip(self.rows, actual):
            r.set_value(a, emit=False)
        self.refresh_pose_line()
        self.log("info", "Sliders synced to the measured position" + f" {actual[:self.n_joints]}")

    def hold_at_measured(self, why: str):
        """Stop every motor from pushing: command each joint to where it is now."""
        pos = (self.last_snapshot or {}).get("position")
        if pos and len(pos) == self.n_joints and self.api_manager.api:
            self.apply_pose([int(p) for p in pos], f"Hold at measured ({why})")

    def on_stop_clicked(self):
        stopped = False
        if self.cycle_timer and self.cycle_timer.isActive():
            self.cycle_timer.stop(); self.cycle_timer = None; stopped = True
            self.cycle_button.setText("Cycle presets"); self.reset_preset_buttons_color()
        if self.playback_timer and self.playback_timer.isActive():
            self.playback_timer.stop(); self.playback_timer = None; stopped = True
        if self.step_timer is not None:
            self._end_step_test(aborted=True); stopped = True
        gp = getattr(self, "grasp_page", None)
        if gp is not None and gp.active:
            gp.abort(); stopped = True
        if stopped:
            self.hold_at_measured("Stop all")
        self.log("warning", "Cycle/replay stopped" if stopped else "Nothing is running")

    def on_cycle_clicked(self):
        if not self.hand_config.preset_actions:
            QMessageBox.warning(self, "No presets", "This hand model has no preset gestures"); return
        if self.cycle_timer and self.cycle_timer.isActive():
            self.on_stop_clicked(); return
        self.current_action_index = -1
        self.cycle_timer = QTimer(self); self.cycle_timer.timeout.connect(self.run_next_action)
        self.cycle_timer.start(self.loop_spin.value())
        self.cycle_button.setText("Stop cycle")
        self.log("info", "Cycling presets, interval" + f" {self.loop_spin.value()} ms")
        self.run_next_action()

    def run_next_action(self):
        names = list(self.hand_config.preset_actions.keys())
        self.reset_preset_buttons_color()
        self.current_action_index = (self.current_action_index + 1) % len(names)
        name = names[self.current_action_index]
        self.apply_pose(self.hand_config.preset_actions[name], "Cycle [{}]".format(preset_en(name)))
        for b in self.preset_buttons:
            if b.property("preset_name") == name:
                b.setProperty("active", "true"); b.style().unpolish(b); b.style().polish(b)

    def reset_preset_buttons_color(self):
        for b in self.preset_buttons:
            if b.property("active") == "true":
                b.setProperty("active", "false"); b.style().unpolish(b); b.style().polish(b)

    # ---- Record / replay ----
    def record_pose(self):
        pose = self.current_pose()
        self.recorded_poses.append(pose)
        self.rec_list.addItem(f"#{len(self.recorded_poses)} {pose}")
        self.log("info", "Recorded pose" + f" #{len(self.recorded_poses)}: {pose}")

    def delete_recorded(self):
        row = self.rec_list.currentRow()
        if row < 0:
            return
        self.recorded_poses.pop(row); self.rec_list.takeItem(row)
        for i in range(self.rec_list.count()):
            self.rec_list.item(i).setText(f"#{i + 1} {self.recorded_poses[i]}")

    def on_rec_item_activated(self, item):
        row = self.rec_list.row(item)
        if 0 <= row < len(self.recorded_poses):
            self.apply_pose(self.recorded_poses[row], "Recorded" + f" #{row + 1}")

    def play_recorded(self):
        if not self.recorded_poses:
            self.log("warning", "No recorded poses"); return
        if self.playback_timer and self.playback_timer.isActive():
            self.on_stop_clicked(); return
        self.playback_index = -1
        self.playback_timer = QTimer(self); self.playback_timer.timeout.connect(self._play_step)
        self.playback_timer.start(self.loop_spin.value())
        self.log("info", "Replaying {} recorded poses".format(len(self.recorded_poses)))
        self._play_step()

    def _play_step(self):
        self.playback_index = (self.playback_index + 1) % len(self.recorded_poses)
        self.rec_list.setCurrentRow(self.playback_index)
        self.apply_pose(self.recorded_poses[self.playback_index], "Replay" + f" #{self.playback_index + 1}")

    # ================= Status refresh =================
    def on_state(self, snap: Dict):
        self.last_snapshot = snap
        pos = snap.get("position") or []
        online = snap.get("online", False)
        if self.recorder.active:
            self._drain_samples()
        if pos and online:
            self._stall_guard(pos)
        lat = snap.get("latency_ms", -1)

        if self.api_manager.demo and online:
            self.badge_link.setText("● no hardware (simulated)" if self.api_manager.fallback_reason else "● simulated hand (demo)")
            self.badge_link.setStyleSheet(f"color:{C_WARN}; background:#FFF4E5;"
                                          f"border:none; border-radius:11px; padding:4px 12px; font-weight:600; font-size:12px;")
            self.kpi_link.set("demo", C_WARN)
        else:
            self.badge_link.setText("● hand online" if online else "● no reply")
            self.badge_link.setStyleSheet(f"color:{C_OK if online else C_ERR}; background:{'#E8F8EC' if online else '#FFECEB'};"
                                          f"border:none; border-radius:11px; padding:4px 12px; font-weight:600; font-size:12px;")
            self.kpi_link.set("online" if online else "offline", C_OK if online else C_ERR)
        self.badge_lat.setText(("Latency" + f" {lat:.1f} ms") if lat and lat > 0 else "Latency --")
        self.kpi_lat.set(f"{lat:.1f} ms" if lat and lat > 0 else "--")

        torque = snap.get("torque") or []
        for i, r in enumerate(self.rows):
            a = pos[i] if i < len(pos) else None
            r.set_actual(a)
            t = self.joint_table
            t.item(i, 1).setText(str(r.value()))
            t.item(i, 2).setText(str(a) if a is not None else "--")
            if a is not None:
                err = a - r.value()
                it = t.item(i, 3); it.setText(f"{err:+d}")
                it.setForeground(QColor(C_OK if abs(err) <= 5 else (C_WARN if abs(err) <= 20 else C_ERR)))
            else:
                t.item(i, 3).setText("--")
            t.item(i, 4).setText(str(torque[i]) if i < len(torque) else "--")

        for key, lbl in self.rb_labels.items():
            v = snap.get(key)
            if key == "speed":
                v = snap.get("speed_set"); lbl.setText(("sent" + f" {v}") if v else "not sent"); continue
            if key == "torque":
                v = snap.get("torque_set"); lbl.setText(("sent" + f" {v}") if v else "not sent"); continue
            if v in (None, []):
                lbl.setText("--")
            elif all(x == -1 for x in v):
                lbl.setText("no reply (unsupported)"); lbl.setStyleSheet(f"color:{C_MUTED};")
            else:
                lbl.setText(str(v)); lbl.setStyleSheet("")
        ss, ts = snap.get("speed_set"), snap.get("torque_set")
        self.speed_rb.setText(("sent" + f" {ss}") if ss else "not sent (send first if the hand does not move)")
        self.torque_rb.setText(("sent" + f" {ts}") if ts else "not sent (send first if the hand does not move)")

        ver = snap.get("version"); sn = snap.get("serial_number")
        self.sys_labels["version"].setText(str(ver) if ver else "--")
        self.sys_labels["serial"].setText(str(sn) if sn else "--")
        self.sys_labels["tx"].setText(str(snap.get("tx_count", 0)))

        self.update_frame_table(snap.get("last_frames") or {})
        if self.hand3d is not None:
            if pos:
                self.hand3d.set_actual(pos)
            self.hand3d.set_target(self.current_pose())
        if getattr(self, "tracking_page", None) is not None and pos:
            self.tracking_page.set_actual(pos)
        if getattr(self, "motion_capture_page", None) is not None:
            self.motion_capture_page.set_actual(pos, online=online)

    def update_frame_table(self, frames: Dict[int, tuple]):
        now = time.time()
        items = sorted(frames.items())
        if self.frame_table.rowCount() != len(items):
            self.frame_table.setRowCount(len(items))
        for row, (ft, (ts, data)) in enumerate(items):
            vals = [f"0x{ft:02X}", frame_name(ft), f"{now - ts:.1f}", " ".join(f"{d:3d}" for d in data)]
            for col, v in enumerate(vals):
                it = self.frame_table.item(row, col)
                if it is None:
                    it = QTableWidgetItem(); self.frame_table.setItem(row, col, it)
                    if col in (0, 3):
                        it.setFont(QFont("DejaVu Sans Mono", 11))
                it.setText(v)

    def on_bus_stats(self, st: Dict):
        self._last_bus_stats = st
        rx = st.get("rx_rate"); tx = st.get("tx_rate")
        self.kpi_rx.set(f"{rx:.0f}" if rx is not None else "--")
        self.kpi_tx.set(f"{tx:.0f}" if tx is not None else "--")
        errs = st.get("rx_errors", 0) + st.get("tx_errors", 0)
        drops = st.get("rx_dropped", 0) + st.get("tx_dropped", 0)
        self.kpi_err.set(f"{errs} / " + "drop" + f" {drops}", C_ERR if errs else None)
        self.badge_rate.setText(f"RX {rx:.0f} f/s" if rx is not None else "RX -- f/s")
        self.sys_labels["operstate"].setText(f"{st.get('operstate', 'n/a')}")
        if "rx_packets" in st:
            self.sys_labels["counters"].setText(
                f"rx {st['rx_packets']}  tx {st['tx_packets']}  rx_err {st['rx_errors']}  tx_err {st['tx_errors']}  "
                f"rx_drop {st['rx_dropped']}  tx_drop {st['tx_dropped']}")

    def update_matrix_display(self, matrix_data):
        if hasattr(self, "matrix_display"):
            for k, d in matrix_data.items():
                self.matrix_display.update_matrix_data(k, d)

    # ================= Log =================
    def log(self, level: str, message: str):
        if not hasattr(self, "log_view"):
            self._pending_logs = getattr(self, "_pending_logs", []) + [(level, message)]
            print(f"[{level}] {message}", flush=True)
            return
        for lv, msg in getattr(self, "_pending_logs", []):
            self._pending_logs = []
            self.log(lv, msg)
        color = {"error": "#F87171", "warning": "#FBBF24", "info": "#93C5FD"}.get(level, "#E2E8F0")
        ts = time.strftime("%H:%M:%S")
        self.log_view.moveCursor(QTextCursor.End)
        self.log_view.insertHtml(f'<span style="color:#64748B">[{ts}]</span> <span style="color:{color}">{level.upper():7s}</span> '
                                 f'<span style="color:#E2E8F0">{message}</span><br>')
        self.log_view.moveCursor(QTextCursor.End)
        if self.log_view.document().blockCount() > 800:
            cur = self.log_view.textCursor(); cur.movePosition(QTextCursor.Start)
            cur.movePosition(QTextCursor.Down, QTextCursor.KeepAnchor, 200); cur.removeSelectedText()

    def closeEvent(self, event):
        gp = getattr(self, "grasp_page", None)
        if self.step_timer is not None or (gp is not None and gp.active):
            self.on_stop_clicked()                   # abort the test / grasp and hold at the measured pose
        else:
            self.hold_at_measured("closing")
        if self.recorder.active:
            self.stop_recording()                    # keep what was recorded
        for t in (self.cycle_timer, self.playback_timer, self.publish_timer, self.step_timer):
            if t and t.isActive():
                t.stop()
        if getattr(self, "tracking_page", None) is not None:
            self.tracking_page.shutdown()
        if getattr(self, "motion_capture_page", None) is not None:
            self.motion_capture_page.shutdown()
        self.api_manager.shutdown()
        super().closeEvent(event)


def main():
    import argparse
    ap = argparse.ArgumentParser(description="LinkerHand control console")
    ap.add_argument("--demo", action="store_true",
                    help="run without hardware on a simulated hand (demo_api.py)")
    args, qt_args = ap.parse_known_args()
    # Non-headless opencv points the Qt plugin path at its bundled Qt, which conflicts with PyQt5 and crashes xcb; clear it before creating QApplication
    os.environ.pop("QT_QPA_PLATFORM_PLUGIN_PATH", None)
    os.environ.pop("QT_PLUGIN_PATH", None)
    app = QApplication([sys.argv[0]] + qt_args)
    app.setStyle("Fusion")
    app.setApplicationName("LinkerHand Control")
    _icon = os.path.join(current_dir, "docs", "icon.png")
    if os.path.exists(_icon):
        from PyQt5.QtGui import QIcon
        app.setWindowIcon(QIcon(_icon))              # on macOS this is also the Dock icon
    try:
        api_manager = HandApiManager(demo=args.demo)
    except (Exception, SystemExit) as e:   # the SDK calls sys.exit() when can0 is down
        # No hardware (adapter unplugged, port busy, can0 down …): still open the app on the simulated hand;
        # the top bar gets a "Connect hardware" button to retry.
        reason = str(e) or type(e).__name__
        print(f"[warning] hardware init failed, opening with a simulated hand: {reason}", flush=True)
        api_manager = HandApiManager(demo=True)
        api_manager.fallback_reason = reason
    window = HandControlGUI(api_manager)
    if api_manager.fallback_reason:
        window.log("warning", f"No hardware connection ({api_manager.fallback_reason}). Opened with a simulated hand; "
                              "plug in the USB-CAN adapter, power the hand, then click \"Connect hardware\".")
    window.resize(1480, 900)
    window.show()
    code = app.exec_()
    api_manager.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
