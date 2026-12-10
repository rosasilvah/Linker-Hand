# -*- coding: utf-8 -*-
"""Single-joint angle sweep capture and plotting for the L6 console."""
import csv
import os
import time

from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QLabel, QPushButton,
    QComboBox, QSpinBox, QGroupBox, QFileDialog, QMessageBox,
)

try:
    import pyqtgraph as pg
except Exception:
    pg = None


class MotionCapturePage(QWidget):
    """Pre-position one L6 joint, sweep it, and record measured feedback."""
    command_pose = pyqtSignal(list)
    set_speed = pyqtSignal(int)

    def __init__(self, joint_names, joint_model, demo=False, parent=None):
        super().__init__(parent)
        self.joint_names = list(joint_names)
        self.display_names = ["Thumb flexion", "Thumb abduction", "Index", "Middle", "Ring", "Pinky"]
        self.display_names = self.display_names[:len(self.joint_names)]
        self.joint_model = list(joint_model)
        self.demo = demo
        self.actual = None
        self.hand_online = False
        self.phase = "idle"
        self.samples = []
        self.runs = []
        self.started_at = 0.0
        self.stable_count = 0
        self.wait_count = 0
        self.base_pose = None
        self.timer = QTimer(self)
        self.timer.setInterval(100)  # use the app's 10 Hz status feedback cadence
        self.timer.timeout.connect(self._tick)
        self._build_ui()

    def _build_ui(self):
        root = QVBoxLayout(self)
        root.setContentsMargins(8, 8, 8, 8)
        controls = QGroupBox("Single-finger motion experiment")
        layout = QVBoxLayout(controls)
        row1 = QHBoxLayout()
        self.finger = QComboBox()
        self.finger.addItems(self.display_names)
        self.finger.setMaximumWidth(180)
        row1.addWidget(QLabel("Finger:")); row1.addWidget(self.finger)
        self.start_angle = QSpinBox(); self.start_angle.setRange(-180, 180); self.start_angle.setValue(0)
        self.end_angle = QSpinBox(); self.end_angle.setRange(-180, 180); self.end_angle.setValue(90)
        self.start_angle.setMaximumWidth(100); self.end_angle.setMaximumWidth(100)
        row1.addSpacing(16); row1.addWidget(QLabel("Start angle (°):")); row1.addWidget(self.start_angle)
        row1.addSpacing(12); row1.addWidget(QLabel("End angle (°):")); row1.addWidget(self.end_angle)
        row1.addStretch()
        layout.addLayout(row1)
        row2 = QHBoxLayout()
        self.speed = QSpinBox(); self.speed.setRange(1, 255); self.speed.setValue(50)
        self.speed.setToolTip("L6 speed setting (0–255). Run once at 50 and again at 255 to compare.")
        self.speed.setMaximumWidth(100)
        row2.addWidget(QLabel("Speed:")); row2.addWidget(self.speed)
        self.mapping = QLabel(""); self.mapping.setObjectName("Muted")
        row2.addSpacing(12); row2.addWidget(self.mapping, 1)
        layout.addLayout(row2)
        self.error_lbl = QLabel("Target − actual error: —")
        self.error_lbl.setObjectName("Kpi")
        layout.addWidget(self.error_lbl)
        self.error_bar_hint = QLabel("Vertical bars on the plot show target-to-actual angle error at each sample.")
        self.error_bar_hint.setObjectName("Muted")
        layout.addWidget(self.error_bar_hint)
        row = QHBoxLayout()
        self.run_btn = QPushButton("Run capture"); self.run_btn.setProperty("category", "primary")
        self.run_btn.clicked.connect(self.start_capture)
        self.stop_btn = QPushButton("Stop capture / motion"); self.stop_btn.setProperty("category", "danger")
        self.stop_btn.clicked.connect(self.stop_capture); self.stop_btn.setEnabled(False)
        self.save_btn = QPushButton("Save CSV…"); self.save_btn.clicked.connect(self.save_csv); self.save_btn.setEnabled(False)
        self.clear_btn = QPushButton("Clear plot"); self.clear_btn.clicked.connect(self.clear_runs)
        row.addWidget(self.run_btn); row.addWidget(self.stop_btn); row.addWidget(self.save_btn); row.addWidget(self.clear_btn); row.addStretch()
        layout.addLayout(row)
        self.status = QLabel("Select a finger and run at speed 50, then repeat at speed 255. Other fingers stay at their measured positions.")
        self.status.setWordWrap(True)
        layout.addWidget(self.status)
        root.addWidget(controls)
        if pg is None:
            self.plot = None
            root.addWidget(QLabel("Plot unavailable: install the app dependency pyqtgraph."), 1)
        else:
            self.plot = pg.PlotWidget()
            self.plot.setBackground("w")
            # Avoid pyqtgraph's SI-prefix scaling on the degree symbol (which made 47° look like 0.47).
            self.plot.setLabel("left", "Finger angle (degrees)")
            self.plot.setLabel("bottom", "Time from move command (seconds)")
            self.plot.addLegend()
            self.plot.showGrid(x=True, y=True, alpha=0.2)
            root.addWidget(self.plot, 1)
        self.finger.currentIndexChanged.connect(self._refresh_mapping)
        self._refresh_mapping()

    def _angle_limits(self, index):
        joint = self.joint_model[index]
        return float(joint.lower), float(joint.upper)

    def _angle_from_count(self, index, count):
        lower, upper = self._angle_limits(index)
        radians = upper + (lower - upper) * (float(count) / 255.0)
        import math
        return math.degrees(radians)

    def _count_from_angle(self, index, degrees):
        import math
        lower, upper = self._angle_limits(index)
        if abs(lower - upper) < 1e-9:
            raise ValueError("The selected joint has no angle range in the loaded model.")
        rad = math.radians(float(degrees))
        count = 255.0 * (rad - upper) / (lower - upper)
        if count < -0.5 or count > 255.5:
            lo, hi = sorted((self._angle_from_count(index, 0), self._angle_from_count(index, 255)))
            raise ValueError(f"Angle is outside this finger's model range ({lo:.1f}° to {hi:.1f}°).")
        return max(0, min(255, int(round(count))))

    def _refresh_mapping(self, *_):
        i = self.finger.currentIndex()
        if i < 0 or i >= len(self.joint_model) or self.joint_model[i] is None:
            self.mapping.setText("Joint angle mapping unavailable; cannot run degree-based capture.")
            self.status.setText("The selected finger has no matching joint in the loaded L6 model.")
            self.run_btn.setEnabled(False)
            return
        a0, a1 = self._angle_from_count(i, 0), self._angle_from_count(i, 255)
        low, high = sorted((a0, a1))
        self.start_angle.setRange(int(low), int(high))
        self.end_angle.setRange(int(low), int(high))
        self.mapping.setText(f"L6 position range: 0 → {a0:.1f}°, 255 → {a1:.1f}° (model limits)")
        if self.plot is not None:
            self.plot.setYRange(low - 2.0, high + 2.0, padding=0)
        if high < 90:
            self.status.setText(f"This L6 joint supports {low:.0f}° to {high:.0f}° in the loaded model; a 90° target is outside its range. Other fingers stay at their measured positions.")
        else:
            self.status.setText("Choose a start and end angle within this finger's model range. Other fingers stay at their measured positions.")
        self.run_btn.setEnabled(self.phase == "idle")

    def set_actual(self, positions, online=False):
        self.hand_online = bool(online)
        if positions and len(positions) >= len(self.joint_names):
            self.actual = [int(v) for v in positions[:len(self.joint_names)]]

    def start_capture(self):
        if self.phase != "idle":
            return
        if self.demo:
            QMessageBox.warning(self, "Simulated hand", "Connect to the physical hand before recording experiment data. Demo values are simulated.")
            return
        if not self.hand_online:
            QMessageBox.warning(self, "Hand offline", "Wait until the app shows the physical hand as online before starting a motion capture.")
            return
        if self.actual is None:
            QMessageBox.warning(self, "No measured position", "Wait until the app shows live measured positions, then try again.")
            return
        i = self.finger.currentIndex()
        try:
            start = self._count_from_angle(i, self.start_angle.value())
            end = self._count_from_angle(i, self.end_angle.value())
        except ValueError as e:
            QMessageBox.warning(self, "Angle out of range", str(e)); return
        if start == end:
            QMessageBox.warning(self, "No motion", "Choose different start and end angles."); return
        answer = QMessageBox.question(self, "Move one finger", f"Move {self.joint_names[i]} from {self.start_angle.value()}° to {self.end_angle.value()}° at speed {self.speed.value()}?\n\nThe app will first position that finger at the start angle. Keep the hand clear.", QMessageBox.Yes | QMessageBox.Cancel, QMessageBox.Cancel)
        if answer != QMessageBox.Yes:
            return
        self.base_pose = list(self.actual)
        self.base_pose[i] = start
        self.target_count = end
        self.capture_index = i
        self.capture_speed = self.speed.value()
        self.samples = []
        self.stable_count = 0
        self.wait_count = 0
        self.phase = "positioning"
        self.run_btn.setEnabled(False); self.stop_btn.setEnabled(True); self.save_btn.setEnabled(False)
        self.status.setText("Setting speed and moving the selected finger to its start angle…")
        self.set_speed.emit(self.capture_speed)
        self.command_pose.emit(self.base_pose)
        self.timer.start()

    def _tick(self):
        if self.actual is None:
            return
        if not self.hand_online:
            self.stop_capture("Hand went offline; capture stopped.", hold_current=False)
            return
        self.wait_count += 1
        current = self.actual[self.capture_index]
        if self.phase == "positioning":
            start_count = self.base_pose[self.capture_index]
            if abs(current - start_count) <= 3:
                self.stable_count += 1
            else:
                self.stable_count = 0
            if self.stable_count >= 4:
                self.phase = "capturing"
                self.started_at = time.monotonic()
                self.stable_count = 0
                self.status.setText("Capturing motion…")
                self._record_sample()
                self.base_pose[self.capture_index] = self.target_count
                self.command_pose.emit(list(self.base_pose))
            elif self.wait_count >= 150:
                self.stop_capture("Timed out while positioning at the start angle.")
        elif self.phase == "capturing":
            self._record_sample()
            if abs(current - self.target_count) <= 3:
                self.stable_count += 1
            else:
                self.stable_count = 0
            if self.stable_count >= 5:
                self.stop_capture("Capture complete: finger reached the target and settled.", hold_current=False)
            elif time.monotonic() - self.started_at >= 15:
                self.stop_capture("Capture stopped after 15 s; the measured trace is retained.")

    def _record_sample(self):
        elapsed = time.monotonic() - self.started_at
        measured = self.actual[self.capture_index]
        self.samples.append({
            "time_s": elapsed,
            "target_angle_deg": float(self.end_angle.value()),
            "actual_angle_deg": self._angle_from_count(self.capture_index, measured),
            "error_deg": float(self.end_angle.value()) - self._angle_from_count(self.capture_index, measured),
            "target_count": self.target_count,
            "measured_count": measured,
            "error_count": self.target_count - measured,
            "speed": self.capture_speed,
        })
        sample = self.samples[-1]
        self.error_lbl.setText(f"Target − actual error: {sample['error_deg']:+.1f}°  ({sample['error_count']:+d} counts)")
        self._draw_current()

    def _draw_current(self):
        if self.plot is None or not self.samples:
            return
        self.plot.clear(); self.plot.addLegend(); self.plot.showGrid(x=True, y=True, alpha=0.2)
        for run in self.runs:
            self._draw_run(run)
        if self.phase == "capturing" and self.samples:
            x = [p["time_s"] for p in self.samples]
            y = [p["actual_angle_deg"] for p in self.samples]
            color = pg.intColor(len(self.runs), hues=max(8, len(self.runs) + 1))
            self.plot.plot(x, y, pen=pg.mkPen(color, width=2), name=f"speed {self.capture_speed} actual")
            self.plot.plot([x[0], x[-1]], [self.end_angle.value()] * 2,
                           pen=pg.mkPen("#6E6E73", width=2, style=Qt.DashLine),
                           name=f"speed {self.capture_speed} target")
            self._add_error_bars(self.samples)
        self._apply_angle_range()

    def _draw_run(self, run):
        x = [p["time_s"] for p in run["samples"]]
        y = [p["actual_angle_deg"] for p in run["samples"]]
        color = pg.intColor(run["color_index"], hues=max(8, len(self.runs) + 1))
        self.plot.plot(x, y, pen=pg.mkPen(color, width=2), name=f"{run['finger']} speed {run['speed']} actual")
        if x:
            self.plot.plot([x[0], x[-1]], [run["target_angle"]] * 2,
                           pen=pg.mkPen("#6E6E73", width=2, style=Qt.DashLine), name=f"speed {run['speed']} target")
            self._add_error_bars(run["samples"])

    def _apply_angle_range(self):
        i = self.finger.currentIndex()
        if 0 <= i < len(self.joint_model) and self.joint_model[i] is not None:
            bounds = [self._angle_from_count(i, 0), self._angle_from_count(i, 255)]
            self.plot.setYRange(min(bounds) - 2.0, max(bounds) + 2.0, padding=0)

    def _add_error_bars(self, samples):
        """Draw a vertical target-to-actual segment at each sampled timestamp."""
        if not samples:
            return
        actual = [p["actual_angle_deg"] for p in samples]
        target = [p["target_angle_deg"] for p in samples]
        self.plot.addItem(pg.ErrorBarItem(
            x=[p["time_s"] for p in samples], y=actual,
            top=[max(t - a, 0.0) for t, a in zip(target, actual)],
            bottom=[max(a - t, 0.0) for t, a in zip(target, actual)],
            beam=6, pen=pg.mkPen("#FF3B30", width=1.5),
        ))

    def stop_capture(self, message="Capture stopped by user.", hold_current=True):
        if self.phase == "idle":
            return
        self.timer.stop()
        if hold_current and self.actual is not None:
            # Retarget to the latest measured pose so stopping a run also halts its in-progress sweep.
            self.command_pose.emit(list(self.actual))
        self.phase = "idle"
        self.run_btn.setEnabled(True); self.stop_btn.setEnabled(False)
        if self.samples:
            self.runs.append({"speed": self.capture_speed, "samples": list(self.samples), "color_index": len(self.runs),
                              "finger": self.display_names[self.capture_index], "target_angle": self.end_angle.value()})
            self.save_btn.setEnabled(True)
        self.status.setText(message + (f" Recorded {len(self.samples)} samples." if self.samples else " No samples recorded."))
        self._draw_current()

    def clear_runs(self):
        if self.phase != "idle":
            return
        self.runs.clear(); self.samples.clear()
        self.error_lbl.setText("Target − actual error: —")
        if self.plot is not None:
            self.plot.clear(); self.plot.addLegend(); self.plot.showGrid(x=True, y=True, alpha=0.2)
            self._apply_angle_range()
        self.save_btn.setEnabled(False)

    def save_csv(self):
        if not self.runs:
            return
        path, _ = QFileDialog.getSaveFileName(self, "Save motion capture", os.path.expanduser("~/Desktop/linkerhand_motion.csv"), "CSV files (*.csv)")
        if not path:
            return
        if not path.lower().endswith(".csv"):
            path += ".csv"
        with open(path, "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=["run", "finger", "time_s", "speed", "target_angle_deg", "actual_angle_deg", "error_deg", "target_count", "measured_count", "error_count"])
            writer.writeheader()
            for n, run in enumerate(self.runs, 1):
                for sample in run["samples"]:
                    writer.writerow({"run": n, "finger": run["finger"], **sample})
        self.status.setText(f"Saved {sum(len(r['samples']) for r in self.runs)} samples to {path}")

    def shutdown(self):
        self.timer.stop()
