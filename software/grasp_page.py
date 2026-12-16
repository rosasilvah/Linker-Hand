# -*- coding: utf-8 -*-
"""Grasp & hold page (clinical feature: prosthetic grasp). The logic is in grasp.py; this page runs it at ~40 Hz
on the hand's latest position, sends its poses through the main window, and keeps a table of trials.

Course test: close on a soft object until the position error shows contact; release on a key; 10 tries.
"""
import csv
import os
import time
from typing import Callable, Dict, List, Optional, Tuple

import numpy as np
from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QKeySequence
from PyQt5.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QGridLayout, QLabel, QPushButton, QGroupBox, QSpinBox, QCheckBox,
    QTableWidget, QTableWidgetItem, QHeaderView, QAbstractItemView, QShortcut,
)

import grasp as G

TICK_MS = 25
DEFAULT_FINGERS = (0, 2, 3, 4, 5)            # power grasp: thumb flex + four fingers (thumb abduction is preshaped)


class GraspPage(QWidget):
    send_pose = pyqtSignal(list, str)
    set_speed = pyqtSignal(int)
    set_torque = pyqtSignal(int)
    trial_started = pyqtSignal()
    trial_finished = pyqtSignal(dict)
    demo_object = pyqtSignal(bool)

    def __init__(self, names: List[str], get_latest: Callable[[], Optional[Tuple[float, List[int]]]],
                 recordings_dir: str, demo: bool = False, parent=None):
        super().__init__(parent)
        self.names = list(names)
        self.get_latest = get_latest
        self.recordings_dir = recordings_dir
        self.ctrl: Optional[G.GraspController] = None
        self.trials: List[Dict] = []
        self.csv_path = os.path.join(recordings_dir, time.strftime("grasp_trials_%Y%m%d_%H%M%S.csv"))
        self._last_t = None
        self.allowed = None                        # set by the main window: callable -> bool (no tracking / test running)
        self.timer = QTimer(self); self.timer.setInterval(TICK_MS); self.timer.timeout.connect(self._tick)

        root = QHBoxLayout(self); root.setContentsMargins(0, 0, 0, 0); root.setSpacing(12)
        left = QVBoxLayout(); left.setSpacing(10)
        box = QGroupBox("Grasp and hold — close on an object until the position error shows contact, hold gently, release")
        g = QGridLayout(box); g.setHorizontalSpacing(10); g.setVerticalSpacing(8)
        g.addWidget(QLabel("Fingers that close:"), 0, 0)
        self.chk: List[QCheckBox] = []
        for i, n in enumerate(self.names):
            c = QCheckBox(n); c.setChecked(i in DEFAULT_FINGERS)
            if i == G.THUMB_ABD:
                c.setChecked(False); c.setEnabled(False); c.setToolTip("Thumb abduction is set by the preshape below, not closed")
            g.addWidget(c, 1 + i // 3, i % 3); self.chk.append(c)
        g.addWidget(QLabel("Thumb preshape (abduction, 0–255):"), 3, 0)
        self.thumb = QSpinBox(); self.thumb.setRange(0, 255); self.thumb.setValue(100); g.addWidget(self.thumb, 3, 1)
        g.addWidget(QLabel("Speed:"), 4, 0)
        self.speed = QSpinBox(); self.speed.setRange(1, 255); self.speed.setValue(120); g.addWidget(self.speed, 4, 1)
        g.addWidget(QLabel("Torque limit (≤ 150):"), 5, 0)
        self.torque = QSpinBox(); self.torque.setRange(20, 150); self.torque.setValue(120); g.addWidget(self.torque, 5, 1)
        self.chk_obj = QCheckBox("Simulated soft object (demo only)")
        self.chk_obj.setVisible(demo); self.chk_obj.setChecked(False)
        self.chk_obj.toggled.connect(self.demo_object.emit)
        g.addWidget(self.chk_obj, 6, 0, 1, 3)
        btns = QHBoxLayout()
        self.btn_grasp = QPushButton("Grasp"); self.btn_grasp.setProperty("category", "primary"); self.btn_grasp.clicked.connect(self.grasp)
        self.btn_release = QPushButton("Release (Space)"); self.btn_release.setProperty("category", "action")
        self.btn_release.clicked.connect(self.release); self.btn_release.setEnabled(False)
        self.btn_stop = QPushButton("Stop"); self.btn_stop.setProperty("category", "danger"); self.btn_stop.clicked.connect(self.abort)
        for b in (self.btn_grasp, self.btn_release, self.btn_stop):
            btns.addWidget(b)
        g.addLayout(btns, 7, 0, 1, 3)
        left.addWidget(box)
        self.state_lbl = QLabel("Put the object in the open hand, then Grasp. Space releases.")
        self.state_lbl.setObjectName("Kpi"); self.state_lbl.setWordWrap(True)
        left.addWidget(self.state_lbl)
        self.detail_lbl = QLabel(""); self.detail_lbl.setObjectName("Muted"); self.detail_lbl.setWordWrap(True)
        left.addWidget(self.detail_lbl)
        note = QLabel(f"Contact = a finger stopped ≥ {G.ERR_MIN} counts short of its target. It is then held {G.SQUEEZE} counts "
                      f"past where it stopped, not squeezed with the full torque. 'Lost contact' = a held finger reached its hold "
                      f"target (nothing resisting). Run some trials with an empty hand too: they should all say 'no object'.")
        note.setObjectName("Muted"); note.setWordWrap(True); left.addWidget(note)
        left.addStretch()
        root.addLayout(left, 1)

        right = QVBoxLayout(); right.setSpacing(8)
        tg = QGroupBox("Trials"); tl = QVBoxLayout(tg)
        self.summary = QLabel("No trials yet."); self.summary.setWordWrap(True); tl.addWidget(self.summary)
        self.table = QTableWidget(0, 6)
        self.table.setHorizontalHeaderLabels(["#", "Result", "Contact detected (ms)", "Stopped at", "Lost contact", "Held (s)"])
        self.table.verticalHeader().setVisible(False)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeToContents)
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers); self.table.setAlternatingRowColors(True); self.table.setShowGrid(False)
        tl.addWidget(self.table, 1)
        row = QHBoxLayout()
        b_clear = QPushButton("New series (clear table)"); b_clear.clicked.connect(self.clear_trials); row.addWidget(b_clear)
        self.saved_lbl = QLabel(""); self.saved_lbl.setObjectName("Muted"); row.addWidget(self.saved_lbl, 1)
        tl.addLayout(row)
        right.addWidget(tg, 1)
        root.addLayout(right, 1)

        sc = QShortcut(QKeySequence(Qt.Key_Space), self); sc.setContext(Qt.WindowShortcut); sc.activated.connect(self._space)

    # ---------------- trial ----------------
    @property
    def active(self) -> bool:
        return self.ctrl is not None and self.ctrl.state != "idle"

    def grasp(self):
        if self.active or (self.allowed is not None and not self.allowed()):
            return
        fingers = [i for i, c in enumerate(self.chk) if c.isChecked() and c.isEnabled()]
        if not fingers:
            self.state_lbl.setText("Select at least one finger."); return
        self.ctrl = G.GraspController(len(self.names), fingers, self.thumb.value(), self.names)
        self.trial_started.emit()                              # main window: start recording, lock other controls
        self.set_torque.emit(self.torque.value()); self.set_speed.emit(self.speed.value())
        self._last_t = None
        self.send_pose.emit(self.ctrl.start(time.time()), "Grasp: preshape")
        self.btn_grasp.setEnabled(False); self.btn_release.setEnabled(True)
        self.state_lbl.setText("Preshaping the thumb…"); self.detail_lbl.setText("")
        self.timer.start()

    def _tick(self):
        if not self.active:
            return
        latest = self.get_latest()
        if latest is None:
            return
        t, pos = latest
        if self._last_t is not None and t <= self._last_t:
            return                                             # no new position since the last tick
        self._last_t = t
        before = self.ctrl.state
        new = self.ctrl.update(t, pos)
        if new is not None:
            self.send_pose.emit(new, "Grasp: hold where contact was found" if self.ctrl.contact else "Grasp: close")
        st = self.ctrl.state
        if st == "closing":
            self.state_lbl.setText("Closing… waiting for contact")
        elif st == "holding":
            nc, nf = len(self.ctrl.contact), len(self.ctrl.fingers)
            word = "Holding" if nc == nf else ("Holding (partial)" if nc else "No object found")
            self.state_lbl.setText(f"{word}: {nc} of {nf} fingers in contact. Space releases.")
            if self.ctrl.slipped:
                self.state_lbl.setText(self.state_lbl.text() + f"  Lost contact: {', '.join(self.names[j] for j in self.ctrl.slipped)}")
        if self.ctrl.contact:
            self.detail_lbl.setText("Contact: " + ", ".join(f"{self.names[j]} at {c['pos']} after {c['t_ms']} ms"
                                                          for j, c in self.ctrl.contact.items()))

    def _space(self):
        if self.isVisible() and self.active:
            self.release()

    def release(self):
        if not self.active:
            return
        self.timer.stop()
        rec = self.ctrl.release(time.time())
        self.send_pose.emit([255] * len(self.names), "Grasp: release")
        self.btn_grasp.setEnabled(True); self.btn_release.setEnabled(False)
        self._add_trial(rec)
        self.state_lbl.setText(f"Released — trial {len(self.trials)}: {rec['result']}")
        self.trial_finished.emit(rec)

    def abort(self):
        if self.active:
            self.release()

    # ---------------- results ----------------
    def _add_trial(self, rec: Dict):
        rec = dict(rec, n=len(self.trials) + 1, time=time.strftime("%H:%M:%S"),
                   speed=self.speed.value(), torque=self.torque.value(), thumb_preshape=self.thumb.value())
        self.trials.append(rec)
        r = self.table.rowCount(); self.table.insertRow(r)
        stopped = ", ".join(f"{k} {v['pos']}" for k, v in rec["contacts"].items()) or "—"
        cells = [str(rec["n"]), rec["result"], "--" if rec["detect_ms_max"] is None else str(rec["detect_ms_max"]),
                 stopped, ", ".join(rec["slipped"]) or "no", "--" if rec["hold_s"] is None else str(rec["hold_s"])]
        for c, v in enumerate(cells):
            it = QTableWidgetItem(v); it.setTextAlignment(Qt.AlignCenter); self.table.setItem(r, c, it)
        self.table.scrollToBottom()
        self._summarize()
        self._save(rec)

    def _summarize(self):
        n = len(self.trials)
        held = sum(1 for t in self.trials if t["result"] == "held")
        det = [t["detect_ms_max"] for t in self.trials if t["result"] == "held" and t["detect_ms_max"] is not None]
        lost = sum(1 for t in self.trials if t["slipped"])
        empty = sum(1 for t in self.trials if t["result"] == "no object")
        txt = f"{n} trials: held {held}, partial {sum(1 for t in self.trials if t['result'] == 'partial')}, no object {empty}"
        if det:
            sd = f" ± {np.std(det, ddof=1):.0f}" if len(det) > 1 else ""
            txt += f". Contact detected after {np.mean(det):.0f}{sd} ms (last finger, held trials)"
        txt += f"; lost contact while holding in {lost}."
        self.summary.setText(txt)

    def _save(self, rec: Dict):
        try:
            os.makedirs(self.recordings_dir, exist_ok=True)
            new = not os.path.exists(self.csv_path)
            with open(self.csv_path, "a", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                if new:
                    w.writerow(["n", "time", "result", "fingers", "detect_ms_last", "detect_ms_mean", "contacts",
                                "closed_fully", "lost_contact", "hold_s", "speed", "torque", "thumb_preshape",
                                "false_contacts_cancelled"])
                w.writerow([rec["n"], rec["time"], rec["result"], " ".join(rec["fingers"]), rec["detect_ms_max"],
                            rec["detect_ms_mean"], "; ".join(f"{k}={v['pos']}@{v['t_ms']}ms" for k, v in rec["contacts"].items()),
                            " ".join(rec["closed_fully"]), " ".join(rec["slipped"]), rec["hold_s"], rec["speed"],
                            rec["torque"], rec["thumb_preshape"], rec.get("false_contacts_cancelled", 0)])
            self.saved_lbl.setText(f"Saved to {os.path.basename(self.csv_path)}")
        except Exception as e:
            self.saved_lbl.setText(f"Save failed: {e}")

    def clear_trials(self):
        if self.active:
            return
        self.trials = []; self.table.setRowCount(0); self.summary.setText("No trials yet.")
        self.csv_path = os.path.join(self.recordings_dir, time.strftime("grasp_trials_%Y%m%d_%H%M%S.csv"))
        self.saved_lbl.setText("")

    def set_locked(self, locked: bool):
        """Another test is driving the hand."""
        if not self.active:
            self.btn_grasp.setEnabled(not locked)
