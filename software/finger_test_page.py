# -*- coding: utf-8 -*-
"""Finger test page: each finger closes and opens alone, at a slow and a fast speed setting.

The course requirement ("each finger at two speeds", LinkerHand L6: speed 50 and 255): one button per finger, a speed
setting, and a full run of every finger x both speeds x 3 trials. The main window runs the motion program and records it
(the same 40 Hz background sampling as the Evaluation tab); eval_recorder.compute_finger_test() turns the recording into
close/open times (mean ± SD), motion onset and how far the other fingers moved. This page only shows controls and results.
"""
from typing import Dict, List, Optional

from eval_recorder import group_moves

from PyQt5.QtCore import Qt, pyqtSignal
from PyQt5.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QGridLayout, QLabel, QPushButton, QGroupBox, QSpinBox,
    QTableWidget, QTableWidgetItem, QHeaderView, QAbstractItemView, QComboBox, QSplitter,
)

try:
    import pyqtgraph as pg
except Exception:                                    # the page still works without the plot
    pg = None

SLOW, FAST = 50, 255                                 # speed settings from the project slides
TRIALS = 3


class FingerTestPage(QWidget):
    run_single = pyqtSignal(int, int)                # joint index, speed
    run_full = pyqtSignal(int)                       # trials per finger and speed
    stop_requested = pyqtSignal()

    def __init__(self, display_names: List[str], parent=None):
        super().__init__(parent)
        self.names = list(display_names)
        self.result: Optional[Dict] = None
        root = QHBoxLayout(self); root.setContentsMargins(0, 0, 0, 0); root.setSpacing(12)
        split = QSplitter(Qt.Horizontal)

        # ---- left: controls + results table ----
        left = QWidget(); ll = QVBoxLayout(left); ll.setContentsMargins(0, 0, 0, 0); ll.setSpacing(10)
        box = QGroupBox("Each finger alone, slow and fast (0 = fully bent, 255 = open)")
        g = QGridLayout(box); g.setHorizontalSpacing(8); g.setVerticalSpacing(8)
        g.addWidget(QLabel("Speed setting:"), 0, 0)
        self.speed = QSpinBox(); self.speed.setRange(1, 255); self.speed.setValue(SLOW); g.addWidget(self.speed, 0, 1)
        b_slow = QPushButton(f"Slow ({SLOW})"); b_slow.clicked.connect(lambda: self.speed.setValue(SLOW)); g.addWidget(b_slow, 0, 2)
        b_fast = QPushButton(f"Fast ({FAST})"); b_fast.clicked.connect(lambda: self.speed.setValue(FAST)); g.addWidget(b_fast, 0, 3)
        self.finger_buttons: List[QPushButton] = []
        for i, n in enumerate(self.names):
            b = QPushButton(f"Close + open {n}"); b.setProperty("category", "preset")
            b.setToolTip("All fingers open, then this finger closes fully and opens again at the speed above (one recorded trial)")
            b.clicked.connect(lambda _=False, j=i: self.run_single.emit(j, self.speed.value()))
            g.addWidget(b, 1 + i // 2, (i % 2) * 2, 1, 2)
            self.finger_buttons.append(b)
        row = 1 + (len(self.names) + 1) // 2
        self.btn_full = QPushButton(f"Run full test: every finger × speed {SLOW} and {FAST} × {TRIALS} trials (≈ 2.5 min)")
        self.btn_full.setProperty("category", "primary"); self.btn_full.clicked.connect(lambda: self.run_full.emit(TRIALS))
        g.addWidget(self.btn_full, row, 0, 1, 4)
        self.btn_stop = QPushButton("Stop"); self.btn_stop.setProperty("category", "danger"); self.btn_stop.setEnabled(False)
        self.btn_stop.clicked.connect(self.stop_requested.emit)
        g.addWidget(self.btn_stop, row + 1, 0, 1, 3)
        self.btn_clear = QPushButton("Clear results"); self.btn_clear.clicked.connect(self.clear_results)
        g.addWidget(self.btn_clear, row + 1, 3)
        ll.addWidget(box)

        self.status = QLabel("Keep the hand clear. Each run starts with all fingers open; the others stay open while one finger moves.")
        self.status.setWordWrap(True); self.status.setObjectName("Muted")
        ll.addWidget(self.status)

        res = QGroupBox("Results (mean ± SD over trials; times from command to within 5 counts of the target)")
        rl = QVBoxLayout(res)
        self.table = QTableWidget(len(self.names), 6)
        self.table.setHorizontalHeaderLabels([f"Close @{SLOW}", f"Close @{FAST}", f"Open @{SLOW}", f"Open @{FAST}",
                                              "Onset", "Others moved"])
        self.table.setVerticalHeaderLabels(self.names)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers); self.table.setSelectionMode(QAbstractItemView.NoSelection)
        self.table.setAlternatingRowColors(True); self.table.setShowGrid(False)
        for r in range(len(self.names)):
            for c in range(6):
                it = QTableWidgetItem("--"); it.setTextAlignment(Qt.AlignCenter); self.table.setItem(r, c, it)
        self.table.setFixedHeight(40 + 32 * len(self.names))
        rl.addWidget(self.table)
        note = QLabel("Onset = command → finger starts moving (median over all its moves). Others moved = largest change of any "
                      "other finger during a move, in counts (the real hand reads ±2 at rest). Each run is saved to recordings/.")
        note.setWordWrap(True); note.setObjectName("Muted"); rl.addWidget(note)
        ll.addWidget(res); ll.addStretch()
        split.addWidget(left)

        # ---- right: plot of one finger, slow vs fast ----
        right = QWidget(); rl2 = QVBoxLayout(right); rl2.setContentsMargins(0, 0, 0, 0)
        top = QHBoxLayout(); top.addWidget(QLabel("Plot finger:"))
        self.plot_finger = QComboBox(); self.plot_finger.addItems(self.names); self.plot_finger.setCurrentIndex(min(2, len(self.names) - 1))
        self.plot_finger.currentIndexChanged.connect(self._draw); top.addWidget(self.plot_finger); top.addStretch()
        rl2.addLayout(top)
        if pg is not None:
            self.plot = pg.PlotWidget(); self.plot.setBackground("w"); self.plot.showGrid(x=True, y=True, alpha=0.2)
            self.plot.setLabel("left", "Measured position (0–255)"); self.plot.setLabel("bottom", "Time from command (s)")
            self.plot.addLegend(); rl2.addWidget(self.plot, 1)
        else:
            self.plot = None; rl2.addWidget(QLabel("Plot unavailable: install pyqtgraph."), 1)
        split.addWidget(right)
        split.setSizes([620, 620])
        root.addWidget(split)

    # ---------------- called by the main window ----------------
    def set_running(self, running: bool, text: str = ""):
        for w in self.finger_buttons + [self.btn_full, self.btn_clear]:
            w.setEnabled(not running)
        self.btn_stop.setEnabled(running)
        if text:
            self.status.setText(text)

    def show_results(self, result: Dict, saved: str = ""):
        """Results accumulate over runs (e.g. Index at speed 50, then at 255) until Clear results."""
        moves = (self.result or {}).get("moves", []) + result.get("moves", [])
        self.result = {"moves": moves, "groups": group_moves(moves)}
        self._fill(saved, len(result.get("moves", [])))

    def clear_results(self):
        self.result = None
        for r in range(self.table.rowCount()):
            for c in range(self.table.columnCount()):
                self.table.item(r, c).setText("--"); self.table.item(r, c).setToolTip("")
        self.status.setText("Results cleared.")
        self._draw()

    def _fill(self, saved: str = "", n_new: int = 0):
        groups = self.result.get("groups", {})
        for r, n in enumerate(self.names):
            cells = []
            for direction, speed in (("close", SLOW), ("close", FAST), ("open", SLOW), ("open", FAST)):
                g = groups.get(f"{n}|{direction}|{speed}")
                if not g:
                    cells.append(("--", "")); continue
                if g["move_ms_mean"] is None:
                    cells.append(("not reached", f"{g['not_reached']} of {g['n']} moves did not reach the target")); continue
                sd = f" ± {g['move_ms_sd']}" if g["move_ms_sd"] is not None else ""
                tip = f"n = {len(g['move_ms'])}: " + ", ".join(f"{x} ms" for x in g["move_ms"])
                if g["not_reached"]:
                    tip += f"; {g['not_reached']} did not reach the target"
                cells.append((f"{g['move_ms_mean']}{sd} ms", tip))
            mine = [g for g in groups.values() if g["joint"] == n]
            ons = sorted(o for g in mine for o in g["onset_ms"])
            cells.append((f"{ons[len(ons) // 2]} ms" if ons else "--", f"{len(ons)} moves"))
            oth = [g["others_max"] for g in mine if g["others_max"] is not None]
            cells.append((str(max(oth)) if oth else "--", "largest change of any other finger, counts"))
            for c, (v, tip) in enumerate(cells):
                it = self.table.item(r, c); it.setText(v); it.setToolTip(tip)
        n_all = len(self.result.get("moves", []))
        self.status.setText(f"{n_new} new moves, {n_all} in the table (Clear results starts over)." + (f" Saved {saved}" if saved else ""))
        self._draw()

    def _draw(self, *_):
        if self.plot is None:
            return
        self.plot.clear()
        try:
            self.plot.plotItem.legend.clear()
        except Exception:
            pass
        if not self.result:
            return
        name = self.plot_finger.currentText()
        colors = {SLOW: (0, 98, 204), FAST: (255, 140, 0)}
        seen = set()
        for mv in self.result.get("moves", []):
            if mv["joint"] != name or mv["direction"] != "close" or not mv["trace"]:
                continue
            x = [p[0] for p in mv["trace"]]; y = [p[1] for p in mv["trace"]]
            col = colors.get(mv["speed"], (120, 120, 120))
            label = f"speed {mv['speed']}" if mv["speed"] not in seen else None
            seen.add(mv["speed"])
            self.plot.plot(x, y, pen=pg.mkPen(col, width=2), symbol="o", symbolSize=4, symbolBrush=col, name=label)
        self.plot.addLine(x=0, pen=pg.mkPen((150, 150, 150), style=Qt.DashLine))
        self.plot.setTitle(f"{name}: close moves (command at t = 0)")
