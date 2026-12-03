#!/usr/bin/env python3
"""
LinkerHand slider control GUI (tkinter, over the slcan serial port; no sudo / SocketCAN needed).
Usage: python3 linkerhand_gui.py [/dev/ttyACM0]
Note: do not run the official gui_control.py or any other program using /dev/ttyACM0 at the same time.
"""
import sys
import time
import tkinter as tk
from tkinter import ttk

from linkerhand_slcan import LinkerHandSlcan, OPEN

JOINTS = ["Thumb flex", "Thumb abd.", "Index", "Middle", "Ring", "Pinky"]
PRESETS = {
    "Open": OPEN,
    "Fist": [60, 199, 0, 0, 0, 0],
    "OK": [90, 199, 90, 255, 255, 255],
    "Thumbs up": [255, 199, 0, 0, 0, 0],
    "Point": [60, 199, 255, 0, 0, 0],
}
SEND_HZ = 20


class App:
    def __init__(self, root, port):
        self.root = root
        root.title(f"LinkerHand left hand (0x28) — {port}")
        self.hand = LinkerHandSlcan(port)
        self.vars = []
        self.last_send = 0.0
        self.dirty = False

        frm = ttk.Frame(root, padding=10); frm.grid(sticky="nsew")
        for i, name in enumerate(JOINTS):
            ttk.Label(frm, text=name, width=10).grid(row=i, column=0, sticky="w")
            v = tk.IntVar(value=255)
            sc = ttk.Scale(frm, from_=0, to=255, orient="horizontal", length=320,
                           variable=v, command=lambda _e, v=v: self._on_slide(v))
            sc.grid(row=i, column=1, padx=6)
            ttk.Label(frm, textvariable=v, width=4).grid(row=i, column=2)
            self.vars.append(v)

        btns = ttk.Frame(frm); btns.grid(row=len(JOINTS), column=0, columnspan=3, pady=8)
        for name, pose in PRESETS.items():
            ttk.Button(btns, text=name, command=lambda p=pose: self.set_pose(p)).pack(side="left", padx=3)

        self.status = tk.StringVar(value="Reading…")
        ttk.Label(frm, textvariable=self.status, foreground="gray").grid(
            row=len(JOINTS) + 1, column=0, columnspan=3, sticky="w")
        ttk.Label(frm, text="255 = open, 0 = fully flexed; dragging a slider sends in real time (≤20 Hz)",
                  foreground="gray").grid(row=len(JOINTS) + 2, column=0, columnspan=3, sticky="w")

        cur = self.hand.read_positions()
        if cur:
            for v, c in zip(self.vars, cur):
                v.set(c)
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        self._tick()

    def _on_slide(self, var):
        var.set(int(float(var.get())))
        self.dirty = True

    def set_pose(self, pose):
        for v, p in zip(self.vars, pose):
            v.set(p)
        self.dirty = True

    def _tick(self):
        now = time.time()
        if self.dirty and now - self.last_send >= 1.0 / SEND_HZ:
            self.hand.move([v.get() for v in self.vars])
            self.last_send = now; self.dirty = False
        elif not self.dirty and now - self.last_send >= 0.4:
            cur = self.hand.read_positions()
            if cur:
                self.status.set("Current position: " + "  ".join(f"{n}={c}" for n, c in zip(JOINTS, cur)))
            self.last_send = now
        self.root.after(20, self._tick)

    def on_close(self):
        try:
            self.hand.close()
        finally:
            self.root.destroy()


if __name__ == "__main__":
    port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
    root = tk.Tk()
    App(root, port)
    root.mainloop()
