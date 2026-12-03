# -*- coding: utf-8 -*-
"""
LinkerHand 3D view: parses the official URDF + STL, runs forward kinematics on the reported 0-255 joint values and renders in real time.

Dependencies: pyqtgraph.opengl (requires PyOpenGL), numpy.
URDF source: linker-bot/linkerhand-urdf (by default in the sibling directory of the SDK, linkerhand-urdf/<model>/<left|right>/).
"""
import math
import os
import struct
import xml.etree.ElementTree as ET
from typing import Dict, List, Optional, Tuple

import numpy as np
from PyQt5.QtCore import Qt
from PyQt5.QtGui import QMatrix4x4
from PyQt5.QtWidgets import QWidget, QVBoxLayout, QHBoxLayout, QLabel, QCheckBox, QPushButton

try:
    import pyqtgraph as pg
    import pyqtgraph.opengl as gl
    HAS_GL = True
except Exception:  # pragma: no cover
    HAS_GL = False

# SDK joint order -> URDF active joint names (without the lh_/rh_ prefix)
JOINT_MAP = {
    "L6": ["thumb_cmc_pitch", "thumb_cmc_roll", "index_mcp_pitch", "middle_mcp_pitch", "ring_mcp_pitch", "pinky_mcp_pitch"],
    "O6": ["thumb_cmc_pitch", "thumb_cmc_roll", "index_mcp_pitch", "middle_mcp_pitch", "ring_mcp_pitch", "pinky_mcp_pitch"],
}

LINK_COLORS = {
    "base": (0.82, 0.84, 0.88, 1.0),
    "thumb": (0.36, 0.55, 0.93, 1.0),
    "index": (0.40, 0.72, 0.60, 1.0),
    "middle": (0.95, 0.70, 0.35, 1.0),
    "ring": (0.85, 0.45, 0.55, 1.0),
    "pinky": (0.60, 0.50, 0.85, 1.0),
}


# ----------------------------------------------------------------------------
# Math helpers
# ----------------------------------------------------------------------------
def rpy_to_mat(r: float, p: float, y: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def axis_angle_mat(axis, theta: float) -> np.ndarray:
    a = np.asarray(axis, dtype=float)
    n = np.linalg.norm(a)
    if n == 0:
        return np.eye(3)
    a = a / n
    x, y, z = a
    c, s, C = math.cos(theta), math.sin(theta), 1 - math.cos(theta)
    return np.array([
        [c + x * x * C, x * y * C - z * s, x * z * C + y * s],
        [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
        [z * x * C - y * s, z * y * C + x * s, c + z * z * C],
    ])


def make_T(R: np.ndarray, t) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


# ----------------------------------------------------------------------------
# STL loading (binary / ASCII)
# ----------------------------------------------------------------------------
def load_stl(path: str) -> Tuple[np.ndarray, np.ndarray]:
    with open(path, "rb") as f:
        head = f.read(84)
        if len(head) < 84:
            raise ValueError(f"STL file too short: {path}")
        n = struct.unpack("<I", head[80:84])[0]
        expected = 84 + n * 50
        size = os.path.getsize(path)
        if size == expected:
            data = np.frombuffer(f.read(n * 50), dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("attr", "<u2")]))
            verts = data["v"].reshape(-1, 3).astype(np.float32)
            faces = np.arange(len(verts), dtype=np.uint32).reshape(-1, 3)
            return verts, faces
    # ASCII fallback
    verts = []
    with open(path, "r", errors="ignore") as f:
        for line in f:
            s = line.strip().split()
            if len(s) == 4 and s[0] == "vertex":
                verts.append([float(s[1]), float(s[2]), float(s[3])])
    verts = np.asarray(verts, dtype=np.float32)
    faces = np.arange(len(verts), dtype=np.uint32).reshape(-1, 3)
    return verts, faces


# ----------------------------------------------------------------------------
# URDF model + forward kinematics
# ----------------------------------------------------------------------------
class UrdfJoint:
    __slots__ = ("name", "type", "parent", "child", "origin", "axis", "lower", "upper", "mimic")

    def __init__(self, el):
        self.name = el.get("name")
        self.type = el.get("type")
        self.parent = el.find("parent").get("link")
        self.child = el.find("child").get("link")
        o = el.find("origin")
        xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
        rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
        self.origin = make_T(rpy_to_mat(*rpy), xyz)
        a = el.find("axis")
        self.axis = [float(v) for v in (a.get("xyz", "1 0 0") if a is not None else "1 0 0").split()]
        lim = el.find("limit")
        self.lower = float(lim.get("lower", 0)) if lim is not None else 0.0
        self.upper = float(lim.get("upper", 0)) if lim is not None else 0.0
        m = el.find("mimic")
        self.mimic = (m.get("joint"), float(m.get("multiplier", 1)), float(m.get("offset", 0))) if m is not None else None


class UrdfModel:
    def __init__(self, urdf_path: str):
        self.dir = os.path.dirname(os.path.abspath(urdf_path))
        root = ET.parse(urdf_path).getroot()
        self.name = root.get("name", "hand")
        self.prefix = ""
        self.links: Dict[str, dict] = {}
        for l in root.findall("link"):
            name = l.get("name")
            v = l.find("visual")
            mesh = None; origin = np.eye(4)
            if v is not None:
                m = v.find("geometry/mesh")
                if m is not None:
                    fn = m.get("filename", "")
                    fn = fn.replace("package://", "")
                    cand = [os.path.join(self.dir, fn), os.path.join(self.dir, os.path.basename(fn)),
                            os.path.join(self.dir, "meshes", os.path.basename(fn))]
                    mesh = next((c for c in cand if os.path.exists(c)), None)
                    sc = m.get("scale")
                    scale = [float(s) for s in sc.split()] if sc else [1, 1, 1]
                else:
                    scale = [1, 1, 1]
                o = v.find("origin")
                if o is not None:
                    xyz = [float(x) for x in o.get("xyz", "0 0 0").split()]
                    rpy = [float(x) for x in o.get("rpy", "0 0 0").split()]
                    origin = make_T(rpy_to_mat(*rpy), xyz)
            else:
                scale = [1, 1, 1]
            self.links[name] = {"mesh": mesh, "origin": origin, "scale": scale}
        self.joints: Dict[str, UrdfJoint] = {j.get("name"): UrdfJoint(j) for j in root.findall("joint")}
        children = {j.child for j in self.joints.values()}
        roots = [n for n in self.links if n not in children]
        self.root = roots[0] if roots else next(iter(self.links))
        self.children: Dict[str, List[UrdfJoint]] = {}
        for j in self.joints.values():
            self.children.setdefault(j.parent, []).append(j)
        # detect prefix (lh_ / rh_)
        for n in self.joints:
            if "_" in n and n.split("_")[0] in ("lh", "rh"):
                self.prefix = n.split("_")[0] + "_"
                break

    def actuated(self) -> List[str]:
        return [n for n, j in self.joints.items() if j.type in ("revolute", "prismatic") and j.mimic is None]

    def find_joint(self, short: str) -> Optional[str]:
        for cand in (self.prefix + short, short):
            if cand in self.joints:
                return cand
        for n in self.joints:
            if n.endswith(short):
                return n
        return None

    def fk(self, q: Dict[str, float]) -> Dict[str, np.ndarray]:
        """q: joint name -> radians. Returns link name -> 4x4 world transform."""
        full = dict(q)
        for n, j in self.joints.items():
            if j.mimic is not None:
                src, mult, off = j.mimic
                full[n] = full.get(src, 0.0) * mult + off
        out = {self.root: np.eye(4)}
        stack = [self.root]
        while stack:
            link = stack.pop()
            T = out[link]
            for j in self.children.get(link, []):
                if j.type in ("revolute", "continuous"):
                    Tj = make_T(axis_angle_mat(j.axis, full.get(j.name, 0.0)), [0, 0, 0])
                elif j.type == "prismatic":
                    Tj = make_T(np.eye(3), np.asarray(j.axis) * full.get(j.name, 0.0))
                else:
                    Tj = np.eye(4)
                out[j.child] = T @ j.origin @ Tj
                stack.append(j.child)
        return out


def find_urdf(hand_joint: str, hand_type: str, sdk_root: str) -> Optional[str]:
    """Locate the URDF: env var LINKERHAND_URDF_DIR, or linkerhand-urdf/ next to the SDK directory."""
    side = "left" if hand_type == "left" else "right"
    cands = []
    env = os.environ.get("LINKERHAND_URDF_DIR")
    if env:
        cands.append(os.path.join(env, hand_joint, side))
    cands.append(os.path.join(sdk_root, "..", "linkerhand-urdf", hand_joint, side))
    cands.append(os.path.join(sdk_root, "linkerhand-urdf", hand_joint, side))
    for d in cands:
        d = os.path.abspath(d)
        if os.path.isdir(d):
            for fn in sorted(os.listdir(d)):
                if fn.lower().endswith(".urdf"):
                    return os.path.join(d, fn)
    return None


# ----------------------------------------------------------------------------
# Qt widget
# ----------------------------------------------------------------------------
class Hand3DView(QWidget):
    """Live 3D hand model. set_actual()/set_target() take 0-255 joint values in SDK order."""

    def __init__(self, urdf_path: str, hand_joint: str, parent=None):
        super().__init__(parent)
        self.model = UrdfModel(urdf_path)
        self.hand_joint = hand_joint
        self.joint_names = [self.model.find_joint(s) for s in JOINT_MAP.get(hand_joint, [])]
        self._items_actual: Dict[str, "gl.GLMeshItem"] = {}
        self._items_target: Dict[str, "gl.GLMeshItem"] = {}
        self._mesh_cache: Dict[str, Tuple[np.ndarray, np.ndarray]] = {}
        self._show_target = True
        self._actual = None
        self._target = None

        lay = QVBoxLayout(self); lay.setContentsMargins(0, 0, 0, 0); lay.setSpacing(4)
        if not HAS_GL:
            lbl = QLabel("PyOpenGL / pyqtgraph.opengl not installed; 3D view unavailable.\npip install PyOpenGL pyqtgraph")
            lbl.setAlignment(Qt.AlignCenter); lay.addWidget(lbl); return

        self.view = gl.GLViewWidget()
        self.view.setBackgroundColor(pg.mkColor("#FFFFFF"))
        self.view.opts["distance"] = 0.42
        self.view.opts["elevation"] = 22
        self.view.opts["azimuth"] = -60
        self.view.opts["center"] = pg.Vector(0.0, 0.0, 0.09)
        lay.addWidget(self.view, 1)

        grid = gl.GLGridItem(); grid.setSize(0.3, 0.3); grid.setSpacing(0.02, 0.02)
        grid.setColor((60, 60, 67, 45))
        self.view.addItem(grid)
        axis = gl.GLAxisItem(); axis.setSize(0.05, 0.05, 0.05)
        self.view.addItem(axis)

        self._build_items()

        bar = QHBoxLayout(); bar.setContentsMargins(4, 0, 4, 0)
        self.chk_target = QCheckBox(); self.chk_target.setText("Target overlay (ghost)")
        self.chk_target.setChecked(True)
        self.chk_target.toggled.connect(self._toggle_target)
        self.lbl_info = QLabel(""); self.lbl_info.setStyleSheet("color:#6E6E73; font-size:11px;")
        b_reset = QPushButton(); b_reset.setText("Reset view"); b_reset.setMinimumWidth(0); b_reset.clicked.connect(self.reset_view)
        bar.addWidget(self.chk_target); bar.addStretch(); bar.addWidget(self.lbl_info); bar.addWidget(b_reset)
        lay.addLayout(bar)

        self.set_actual([255] * len(self.joint_names))
        self.set_target([255] * len(self.joint_names))

    # ---- Build ----
    def _color_for(self, link: str):
        for k in ("thumb", "index", "middle", "ring", "pinky"):
            if k in link:
                return LINK_COLORS[k]
        return LINK_COLORS["base"]

    def _build_items(self):
        for name, info in self.model.links.items():
            if not info["mesh"]:
                continue
            try:
                if info["mesh"] not in self._mesh_cache:
                    self._mesh_cache[info["mesh"]] = load_stl(info["mesh"])
                verts, faces = self._mesh_cache[info["mesh"]]
            except Exception as e:
                print(f"[3D] failed to load {info['mesh']}: {e}")
                continue
            sc = np.asarray(info["scale"], dtype=np.float32)
            v = verts * sc
            md = gl.MeshData(vertexes=v, faces=faces)
            col = self._color_for(name)
            it = gl.GLMeshItem(meshdata=md, smooth=False, color=col, shader="shaded", drawEdges=False, glOptions="opaque")
            self.view.addItem(it); self._items_actual[name] = it
            ghost_col = (0.25, 0.35, 0.55, 0.22)
            gt = gl.GLMeshItem(meshdata=md, smooth=False, color=ghost_col, shader="shaded", drawEdges=False, glOptions="translucent")
            self.view.addItem(gt); self._items_target[name] = gt

    # ---- Mapping ----
    def range_to_q(self, values) -> Dict[str, float]:
        """0-255 -> radians: 255 = joint lower limit (open), 0 = joint upper limit (flexed)."""
        q = {}
        for name, val in zip(self.joint_names, values):
            if name is None:
                continue
            j = self.model.joints[name]
            v = max(0.0, min(255.0, float(val)))
            q[name] = j.upper + (j.lower - j.upper) * (v / 255.0)
        return q

    def _apply(self, items: Dict[str, "gl.GLMeshItem"], values):
        if not HAS_GL or values is None:
            return
        T = self.model.fk(self.range_to_q(values))
        for link, it in items.items():
            M = T.get(link, np.eye(4)) @ self.model.links[link]["origin"]
            it.setTransform(QMatrix4x4(*[float(x) for x in M.ravel()]))

    def set_actual(self, values):
        if values is None or len(values) < len(self.joint_names):
            return
        self._actual = list(values[:len(self.joint_names)])
        self._apply(self._items_actual, self._actual)
        if HAS_GL:
            deg = [round(math.degrees(v), 1) for v in self.range_to_q(self._actual).values()]
            self.lbl_info.setText("Angles (°): " + ", ".join(f"{d:.0f}" for d in deg))

    def set_target(self, values):
        if values is None or len(values) < len(self.joint_names):
            return
        self._target = list(values[:len(self.joint_names)])
        if self._show_target:
            self._apply(self._items_target, self._target)

    def _toggle_target(self, on: bool):
        self._show_target = on
        for it in self._items_target.values():
            it.setVisible(on)
        if on and self._target is not None:
            self._apply(self._items_target, self._target)

    def reset_view(self):
        if not HAS_GL:
            return
        self.view.opts["distance"] = 0.42; self.view.opts["elevation"] = 22; self.view.opts["azimuth"] = -60
        self.view.opts["center"] = pg.Vector(0.0, 0.0, 0.09)
        self.view.update()
