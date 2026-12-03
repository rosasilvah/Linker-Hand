# -*- coding: utf-8 -*-
"""
Hand landmark detection backends (unified interface), used by hand_tracker.HandTracker.

Each backend implements detect(frame_bgr) -> List[HandDet], with the 21 points in MediaPipe order:
  0 wrist, 1-4 thumb (CMC,MCP,IP,TIP), 5-8 index, 9-12 middle, 13-16 ring, 17-20 pinky
(RTMPose hand5 / COCO-WholeBody hand / Ultralytics hand-keypoints all use this order)

Available backends:
  mediapipe : MediaPipe HandLandmarker (2D + 3D world coordinates + handedness label)
  rtmpose   : rtmlib Hand = RTMDet-nano detector + RTMPose-m 21 points (2D, lower noise, CPU ~60ms/frame; device='cuda' requires onnxruntime-gpu)
  yolo      : Ultralytics YOLO-pose hand 21-point weights (bring your own .pt, e.g. yolo11n-pose trained on the hand-keypoints dataset)
"""
import os
import time
from dataclasses import dataclass
from typing import List, Optional

import numpy as np


@dataclass
class HandDet:
    kp2d: np.ndarray                 # (21,2) pixel coordinates
    kp3d: Optional[np.ndarray]       # (21,3) meters, MediaPipe only; otherwise None
    handedness: Optional[str]        # "Left"/"Right"/None
    score: float = 1.0


class BaseBackend:
    name = "base"
    has_3d = False

    def detect(self, frame_bgr: np.ndarray) -> List[HandDet]:
        raise NotImplementedError

    def close(self):
        pass


# ---------------------------------------------------------------------------
class MediaPipeBackend(BaseBackend):
    name = "mediapipe"
    has_3d = True

    def __init__(self, model_path: str, num_hands: int = 1):
        import mediapipe as mp
        from mediapipe.tasks import python as mp_python
        from mediapipe.tasks.python import vision as mp_vision
        self.mp = mp
        base = mp_python.BaseOptions(model_asset_path=model_path)
        opts = mp_vision.HandLandmarkerOptions(
            base_options=base, running_mode=mp_vision.RunningMode.VIDEO, num_hands=num_hands,
            min_hand_detection_confidence=0.6, min_hand_presence_confidence=0.6, min_tracking_confidence=0.7)
        self.detector = mp_vision.HandLandmarker.create_from_options(opts)
        self._t0 = time.time(); self._last_ts = -1

    def detect(self, frame_bgr):
        import cv2
        h, w = frame_bgr.shape[:2]
        rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
        img = self.mp.Image(image_format=self.mp.ImageFormat.SRGB, data=rgb)
        ts = int((time.time() - self._t0) * 1000)
        if ts <= self._last_ts:
            ts = self._last_ts + 1
        self._last_ts = ts
        res = self.detector.detect_for_video(img, ts)
        out = []
        for i, lms in enumerate(res.hand_landmarks):
            kp2 = np.array([[l.x * w, l.y * h] for l in lms], dtype=float)
            kp3 = np.array([[l.x, l.y, l.z] for l in res.hand_world_landmarks[i]], dtype=float) if res.hand_world_landmarks else None
            hd = res.handedness[i][0] if res.handedness and res.handedness[i] else None
            out.append(HandDet(kp2, kp3, hd.category_name if hd else None, float(hd.score) if hd else 1.0))
        return out

    def close(self):
        try:
            self.detector.close()
        except Exception:
            pass


# ---------------------------------------------------------------------------
class RTMPoseBackend(BaseBackend):
    name = "rtmpose"
    has_3d = False

    def __init__(self, device: str = "cpu", min_score: float = 0.3):
        from rtmlib import Hand
        backend = "onnxruntime"
        self.model = Hand(mode="lightweight", backend=backend, device=device)
        self.min_score = min_score

    def detect(self, frame_bgr):
        kps, scores = self.model(frame_bgr)
        out = []
        for kp, sc in zip(np.asarray(kps), np.asarray(scores)):
            s = float(np.mean(sc))
            if kp.shape[0] >= 21 and s >= self.min_score:
                out.append(HandDet(np.asarray(kp[:21], dtype=float), None, None, s))
        out.sort(key=lambda d: -d.score)
        return out


# ---------------------------------------------------------------------------
class YOLOBackend(BaseBackend):
    name = "yolo"
    has_3d = False

    def __init__(self, weights: str, device: str = "cpu", conf: float = 0.4):
        if not weights or not os.path.exists(weights):
            raise FileNotFoundError(
                f"YOLO hand keypoint weights not found: {weights!r}. Ultralytics has no official pretrained 21-point hand model; "
                "provide your own (e.g. yolo pose train data=hand-keypoints.yaml model=yolo11n-pose.pt epochs=50), "
                "then set the .pt path in yolo_weights in hand_config.yaml.")
        from ultralytics import YOLO
        self.model = YOLO(weights)
        self.device = device
        self.conf = conf

    def detect(self, frame_bgr):
        res = self.model.predict(frame_bgr, conf=self.conf, device=self.device, verbose=False)[0]
        out = []
        if res.keypoints is None or res.keypoints.xy is None:
            return out
        xy = res.keypoints.xy.cpu().numpy()
        confs = res.keypoints.conf.cpu().numpy() if res.keypoints.conf is not None else None
        bconf = res.boxes.conf.cpu().numpy() if res.boxes is not None and res.boxes.conf is not None else None
        for i, kp in enumerate(xy):
            if kp.shape[0] < 21:
                raise RuntimeError(f"This YOLO model outputs {kp.shape[0]} keypoints; it is not a 21-point hand model")
            s = float(np.mean(confs[i])) if confs is not None else (float(bconf[i]) if bconf is not None else 1.0)
            out.append(HandDet(np.asarray(kp[:21], dtype=float), None, None, s))
        out.sort(key=lambda d: -d.score)
        return out


BACKENDS = {"mediapipe": MediaPipeBackend, "rtmpose": RTMPoseBackend, "yolo": YOLOBackend}


def make_backend(name: str, model_dir: str, cfg: dict) -> BaseBackend:
    name = (name or "mediapipe").lower()
    if name == "mediapipe":
        return MediaPipeBackend(os.path.join(model_dir, "hand_landmarker.task"), num_hands=int(cfg.get("num_hands", 1)))
    if name == "rtmpose":
        return RTMPoseBackend(device=str(cfg.get("device", "cpu")))
    if name == "yolo":
        return YOLOBackend(str(cfg.get("yolo_weights", "")), device=str(cfg.get("device", "cpu")))
    raise ValueError(f"Unknown backend {name}, options: {list(BACKENDS)}")
