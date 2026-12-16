"""autocal.py - keeps the top-down view aligned with the maze while the camera is hand-held.

After the maze has been scanned, the wall picture of that moment is the REFERENCE. Every fraction of a
second the current wall picture is compared with it (OpenCV ECC alignment, perspective model, coarse to
fine) and the calibration matrix H is corrected by the measured shift. The map stays attached to the
maze, not to the camera, so shaking, drift and tilting no longer move the car relative to the walls.

It only needs the walls to be visible: no extra markers. A result that is low quality or implausibly
large is rejected instead of trusted (main.py stops the car if that goes on for too long).
"""
import time

import cv2
import numpy as np

import config


class AutoCal:
    def __init__(self):
        self.refs = {}                        # picture size -> small blurred reference
        self.last_cc = None
        self.last_shift_cm = None
        self.last_ms = 0.0

    @property
    def ready(self):
        return bool(self.refs)

    @staticmethod
    def _small(mask, s):
        small = cv2.resize(mask, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
        return cv2.GaussianBlur(small.astype(np.float32) / 255.0, (0, 0), 1.5)

    def set_reference(self, wall_mask):
        self.refs = {s: self._small(wall_mask, s) for s in config.AUTOCAL_LEVELS}

    def load(self, filename):
        img = cv2.imread(filename, cv2.IMREAD_GRAYSCALE)
        if img is None or img.shape != (config.MAP_H, config.MAP_W):
            return False
        self.set_reference(img)
        return True

    def update(self, H, wall_mask, valid):
        """H: the calibration used to make wall_mask. Returns the corrected H, or None if rejected."""
        if not self.refs:
            return None
        t0 = time.perf_counter()
        W_full = np.eye(3)
        cc = 0.0
        try:
            for s in config.AUTOCAL_LEVELS:                       # coarse first, then finer
                S = np.diag([s, s, 1.0])
                cur = self._small(wall_mask, s)
                ok = (cv2.resize(valid, None, fx=s, fy=s, interpolation=cv2.INTER_NEAREST) > 0).astype(np.uint8)
                W = (S @ W_full @ np.linalg.inv(S)).astype(np.float32)
                cc, W = cv2.findTransformECC(self.refs[s], cur, W, cv2.MOTION_HOMOGRAPHY,
                                             (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 40, 1e-5), ok, 5)
                W_full = np.linalg.inv(S) @ W.astype(np.float64) @ S
        except cv2.error:
            self.last_cc, self.last_ms = None, (time.perf_counter() - t0) * 1000
            return None
        self.last_ms = (time.perf_counter() - t0) * 1000
        self.last_cc = float(cc)
        # how far does the correction move the maze corners? (cm)
        m, w, h = config.MARGIN_PX, config.MAZE_W_PX, config.MAZE_H_PX
        pts = np.float64([[m, m, 1], [m + w, m, 1], [m + w, m + h, 1], [m, m + h, 1]]).T
        moved = W_full @ pts
        moved = moved[:2] / moved[2]
        self.last_shift_cm = float(np.abs(moved - pts[:2]).max() / config.PX_PER_CM)
        if cc < config.AUTOCAL_MIN_CC or self.last_shift_cm > config.AUTOCAL_MAX_SHIFT_CM:
            return None
        H_new = np.linalg.inv(W_full) @ H
        return H_new / H_new[2, 2]
