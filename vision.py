"""vision.py - everything OpenCV: camera, calibration, ArUco car pose, colour wall mask.

No windows (that is ui.py), no maze logic (maze_map.py), no driving (follower.py).
Main entry point:  analyse(frame, H, p)  ->  VisionResult
"""
import math
import os
import threading
import time
from dataclasses import dataclass
from typing import Optional, Tuple

import cv2
import numpy as np

import config

try:
    aruco = cv2.aruco
except AttributeError:
    print("cv2.aruco is missing. Run: pip uninstall opencv-python")
    print("then: pip install opencv-contrib-python")
    raise SystemExit

dictionary = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
if hasattr(aruco, "ArucoDetector"):
    _detector = aruco.ArucoDetector(dictionary, aruco.DetectorParameters())

    def detect_markers(gray):
        return _detector.detectMarkers(gray)
else:
    _params = aruco.DetectorParameters_create()

    def detect_markers(gray):
        return aruco.detectMarkers(gray, dictionary, parameters=_params)


# ---------------- video source (newest frame only) ----------------
class FrameGrabber:
    """Reads the stream in a background thread and keeps only the newest frame."""

    def __init__(self, source):
        self.cap = cv2.VideoCapture(source)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.ok = self.cap.isOpened()
        self.failed = False
        self._frame = None
        self._id = 0
        self._lock = threading.Lock()
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        if self.ok:
            self._thread.start()

    def _loop(self):
        misses = 0
        while self._running:
            ok, frame = self.cap.read()
            if not ok:
                misses += 1
                if misses > 100:
                    self.failed = True
                    return
                time.sleep(0.02)
                continue
            misses = 0
            with self._lock:
                self._frame = frame
                self._id += 1

    def read(self):
        with self._lock:
            if self._frame is None:
                return self._id, None
            return self._id, self._frame.copy()

    def stop(self):
        self._running = False
        if self.ok:
            self._thread.join(timeout=1)
        self.cap.release()


# ---------------- top-down perspective (the whole maze + a margin) ----------------
def default_homography(frame):
    """Uncalibrated fallback: just resize the frame to the map size (preview only)."""
    h, w = frame.shape[:2]
    return np.array([[config.MAP_W / w, 0, 0], [0, config.MAP_H / h, 0], [0, 0, 1]], dtype=np.float64)


def _calib_signature():
    return np.array([config.MAZE_COLS, config.MAZE_ROWS, config.CELL_PX, config.MARGIN_PX])


def load_calibration():
    if os.path.exists(config.CALIB_FILE):
        d = np.load(config.CALIB_FILE)
        if "sig" in d and np.array_equal(d["sig"], _calib_signature()):
            return d["H"]
        print("calib.npz was made with different maze settings. Press c to recalibrate.")
    return None


def compute_homography(points):
    """points: the 4 OUTER corners of the maze (middle of the corner wall), order TL, TR, BR, BL."""
    src = np.float32(points)
    m = config.MARGIN_PX
    dst = np.float32([[m, m], [m + config.MAZE_W_PX, m],
                      [m + config.MAZE_W_PX, m + config.MAZE_H_PX], [m, m + config.MAZE_H_PX]])
    return cv2.getPerspectiveTransform(src, dst)


def save_calibration(H):
    np.savez(config.CALIB_FILE, H=H, sig=_calib_signature())
    print("Calibration saved to", config.CALIB_FILE)


def clear_calibration():
    if os.path.exists(config.CALIB_FILE):
        os.remove(config.CALIB_FILE)
    print("Calibration reset.")


# ---------------- car pose from the ArUco marker ----------------
def find_car(gray, H):
    """Pose of the car in MAP coordinates: centre (px), forward unit vector, heading (rad, image
    axes: 0 = right, +90 deg = down), plus the raw marker corners. None if the marker is not seen.
    Stick the marker so its TOP edge faces the front of the car."""
    corners, ids, _ = detect_markers(gray)
    if ids is None:
        return None
    for c, marker_id in zip(corners, ids.flatten()):
        if marker_id != config.CAR_MARKER_ID:
            continue
        raw = c.reshape(4, 2)
        m = cv2.perspectiveTransform(raw.reshape(-1, 1, 2).astype(np.float32), H).reshape(4, 2)
        centre = m.mean(axis=0)
        fwd = (m[0] + m[1]) / 2 - (m[3] + m[2]) / 2
        norm = np.linalg.norm(fwd)
        if norm < 1e-6:
            return None
        if config.CAM_HEIGHT_CM > config.MARKER_HEIGHT_CM > 0:
            # the marker is above the floor, so it looks slightly further from the point under the camera
            n = np.array(config.nadir_px())
            centre = n + (centre - n) * (1.0 - config.MARKER_HEIGHT_CM / config.CAM_HEIGHT_CM)
        fwd = fwd / norm
        return {"centre": centre, "fwd": fwd, "heading": math.atan2(fwd[1], fwd[0]), "raw": raw}
    return None


# ---------------- colour-based wall detection ----------------
def color_mask(hsv, p):
    lo = (p["s_lo"], p["v_lo"])
    hi = (p["s_hi"], p["v_hi"])
    if p["h_lo"] <= p["h_hi"]:
        return cv2.inRange(hsv, np.array([p["h_lo"], *lo], np.uint8),
                           np.array([p["h_hi"], *hi], np.uint8))
    m1 = cv2.inRange(hsv, np.array([p["h_lo"], *lo], np.uint8), np.array([179, *hi], np.uint8))
    m2 = cv2.inRange(hsv, np.array([0, *lo], np.uint8), np.array([p["h_hi"], *hi], np.uint8))
    return cv2.bitwise_or(m1, m2)


def build_wall_map(warped, car, p):
    """Returns (wall_mask, valid_mask, contours). valid_mask is 0 where we cannot tell (under the car)."""
    blurred = cv2.GaussianBlur(warped, (5, 5), 0)
    hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
    mask = color_mask(hsv, p)
    if p["floor_mode"]:                           # you picked the floor colour: walls = everything else
        mask = cv2.bitwise_not(mask)

    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (p["kernel"], p["kernel"]))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)     # removes small specks
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)    # fills small holes in walls

    valid = np.full(mask.shape, 255, np.uint8)
    if car is not None:                           # do not count the car as a wall
        cx, cy = int(car["centre"][0]), int(car["centre"][1])
        radius = int(config.CAR_MASK_CM * config.PX_PER_CM)
        cv2.circle(mask, (cx, cy), radius, 0, -1)
        cv2.circle(valid, (cx, cy), radius, 0, -1)

    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    keep = np.zeros(n, bool)
    keep[1:] = stats[1:, cv2.CC_STAT_AREA] >= p["min_area"]
    wall_mask = keep[labels].astype(np.uint8) * 255

    contours = cv2.findContours(wall_mask, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)[-2]
    return wall_mask, valid, contours


# ---------------- one call per frame ----------------
@dataclass
class VisionResult:
    car: Optional[dict]
    warped: np.ndarray
    wall_mask: np.ndarray
    valid: np.ndarray
    contours: list
    pose: Optional[Tuple[float, float, float]] = None     # (x_cm, y_cm, heading_rad) in map coordinates


def analyse(frame, H, p):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    car = find_car(gray, H)
    warped = cv2.warpPerspective(frame, H, (config.MAP_W, config.MAP_H))
    wall_mask, valid, contours = build_wall_map(warped, car, p)
    pose = None
    if car is not None:
        c = car["centre"]
        pose = (float(c[0]) / config.PX_PER_CM, float(c[1]) / config.PX_PER_CM, float(car["heading"]))
    return VisionResult(car, warped, wall_mask, valid, contours, pose)


def make_marker():
    if hasattr(aruco, "generateImageMarker"):
        img = aruco.generateImageMarker(dictionary, config.CAR_MARKER_ID, 600)
    else:
        img = aruco.drawMarker(dictionary, config.CAR_MARKER_ID, 600)
    img = cv2.copyMakeBorder(img, 60, 60, 60, 60, cv2.BORDER_CONSTANT, value=255)  # white border is required
    name = f"marker_{config.CAR_MARKER_ID}.png"
    cv2.imwrite(name, img)
    print("Saved", name, "- print it about 8-10 cm wide, white border included.")
