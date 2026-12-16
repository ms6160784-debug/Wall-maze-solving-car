"""ui.py - OpenCV windows: trackbars, colour picking, calibration clicks and the overlay drawing."""
import math

import cv2
import numpy as np

import config

CTRL = "Controls"
MAP_WIN = "Map (top-down)"
_last_warped = {"img": None}                # last clean top-down frame, used for colour picking


# ---------------- trackbars ----------------
def make_controls():
    cv2.namedWindow(CTRL, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(CTRL, 480, 380)
    nothing = lambda _v: None
    for name, init, maximum in [
        ("H low", 90, 179), ("H high", 130, 179),
        ("S low", 80, 255), ("S high", 255, 255),
        ("V low", 50, 255), ("V high", 255, 255),
        ("Cleanup size", 5, 15),
        ("Min area cm2", 4, 100),
        ("Pick floor", 0, 1),
    ]:
        cv2.createTrackbar(name, CTRL, init, maximum, nothing)


def read_controls():
    g = lambda n: cv2.getTrackbarPos(n, CTRL)
    k = max(1, g("Cleanup size"))
    if k % 2 == 0:
        k += 1                                   # kernel size must be odd
    return {
        "h_lo": g("H low"), "h_hi": g("H high"),
        "s_lo": g("S low"), "s_hi": g("S high"),
        "v_lo": g("V low"), "v_hi": g("V high"),
        "kernel": k,
        "min_area": g("Min area cm2") * config.PX_PER_CM * config.PX_PER_CM,
        "floor_mode": g("Pick floor") == 1,
    }


def _on_map_click(event, x, y, _flags, _param):
    """Click on the map to set the HSV range from the clicked colour."""
    if event != cv2.EVENT_LBUTTONDOWN:
        return
    img = _last_warped["img"]
    if img is None:
        return
    y0, y1 = max(0, y - 2), min(img.shape[0], y + 3)
    x0, x1 = max(0, x - 2), min(img.shape[1], x + 3)
    patch = cv2.cvtColor(img[y0:y1, x0:x1], cv2.COLOR_BGR2HSV).reshape(-1, 3)
    h, s, v = [int(np.median(patch[:, i])) for i in range(3)]
    vals = {
        "H low": (h - 10) % 180, "H high": (h + 10) % 180,   # low > high means the hue wraps (reds)
        "S low": max(0, s - 70), "S high": min(255, s + 70),
        "V low": max(0, v - 70), "V high": min(255, v + 70),
    }
    for name, val in vals.items():
        cv2.setTrackbarPos(name, CTRL, val)
    print(f"Picked HSV = ({h}, {s}, {v})")


def make_windows():
    cv2.namedWindow(MAP_WIN, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(MAP_WIN, min(config.MAP_W, 1100), min(config.MAP_H, 800))
    cv2.setMouseCallback(MAP_WIN, _on_map_click)


def calibrate_window(frame):
    """Click the 4 OUTER corners of the maze (middle of the corner wall): TL, TR, BR, BL. Esc = cancel."""
    win = "Calibrate: click the 4 OUTER maze corners TL, TR, BR, BL (Esc = cancel)"
    pts = []

    def on_mouse(event, x, y, _flags, _param):
        if event == cv2.EVENT_LBUTTONDOWN and len(pts) < 4:
            pts.append((x, y))

    cv2.namedWindow(win)
    cv2.setMouseCallback(win, on_mouse)
    while len(pts) < 4:
        view = frame.copy()
        for i, p in enumerate(pts):
            cv2.circle(view, p, 5, (0, 0, 255), -1)
            cv2.putText(view, str(i + 1), (p[0] + 8, p[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
        cv2.imshow(win, view)
        if cv2.waitKey(30) & 0xFF == 27:
            cv2.destroyWindow(win)
            return None
    cv2.destroyWindow(win)
    return pts


# ---------------- drawing ----------------
def _px(pt_cm):
    return int(pt_cm[0] * config.PX_PER_CM), int(pt_cm[1] * config.PX_PER_CM)


def show(frame, res, maze, route, fol, tel, scan_msg, ac_text, uncalibrated, dry_run):
    _last_warped["img"] = res.warped
    k, cp, mp = config.PX_PER_CM, config.CELL_PX, config.MARGIN_PX
    out = res.warped.copy()
    cv2.drawContours(out, res.contours, -1, (0, 255, 255), 1)                # what the colour mask sees

    cv2.rectangle(out, (mp, mp), (mp + config.MAZE_W_PX, mp + config.MAZE_H_PX), (255, 255, 255), 1)
    for c in range(1, config.MAZE_COLS):                                      # grid: check the calibration
        cv2.line(out, (mp + c * cp, mp), (mp + c * cp, mp + config.MAZE_H_PX), (110, 110, 110), 1)
    for r in range(1, config.MAZE_ROWS):
        cv2.line(out, (mp, mp + r * cp), (mp + config.MAZE_W_PX, mp + r * cp), (110, 110, 110), 1)

    if maze is not None:
        for r in range(maze.rows + 1):                                        # scanned walls = red
            for c in range(maze.cols):
                if maze.h[r, c]:
                    cv2.line(out, (mp + c * cp, mp + r * cp), (mp + (c + 1) * cp, mp + r * cp), (0, 0, 255), 3)
        for r in range(maze.rows):
            for c in range(maze.cols + 1):
                if maze.v[r, c]:
                    cv2.line(out, (mp + c * cp, mp + r * cp), (mp + c * cp, mp + (r + 1) * cp), (0, 0, 255), 3)
    if route:
        pts = np.array([_px(p) for p in route], np.int32)
        cv2.polylines(out, [pts], False, (0, 255, 0), 3)
        for p in pts:
            cv2.circle(out, tuple(int(v) for v in p), 6, (0, 255, 0), -1)

    cam = frame.copy()
    if res.car is not None:
        cv2.polylines(cam, [res.car["raw"].astype(np.int32)], True, (0, 255, 0), 2)
        c = res.car["centre"]
        tip = c + res.car["fwd"] * 40
        cv2.circle(out, (int(c[0]), int(c[1])), 6, (255, 0, 0), -1)
        cv2.arrowedLine(out, (int(c[0]), int(c[1])), (int(tip[0]), int(tip[1])), (255, 0, 0), 3)
    else:
        cv2.putText(out, "NO CAR MARKER", (10, 120), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)

    fmt = lambda v: "--" if v is None else f"{v:.0f}"
    if tel is None:
        esp = "ESP32: no telemetry" + (" (dry run)" if dry_run else "")
    else:
        esp = f"ESP32: front {fmt(tel.front_cm)} cm  finish {int(tel.finish)}"
    lines = [(f"{fol.state}: {fol.status}", (0, 255, 255)),
             (f"cmd {fol.cmd.encode().decode()}", (0, 255, 255)),
             (esp, (255, 255, 255))]
    if ac_text:
        lines.append((ac_text, (0, 255, 0) if ac_text.startswith("AUTO-CAL: ok") else (0, 165, 255)))
    if scan_msg:
        lines.append((scan_msg, (0, 200, 255)))
    if uncalibrated:
        lines.append(("UNCALIBRATED - press c and click the 4 outer maze corners", (0, 165, 255)))
    for i, (text, colour) in enumerate(lines):
        cv2.putText(out, text, (10, 25 + 26 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 0), 4)
        cv2.putText(out, text, (10, 25 + 26 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.65, colour, 2)
    cv2.putText(out, "c calibrate  m scan maze  l load map  SPACE go/stop  r reset  q quit  | click map = pick wall colour",
                (10, config.MAP_H - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)

    cv2.imshow("Camera", cam)
    cv2.imshow(MAP_WIN, out)
    cv2.imshow("Wall mask", res.wall_mask)
