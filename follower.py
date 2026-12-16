"""follower.py - drives the car along the planned route by watching its ArUco marker.

Pure Python (no OpenCV, no sockets). Each camera frame main.py calls
    PathFollower.update(pose, telemetry, now)  ->  Command   (DRIVE,left,right  or  STOP)

The route is a list of corner points (cm, map coordinates). The car
  - drives each straight segment with "pure pursuit": it steers toward a point a little ahead on the
    segment centre-line, so it stays in the middle of the corridor,
  - slows down and stops at each corner centre, then turns in place until it faces the next segment
    (stop-and-turn copes well with the 0.1 s camera delay),
  - stops by itself if the marker is lost, the ESP32 goes silent, the car leaves the corridor,
    stops making progress, or a turn takes too long.
Heading convention: image axes, 0 = right, +90 deg = down; a positive error means "target is to my right".
"""
import math
from typing import List, Optional, Tuple

import config
from protocol import Command

IDLE, ALIGN, DRIVE, DONE, FAULT = "IDLE", "ALIGN", "DRIVE", "DONE", "FAULT"


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class PathFollower:
    def __init__(self):
        self.state = IDLE
        self.status = "IDLE - scan the maze (m), then press SPACE"
        self.cmd = Command(0, "STOP")
        self.waypoints: List[Tuple[float, float]] = []
        self.seg = 0
        self.debug = {}
        self._seq = 0
        self._finish_count = 0
        self._last_tel_t = None
        self._align_t0 = 0.0
        self._prog = (0.0, None)           # (time, progress) reference for stuck detection

    # ---------------- control from the keyboard ----------------
    def load(self, waypoints):
        self.waypoints = list(waypoints)
        self.state = IDLE
        self.seg = 0
        self.status = f"ROUTE READY: {max(0, len(self.waypoints) - 1)} straight segments - press SPACE"

    def start(self, now):
        if len(self.waypoints) < 2:
            self.status = "NO ROUTE - scan the maze first (m)"
            return False
        self.seg = 0
        self.state = ALIGN
        self._align_t0 = now
        self._finish_count = 0
        self._last_tel_t = None
        self._prog = (now, None)
        self.status = "STARTING"
        return True

    def stop(self):
        self.state = IDLE
        self._issue("STOP")
        self.status = "STOPPED - press SPACE to start"

    def hold_stop(self, reason):
        """Stop the car for a while without giving up the run (e.g. camera frame late)."""
        if self.state in (ALIGN, DRIVE):
            self._issue("STOP")
            self._prog = (self._prog[0], None)
            self.status = f"PAUSED: {reason}"

    # ---------------- the main entry point ----------------
    def update(self, pose, tel, now):
        """pose: (x_cm, y_cm, heading_rad) or None.  tel: fresh Telemetry or None."""
        if self.state in (IDLE, DONE, FAULT):
            self._issue("STOP")
            return self.cmd
        if tel is None:
            self.hold_stop("no telemetry from the ESP32")
            return self.cmd
        if tel.t != self._last_tel_t:                       # count finish-tile packets, not frames
            self._last_tel_t = tel.t
            self._finish_count = self._finish_count + 1 if tel.finish else 0
            if self._finish_count >= config.FINISH_CONFIRM:
                self._done("finish tile detected")
                return self.cmd
        if pose is None:
            self.hold_stop("car marker not visible")
            return self.cmd

        x, y, th = pose
        ax, ay = self.waypoints[self.seg]
        bx, by = self.waypoints[self.seg + 1]
        length = math.hypot(bx - ax, by - ay)
        ux, uy = (bx - ax) / length, (by - ay) / length
        th_seg = math.atan2(uy, ux)
        rx, ry = x - ax, y - ay
        t = rx * ux + ry * uy                               # progress along the segment
        cross = ux * ry - uy * rx                           # sideways offset from the centre-line
        remaining = length - t
        last = self.seg == len(self.waypoints) - 2
        self.debug = {"seg": self.seg, "t": round(t, 1), "cross": round(cross, 1),
                      "head_err": round(math.degrees(wrap(th_seg - th)), 1)}

        if abs(cross) > config.OFFPATH_CM:
            self._fault(f"car is {abs(cross):.0f} cm off the route centre-line")
            return self.cmd

        if self.state == ALIGN:
            err = math.degrees(wrap(th_seg - th))
            if abs(err) <= config.ALIGN_EXIT_DEG:
                self.state = DRIVE
                self._prog = (now, None)
            else:
                if now - self._align_t0 > config.ALIGN_TIMEOUT_S:
                    self._fault("turn did not finish in time")
                    return self.cmd
                pwm = clamp(config.KP_TURN * abs(err), config.TURN_PWM_MIN, config.TURN_PWM_MAX)
                s = 1 if err > 0 else -1
                self._drive(s * pwm, -s * pwm)
                self.status = f"TURNING to segment {self.seg + 1} ({err:+.0f} deg left to turn)"
                return self.cmd

        # ---- DRIVE
        if abs(math.degrees(wrap(th_seg - th))) > config.ALIGN_ENTER_DEG:
            self.state = ALIGN
            self._align_t0 = now
            return self.update(pose, tel, now)
        reach = config.END_REACH_CM if last else config.CORNER_STOP_CM
        if remaining <= reach:
            if last:
                self._done("reached the exit")
                return self.cmd
            self.seg += 1
            self.state = ALIGN
            self._align_t0 = now
            return self.update(pose, tel, now)

        metric = self.seg * 1000.0 + t                      # stuck detection
        if self._prog[1] is None:
            self._prog = (now, metric)
        elif metric - self._prog[1] >= 1.0:
            self._prog = (now, metric)
        elif now - self._prog[0] > config.STUCK_S:
            self._fault("the car is not making progress")
            return self.cmd

        look = min(max(t, 0.0) + config.LOOKAHEAD_CM, length)
        tx, ty = ax + ux * look, ay + uy * look
        if math.hypot(tx - x, ty - y) < 4.0:
            err = math.degrees(wrap(th_seg - th))
        else:
            err = math.degrees(wrap(math.atan2(ty - y, tx - x) - th))
        slow = clamp((remaining - reach) / config.SLOW_ZONE_CM, 0.0, 1.0)
        base = config.MIN_PWM + (config.BASE_PWM - config.MIN_PWM) * slow
        base *= max(0.5, 1.0 - abs(err) / 60.0)
        steer = clamp(config.KP_STEER * err, -config.STEER_MAX, config.STEER_MAX)
        self._drive(clamp(base + steer, 0, 255), clamp(base - steer, 0, 255))
        self.status = f"DRIVING segment {self.seg + 1}/{len(self.waypoints) - 1}, {remaining:.0f} cm to the corner"
        return self.cmd

    # ---------------- helpers ----------------
    def _issue(self, verb, arg=None):
        if self.cmd.verb == verb and self.cmd.arg == arg:
            return
        self._seq += 1
        self.cmd = Command(self._seq, verb, arg)

    def _drive(self, left, right):
        self._issue("DRIVE", f"{int(round(left))},{int(round(right))}")

    def _done(self, why):
        self.state = DONE
        self._issue("STOP")
        self.status = f"DONE - {why}"

    def _fault(self, why):
        self.state = FAULT
        self._issue("STOP")
        self.status = f"FAULT: {why}"
