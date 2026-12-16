"""datalog.py - one CSV file per run in the logs/ folder, so you can see what the car did and why."""
import csv
import math
import os
import time


class RunLog:
    COLUMNS = ["t_s", "state", "x_cm", "y_cm", "heading_deg", "segment", "along_cm", "cross_cm",
               "head_err_deg", "left_pwm", "right_pwm", "front_cm", "status"]

    def __init__(self):
        os.makedirs("logs", exist_ok=True)
        self.path = os.path.join("logs", time.strftime("run_%Y%m%d_%H%M%S.csv"))
        self._f = open(self.path, "w", newline="")
        self._w = csv.writer(self._f)
        self._w.writerow(self.COLUMNS)
        self._t0 = time.monotonic()

    def row(self, fol, pose, tel):
        d = fol.debug
        left, right = fol.cmd.wheels()
        self._w.writerow([
            round(time.monotonic() - self._t0, 3), fol.state,
            "" if pose is None else round(pose[0], 1), "" if pose is None else round(pose[1], 1),
            "" if pose is None else round(math.degrees(pose[2]), 1),
            d.get("seg", ""), d.get("t", ""), d.get("cross", ""), d.get("head_err", ""),
            left, right, "" if tel is None or tel.front_cm is None else tel.front_cm, fol.status])

    def close(self):
        self._f.close()
