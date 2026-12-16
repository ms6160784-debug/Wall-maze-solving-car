"""main.py - whole-maze version: the camera sees the whole maze, finds the shortest route and drives the car along it.

    camera -> vision.py (walls + car pose) -> maze_map.py (grid, BFS) -> follower.py -> comms.py (UDP) -> ESP32

First time, in this order (click on a video window first):
    1. c      calibrate: click the 4 OUTER corners of the maze (TL, TR, BR, BL)
    2. click a wall in the Map window to pick its colour; the Wall mask window should show walls in white
    3. take the car OUT of the maze, press m: the maze is scanned, the route is drawn in green and saved
    4. put the car at the entrance, facing into the maze, press SPACE: the car drives the route
Later:  l loads the saved maze,  r resets the calibration,  q quits (the car is told to stop).

    python main.py                 real car
    python main.py --dry-run       camera + scan + planning only; commands are printed, nothing is sent
    python main.py --make-marker   creates marker_0.png to print
"""
import argparse
import os
import time

import cv2

import config
import ui
import vision
from autocal import AutoCal
from comms import DryRunLink, EspLink
from datalog import RunLog
from follower import ALIGN, DRIVE, PathFollower
from maze_map import MazeMap, Scanner


def parse_args():
    ap = argparse.ArgumentParser()
    ap.add_argument("--make-marker", action="store_true", help="save the printable ArUco marker and exit")
    ap.add_argument("--dry-run", action="store_true", help="do not use the network")
    ap.add_argument("--esp-ip", default=config.ESP_IP, help="ESP32 address (default from config.py)")
    ap.add_argument("--source", default=None, help="camera URL or index (default from config.py)")
    return ap.parse_args()


def plan(maze, fol):
    path = maze.shortest_path()
    if path is None:
        return None
    route = maze.waypoints_cm(path)
    fol.load(route)
    print(maze.ascii(path))
    print(f"Route: {len(path)} cells, {len(route) - 1} straight segments.")
    return route


def main():
    args = parse_args()
    if args.make_marker:
        vision.make_marker()
        return

    source = args.source if args.source is not None else config.SOURCE
    if isinstance(source, str) and source.isdigit():
        source = int(source)
    grabber = vision.FrameGrabber(source)
    if not grabber.ok:
        print("CAMERA: could not open the stream. Check the IP, Wi-Fi and the DroidCam app (or the USB index).")
        return
    print("CAMERA: opened.")

    try:
        link = DryRunLink() if args.dry_run else EspLink(
            args.esp_ip, config.ESP_PORT, config.LOCAL_PORT, config.COMMAND_HZ,
            config.TELEMETRY_TIMEOUT_S, config.WATCHDOG_S)
    except OSError as e:
        print(f"NETWORK: could not open UDP port {config.LOCAL_PORT} ({e}). Is another copy of the program running?")
        grabber.stop()
        return
    link.start()
    if not args.dry_run:
        print(f"NETWORK: sending to {args.esp_ip}:{config.ESP_PORT}. Connect the laptop to the ESP32 Wi-Fi.")

    fol = PathFollower()
    ui.make_controls()
    ui.make_windows()
    H_cal = vision.load_calibration()
    maze, route, scanner, scan_msg, runlog = None, None, None, "", None
    ac = AutoCal()
    ac_ok_t, last_ac = time.monotonic(), 0.0
    if H_cal is not None and os.path.exists(config.MAP_FILE):
        maze = MazeMap.load(config.MAP_FILE)
        route = plan(maze, fol)
        scan_msg = "loaded the saved maze"
        if config.AUTOCAL and ac.load(config.REF_FILE):
            print("AUTO-CAL: reference loaded.")
    last_id, last_frame_t = -1, time.monotonic()

    try:
        while True:
            link.touch()                                    # watchdog: "the program is alive"
            frame_id, frame = grabber.read()
            key = cv2.waitKey(1) & 0xFF
            now = time.monotonic()
            if key == ord("q"):
                break
            if key == ord("r"):
                H_cal = None
                vision.clear_calibration()
            aligned = not (config.AUTOCAL and ac.ready) or now - ac_ok_t <= config.AUTOCAL_LOST_S
            if key == ord(" "):
                if fol.state in (ALIGN, DRIVE):
                    fol.stop()
                elif not aligned:
                    scan_msg = "NOT ALIGNED with the saved maze - hold the camera still, or press c / scan again"
                elif fol.start(now):
                    if runlog:
                        runlog.close()
                    runlog = RunLog()
                    print("Run log:", runlog.path)
            if key == ord("l") and os.path.exists(config.MAP_FILE):
                maze = MazeMap.load(config.MAP_FILE)
                route = plan(maze, fol)
                scan_msg = "loaded the saved maze"
                if config.AUTOCAL and ac.load(config.REF_FILE):
                    ac_ok_t = now
            if key == ord("m"):
                if H_cal is None:
                    scan_msg = "calibrate first (c)"
                else:
                    fol.stop()
                    scanner, scan_msg = Scanner(), "scanning ... keep the car out of the maze"

            if frame is None or frame_id == last_id:
                if grabber.failed:
                    print("CAMERA: stream lost.")
                    break
                if now - last_frame_t > config.FRAME_TIMEOUT_S:
                    fol.hold_stop("camera frame is late")
                    link.set_command(fol.cmd)
                time.sleep(0.005)
                continue
            last_id, last_frame_t = frame_id, now

            if key == ord("c"):
                fol.stop()
                link.set_command(fol.cmd)
                pts = ui.calibrate_window(frame)
                if pts is not None:
                    H_cal = vision.compute_homography(pts)
                    vision.save_calibration(H_cal)
                continue

            p = ui.read_controls()
            H = H_cal if H_cal is not None else vision.default_homography(frame)
            res = vision.analyse(frame, H, p)

            if scanner is not None and H_cal is not None:
                scanner.add(res.wall_mask, res.valid)
                if scanner.done:
                    mm, scan_msg = scanner.result()
                    sc_ref = scanner.reference_mask()
                    scanner = None
                    print(scan_msg)
                    if mm is not None and scan_msg.startswith("OK"):
                        maze, route = mm, plan(mm, fol)
                        mm.save(config.MAP_FILE)
                        ref = sc_ref
                        cv2.imwrite(config.REF_FILE, ref)
                        ac.set_reference(ref)
                        ac_ok_t = now
                    elif mm is not None:
                        maze, route = mm, None
                        print(mm.ascii())

            # automatic re-calibration from the walls (hand-held camera): refresh H a few times per second
            if config.AUTOCAL and ac.ready and H_cal is not None and scanner is None \
                    and now - last_ac >= config.AUTOCAL_PERIOD_S:
                last_ac = now
                H_new = ac.update(H_cal, res.wall_mask, res.valid)
                if H_new is not None:
                    H_cal, ac_ok_t = H_new, now
            if config.AUTOCAL and ac.ready and fol.state in (ALIGN, DRIVE) and now - ac_ok_t > config.AUTOCAL_LOST_S:
                fol.hold_stop("lost alignment with the maze (hold the camera steadier)")
            if not (config.AUTOCAL and ac.ready):
                ac_text = "AUTO-CAL: off (scan the maze first)"
            elif now - ac_ok_t <= config.AUTOCAL_LOST_S:
                ac_text = f"AUTO-CAL: ok  quality {ac.last_cc or 0:.2f}  last shift {ac.last_shift_cm or 0:.1f} cm"
            else:
                ac_text = f"AUTO-CAL: LOST (quality {ac.last_cc or 0:.2f}) - hold the camera steadier"

            tel = link.latest()
            cmd = fol.update(res.pose, tel, now)
            link.set_command(cmd)
            if runlog and fol.state in (ALIGN, DRIVE):
                runlog.row(fol, res.pose, tel)
            ui.show(frame, res, maze, route, fol, tel, scan_msg, ac_text, H_cal is None, args.dry_run)
    finally:
        fol.stop()
        link.set_command(fol.cmd)
        if runlog:
            runlog.close()
        grabber.stop()
        link.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
