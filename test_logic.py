"""test_logic.py - checks the whole chain without a camera or a car.

    python test_logic.py

  1. draws random mazes (blue walls on a grey floor, also with camera lean), scans them with the same
     code the real camera uses, and checks every wall, the start, the finish and the shortest route
  2. drives a simulated car (wheel speeds, 0.1 s delay, measurement noise) along the planned route and
     checks that it reaches the exit without touching a wall
  3. checks the safety stops, the protocol, the UDP link and the freeze watchdog
"""
import math
import random
import socket
import threading
import time

import cv2
import numpy as np

import config
import follower
import maze_map
import vision
from comms import EspLink
from follower import DONE, FAULT, PathFollower
from protocol import Command, Telemetry, encode_telemetry, parse_command, parse_telemetry

DIRS = maze_map.DIRS
BLUE = (200, 60, 20)                                   # BGR
P = dict(h_lo=100, h_hi=130, s_lo=80, s_hi=255, v_lo=50, v_hi=255, kernel=5,
         min_area=4 * 16, floor_mode=False)
WALL_THICK_CM = 2.0


# ======================================================== a random maze and a picture of it
class TruthMaze:
    def __init__(self, cols, rows, seed):
        rnd = random.Random(seed)
        self.cols, self.rows = cols, rows
        passages = set()
        stack, seen = [(0, 0)], {(0, 0)}
        while stack:
            r, c = stack[-1]
            nbrs = [(r + dr, c + dc) for dr, dc in DIRS
                    if 0 <= r + dr < rows and 0 <= c + dc < cols and (r + dr, c + dc) not in seen]
            if not nbrs:
                stack.pop()
                continue
            n = rnd.choice(nbrs)
            seen.add(n)
            passages.add(frozenset(((r, c), n)))
            stack.append(n)
        self.entry = (0, rnd.randrange(cols))
        self.exit = (rows - 1, rnd.randrange(cols))
        wall = lambda r, c, d: frozenset(((r, c), (r + DIRS[d][0], c + DIRS[d][1]))) not in passages
        self.h = np.zeros((rows + 1, cols), bool)
        self.v = np.zeros((rows, cols + 1), bool)
        for r in range(rows + 1):
            for c in range(cols):
                self.h[r, c] = True if 0 < r < rows else (c != self.entry[1] if r == 0 else c != self.exit[1])
                if 0 < r < rows:
                    self.h[r, c] = wall(r, c, 0)
        for r in range(rows):
            for c in range(cols + 1):
                self.v[r, c] = True if c in (0, cols) else wall(r, c, 3)

    def segments_cm(self):
        """Every wall as a centre-line segment in cm (map coordinates)."""
        cp, mp, k = config.CELL_PX, config.MARGIN_PX, config.PX_PER_CM
        segs = []
        for r in range(self.rows + 1):
            for c in range(self.cols):
                if self.h[r, c]:
                    segs.append(((mp + c * cp) / k, (mp + r * cp) / k, (mp + (c + 1) * cp) / k, (mp + r * cp) / k))
        for r in range(self.rows):
            for c in range(self.cols + 1):
                if self.v[r, c]:
                    segs.append(((mp + c * cp) / k, (mp + r * cp) / k, (mp + c * cp) / k, (mp + (r + 1) * cp) / k))
        return segs


def render(maze, lean=False):
    img = np.full((config.MAP_H, config.MAP_W, 3), (90, 90, 90), np.uint8)
    n = np.array(config.nadir_px())
    half = WALL_THICK_CM * config.PX_PER_CM / 2
    f_top = 1.0
    if lean and config.CAM_HEIGHT_CM > config.WALL_HEIGHT_CM:
        f_top = 1.0 / (1.0 - config.WALL_HEIGHT_CM / config.CAM_HEIGHT_CM)
    for x0, y0, x1, y1 in maze.segments_cm():
        k = config.PX_PER_CM
        x0, y0, x1, y1 = x0 * k, y0 * k, x1 * k, y1 * k
        base = np.array([[min(x0, x1) - half, min(y0, y1) - half], [max(x0, x1) + half, min(y0, y1) - half],
                         [max(x0, x1) + half, max(y0, y1) + half], [min(x0, x1) - half, max(y0, y1) + half]])
        top = n + (base - n) * f_top                    # the wall top looks further from the camera axis
        hull = cv2.convexHull(np.vstack([base, top]).astype(np.float32))
        cv2.fillConvexPoly(img, hull.astype(np.int32), BLUE)
    return img


def scan(img, frames=3):
    wall, valid, _ = vision.build_wall_map(img, None, P)
    sc = maze_map.Scanner(frames)
    for _ in range(frames):
        sc.add(wall, valid)
    return sc.result()


# ======================================================== tests: scanning
def check_scan(cols, rows, seeds, lean, label):
    for seed in seeds:
        truth = TruthMaze(cols, rows, seed)
        mm, msg = scan(render(truth, lean))
        assert mm is not None and msg.startswith("OK"), f"seed {seed}: {msg}"
        assert (mm.h == truth.h).all() and (mm.v == truth.v).all(), f"seed {seed}: walls differ ({label})"
        assert mm.start == truth.entry and mm.finish == truth.exit
        assert mm.shortest_path()[0] == truth.entry and mm.shortest_path()[-1] == truth.exit
    print(f"scan {label}: {cols}x{rows}, {len(seeds)} mazes - every wall, the start, the finish and the route found correctly")


def test_scan():
    config.MAZE_COLS, config.MAZE_ROWS = 7, 6
    config.recompute()
    check_scan(7, 6, range(8), False, "top-down")
    config.CAM_HEIGHT_CM, config.WALL_HEIGHT_CM = 150.0, 9.0
    check_scan(7, 6, range(8), True, "with camera lean (corrected)")
    config.CAM_HEIGHT_CM = 0.0
    config.MAZE_COLS, config.MAZE_ROWS = 13, 12
    config.recompute()
    check_scan(13, 12, [1, 2], False, "full-size maze")
    # a car sitting on the maze hides walls -> the scanner must refuse
    truth = TruthMaze(13, 12, 3)
    img = render(truth)
    car = {"centre": np.array(maze_map.config.nadir_px(), float)}
    wall, valid, _ = vision.build_wall_map(img, car, P)
    sc = maze_map.Scanner(2)
    sc.add(wall, valid)
    sc.add(wall, valid)
    mm, msg = sc.result()
    assert mm is None and "hidden" in msg, msg
    # a missing wall makes a second gap -> must be reported
    broken = TruthMaze(13, 12, 3)
    broken.h[0, (broken.entry[1] + 3) % 13] = False
    mm, msg = scan(render(broken))
    assert msg.startswith("PROBLEM") and "top wall" in msg, msg
    print("scan: car-in-the-way and a broken outer wall are reported, not guessed")


def test_marker_pose():
    config.MAZE_COLS, config.MAZE_ROWS = 7, 6
    config.recompute()
    m = vision.aruco.generateImageMarker(vision.dictionary, config.CAR_MARKER_ID, 64)
    m = cv2.copyMakeBorder(m, 8, 8, 8, 8, cv2.BORDER_CONSTANT, value=255)
    m = cv2.resize(m, (160, 160), interpolation=cv2.INTER_NEAREST)
    big = cv2.copyMakeBorder(m, 60, 60, 60, 60, cv2.BORDER_CONSTANT, value=255)     # room to rotate
    half = big.shape[0] // 2
    for deg in (0, 90, -90, 180, 30):                  # 0 = marker top edge points UP = heading -90 deg
        img = np.full((config.MAP_H, config.MAP_W, 3), 90, np.uint8)
        M = cv2.getRotationMatrix2D((half, half), -deg, 1.0)
        rot = cv2.warpAffine(big, M, big.shape[::-1], borderValue=255)
        cx, cy = 300, 250
        img[cy - half:cy + half, cx - half:cx + half] = cv2.cvtColor(rot, cv2.COLOR_GRAY2BGR)
        car = vision.find_car(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), np.eye(3))
        assert car is not None, f"marker not found at {deg}"
        want = math.radians(deg - 90)
        err = abs(math.degrees(follower.wrap(car["heading"] - want)))
        assert err < 3 and abs(car["centre"][0] - cx) < 2 and abs(car["centre"][1] - cy) < 2, (deg, err)
    print("marker: position and heading found correctly at 5 orientations")


# ======================================================== tests: driving
class SimCar:
    def __init__(self, x, y, th, kv=0.10, kw=0.012, radius=5.0):
        self.x, self.y, self.th, self.kv, self.kw, self.radius = x, y, th, kv, kw, radius

    def step(self, left, right, dt):
        v, w = (left + right) / 2 * self.kv, (left - right) * self.kw
        self.th += w * dt
        self.x += v * math.cos(self.th) * dt
        self.y += v * math.sin(self.th) * dt


def touches(segments, x, y, radius):
    for x0, y0, x1, y1 in segments:
        dx, dy = x1 - x0, y1 - y0
        t = max(0.0, min(1.0, ((x - x0) * dx + (y - y0) * dy) / (dx * dx + dy * dy)))
        if math.hypot(x - (x0 + t * dx), y - (y0 + t * dy)) < radius + WALL_THICK_CM / 2:
            return True
    return False


def front_distance(segments, x, y, th, offset):
    """Distance (cm) from a front-mounted ultrasonic sensor to the nearest wall face straight ahead."""
    dx, dy = math.cos(th), math.sin(th)
    ox, oy = x + dx * offset, y + dy * offset
    best = 400.0
    for x0, y0, x1, y1 in segments:
        ex, ey = x1 - x0, y1 - y0
        den = dx * ey - dy * ex
        if abs(den) < 1e-9:
            continue
        t = ((x0 - ox) * ey - (y0 - oy) * ex) / den          # distance along the ray
        u = ((x0 - ox) * dy - (y0 - oy) * dx) / den          # position along the wall segment (0..1)
        if t > 0 and -0.02 <= u <= 1.02:
            best = min(best, t - WALL_THICK_CM / 2)
    return max(best, 0.0)


def run_drive(truth, kv=0.10, kw=0.012, radius=5.0, delay_frames=3, noise=True, seed=0,
              start_offset_deg=15.0, max_s=900.0, sway_cm=0.0, front_block_cm=None, sensor_offset=5.0):
    rnd = random.Random(seed)
    mm = maze_map.MazeMap(truth.cols, truth.rows, truth.h, truth.v)
    route = mm.waypoints_cm(mm.shortest_path())
    fol = PathFollower()
    fol.load(route)
    car = SimCar(route[0][0] + rnd.uniform(-2, 2), route[0][1], math.radians(90 + start_offset_deg), kv, kw, radius)
    segs = truth.segments_cm()
    dt, now = 1 / 30, 0.0
    fol.start(now)
    pending = [(0, 0)] * delay_frames
    poses = [(car.x, car.y, car.th)] * 2
    while now < max_s:
        now += dt
        px, py, pth = poses[0]
        sx = sway_cm * math.sin(2 * math.pi * 0.35 * now + seed)          # the camera sways: the car appears shifted
        sy = sway_cm * math.cos(2 * math.pi * 0.23 * now + 2 * seed)
        pose = (px + sx + (rnd.gauss(0, 0.4) if noise else 0), py + sy + (rnd.gauss(0, 0.4) if noise else 0),
                pth + (math.radians(rnd.gauss(0, 1.0)) if noise else 0))
        tel = Telemetry(None, None, None, False, True, None, now)
        cmd = fol.update(pose, tel, now)
        pending.append(cmd.wheels())
        left, right = pending.pop(0)
        if front_block_cm is not None and left >= 0 and right >= 0 and left + right > 0:
            if front_distance(segs, car.x, car.y, car.th, sensor_offset) < front_block_cm:
                left = right = 0                                   # the ESP32 blocks FORWARD motion only
        car.step(left, right, dt)
        poses.append((car.x, car.y, car.th))
        poses.pop(0)
        if touches(segs, car.x, car.y, car.radius):
            return "COLLISION", now, fol
        if fol.state in (DONE, FAULT):
            return fol.state, now, fol
    return "TIMEOUT", now, fol


def test_drive():
    config.MAZE_COLS, config.MAZE_ROWS = 7, 6
    config.recompute()
    times = []
    for seed in range(12):
        truth = TruthMaze(7, 6, seed)
        result, t, fol = run_drive(truth, seed=seed)
        assert result == DONE, f"seed {seed}: {result} at {t:.0f}s - {fol.status}"
        times.append(t)
    print(f"drive: 12 mazes 7x6 - exit reached with no wall contact (slowest {max(times):.0f} s)")
    for kv, kw, label in [(0.07, 0.009, "slow, weak motors"), (0.14, 0.016, "fast, strong motors")]:
        for seed in range(4):
            result, t, fol = run_drive(TruthMaze(7, 6, seed + 20), kv=kv, kw=kw, seed=seed)
            assert result == DONE, f"{label} seed {seed}: {result} - {fol.status}"
    print("drive: still fine with motors 30% weaker / 40% stronger than the defaults")
    config.MAZE_COLS, config.MAZE_ROWS = 13, 12
    config.recompute()
    result, t, fol = run_drive(TruthMaze(13, 12, 5), seed=1)
    assert result == DONE, f"13x12: {result} - {fol.status}"
    print(f"drive: full-size 13x12 maze finished in {t:.0f} simulated seconds")


def test_safety():
    config.MAZE_COLS, config.MAZE_ROWS = 7, 6
    config.recompute()
    truth = TruthMaze(7, 6, 0)
    mm = maze_map.MazeMap(7, 6, truth.h, truth.v)
    route = mm.waypoints_cm(mm.shortest_path())
    good = lambda t: Telemetry(None, None, None, False, True, None, t)

    def fresh():
        f = PathFollower()
        f.load(route)
        f.start(0.0)
        return f

    x, y = route[0]
    f = fresh()
    assert f.update((x, y, math.pi / 2), good(0.1), 0.1).verb == "DRIVE"
    assert f.update(None, good(0.2), 0.2).verb == "STOP" and f.state != FAULT        # marker lost
    assert f.update((x, y, math.pi / 2), good(0.3), 0.3).verb == "DRIVE"             # ...and found again
    assert f.update((x, y, math.pi / 2), None, 0.4).verb == "STOP"                   # ESP32 silent
    f = fresh()
    f.update((x + 20, y, math.pi / 2), good(0.1), 0.1)                               # far off the centre-line
    assert f.state == FAULT and f.cmd.verb == "STOP"
    f = fresh()                                                                       # not moving
    for i in range(1, 200):
        f.update((x, y + 0.1, math.pi / 2), good(i * 0.05), i * 0.05)
    assert f.state == FAULT and "progress" in f.status
    f = fresh()                                                                       # finish tile: needs 3 packets
    f.update((x, y, math.pi / 2), Telemetry(None, None, None, True, True, None, 0.1), 0.1)
    assert f.state != DONE
    f.update((x, y, math.pi / 2), Telemetry(None, None, None, False, True, None, 0.2), 0.2)   # noise: counter resets
    for i, t in enumerate((0.3, 0.4, 0.5)):
        f.update((x, y, math.pi / 2), Telemetry(None, None, None, True, True, None, t), t)
    assert f.state == DONE and f.cmd.verb == "STOP"
    print("safety: marker lost, ESP32 silent, off the route, no progress, finish-tile debounce OK")



# ======================================================== tests: automatic re-calibration
def shake_matrix(rnd, max_cm, max_deg):
    cx, cy = config.MAP_W / 2, config.MAP_H / 2
    R = cv2.getRotationMatrix2D((cx, cy), rnd.uniform(-max_deg, max_deg), 1 + rnd.uniform(-0.01, 0.01))
    Hs = np.vstack([R, [0, 0, 1]])
    Hs[0, 2] += rnd.uniform(-max_cm, max_cm) * config.PX_PER_CM
    Hs[1, 2] += rnd.uniform(-max_cm, max_cm) * config.PX_PER_CM
    Hs[2, 0], Hs[2, 1] = rnd.uniform(-1e-5, 1e-5), rnd.uniform(-1e-5, 1e-5)
    return Hs


def align_error_cm(H, Hs):
    """Worst distance (cm) between where H and the true inverse shake put points of the maze."""
    m, cp = config.MARGIN_PX, config.CELL_PX
    grid = np.float64([[x, y, 1] for x in range(m, m + config.MAZE_W_PX + 1, cp)
                       for y in range(m, m + config.MAZE_H_PX + 1, cp)]).T
    a, b = H @ grid, np.linalg.inv(Hs) @ grid
    return float(np.hypot(*(a[:2] / a[2] - b[:2] / b[2])).max() / config.PX_PER_CM)


def test_autocal():
    from autocal import AutoCal
    results = []
    for cols, rows, seed in [(7, 6, 1), (7, 6, 2), (13, 12, 3)]:
        config.MAZE_COLS, config.MAZE_ROWS = cols, rows
        config.recompute()
        img = render(TruthMaze(cols, rows, seed))
        ref, _, _ = vision.build_wall_map(img, None, P)
        ac = AutoCal()
        ac.set_reference(ref)
        rnd = random.Random(seed)
        car = {"centre": np.array([config.MAP_W / 2 + 90.0, config.MAP_H / 2])}      # the car hides some walls
        for _ in range(15):
            Hs = shake_matrix(rnd, 4.0, 1.5)                                         # up to 4 cm and 1.5 degrees
            frame = cv2.warpPerspective(img, Hs, (config.MAP_W, config.MAP_H))
            H = np.eye(3)
            for _ in range(3):
                wall, valid, _ = vision.build_wall_map(cv2.warpPerspective(frame, H, (config.MAP_W, config.MAP_H)), car, P)
                new = ac.update(H, wall, valid)
                H = new if new is not None else H
            results.append(align_error_cm(H, Hs))
    assert max(results) < 0.5, f"auto-calibration left {max(results):.2f} cm of error"
    print(f"autocal: 45 random shakes (up to 4 cm, 1.5 deg) removed, worst leftover {max(results):.2f} cm, {ac.last_ms:.0f} ms per update")

    # tracking a hand that keeps moving: small steps every 0.15 s must stay locked on
    config.MAZE_COLS, config.MAZE_ROWS = 7, 6
    config.recompute()
    img = render(TruthMaze(7, 6, 5))
    ref, _, _ = vision.build_wall_map(img, None, P)
    ac = AutoCal()
    ac.set_reference(ref)
    rnd = random.Random(7)
    H, worst, tx, ty, ang = np.eye(3), 0.0, 0.0, 0.0, 0.0
    for step in range(120):                                                          # 18 s of wandering
        tx = max(-24, min(24, tx + rnd.uniform(-6, 6)))                              # px = up to +-6 cm in total
        ty = max(-24, min(24, ty + rnd.uniform(-6, 6)))
        ang = max(-1.5, min(1.5, ang + rnd.uniform(-0.3, 0.3)))
        R = cv2.getRotationMatrix2D((config.MAP_W / 2, config.MAP_H / 2), ang, 1.0)
        Hs = np.vstack([R, [0, 0, 1]])
        Hs[0, 2] += tx
        Hs[1, 2] += ty
        frame = cv2.warpPerspective(img, Hs, (config.MAP_W, config.MAP_H))
        wall, valid, _ = vision.build_wall_map(cv2.warpPerspective(frame, H, (config.MAP_W, config.MAP_H)), None, P)
        new = ac.update(H, wall, valid)
        H = new if new is not None else H
        if step > 3:
            worst = max(worst, align_error_cm(H, Hs))
    assert worst < 1.0, f"lost track: {worst:.2f} cm"
    print(f"autocal: followed a wandering camera for 120 updates, worst error {worst:.2f} cm")

    # it must refuse to guess when it sees nothing useful
    blank = np.zeros((config.MAP_H, config.MAP_W), np.uint8)
    assert ac.update(np.eye(3), blank, np.full_like(blank, 255)) is None
    noise = (np.random.RandomState(0).rand(config.MAP_H, config.MAP_W) > 0.7).astype(np.uint8) * 255
    assert ac.update(np.eye(3), noise, np.full_like(noise, 255)) is None
    print("autocal: an empty or noisy picture is refused, not trusted")


def test_sway_matters():
    config.MAZE_COLS, config.MAZE_ROWS = 7, 6
    config.recompute()
    bad = sum(run_drive(TruthMaze(7, 6, s), seed=s, sway_cm=3.0)[0] != DONE for s in range(8))
    good = sum(run_drive(TruthMaze(7, 6, s), seed=s, sway_cm=0.3)[0] != DONE for s in range(8))
    print(f"sway: 3 cm of uncorrected camera sway -> {bad}/8 drives fail; 0.3 cm left after auto-calibration -> {good}/8 fail")
    assert good == 0, "the drive must survive the small residual error auto-calibration leaves"


def test_esp32_front_block():
    """The ESP32 blocks forward motion when its front sensor reads under FRONT_STOP_CM. At a corner the car
    stops with its centre only about half a cell from the wall, so a big threshold freezes it early."""
    config.MAZE_COLS, config.MAZE_ROWS = 7, 6
    config.recompute()
    stuck15 = sum(run_drive(TruthMaze(7, 6, s), seed=s, front_block_cm=15)[0] != DONE for s in range(6))
    ok4 = sum(run_drive(TruthMaze(7, 6, s), seed=s, front_block_cm=4)[0] == DONE for s in range(6))
    print(f"esp32 front block: with 15 cm {stuck15}/6 drives get stuck before a corner; with 4 cm {ok4}/6 reach the exit")
    assert stuck15 >= 5, "expected a 15 cm block to freeze the car"
    assert ok4 == 6, "a 4 cm block must not disturb the drive"
    reading = config.CELL_CM / 2 - WALL_THICK_CM / 2 - 5.0 + config.CORNER_STOP_CM
    assert reading > 4 + 2, f"sensor reads {reading:.1f} cm at the corner stop point: too close to the 4 cm block"

# ======================================================== tests: protocol and network
def test_protocol():
    assert parse_command(Command(7, "DRIVE", "120,-80").encode()) == Command(7, "DRIVE", "120,-80")
    assert Command(7, "DRIVE", "120,-80").wheels() == (120, -80) and Command(1, "STOP").wheels() == (0, 0)
    t = parse_telemetry(b"TEL,25.5,-1,12,0,1", 5.0)
    assert (t.front_cm, t.left_cm, t.right_cm, t.finish, t.turn_done) == (25.5, None, 12.0, False, True)
    assert parse_telemetry(b"garbage", 0) is None
    print("protocol: encode / parse OK")


def test_udp_and_watchdog():
    esp_port, laptop_port = 14210, 14211
    esp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    esp.bind(("127.0.0.1", esp_port))
    esp.settimeout(0.2)
    got = []

    def fake_esp():
        laptop, t_end = None, time.time() + 2.2
        while time.time() < t_end:
            try:
                data, laptop = esp.recvfrom(256)
                got.append((time.time(), data))
            except (socket.timeout, ConnectionResetError):
                pass
            if laptop:
                esp.sendto(encode_telemetry(33.0, 8, 9, False, True, 4), laptop)
                time.sleep(0.03)

    th = threading.Thread(target=fake_esp)
    th.start()
    link = EspLink("127.0.0.1", esp_port, laptop_port, hz=25, telemetry_timeout=0.5, watchdog_s=0.5)
    link.start()
    link.set_command(Command(4, "DRIVE", "120,120"))
    t0 = time.time()
    while time.time() - t0 < 0.8:                      # a healthy main loop keeps touching
        link.touch()
        time.sleep(0.05)
    freeze_start = time.time()
    tel = link.latest()
    assert tel is not None and tel.front_cm == 33.0
    first_drive = next(ts for ts, d in got if d == b"CMD,4,DRIVE,120,120")
    drive_packets = [d for ts, d in got if d == b"CMD,4,DRIVE,120,120"]
    early_stops = [d for ts, d in got if first_drive < ts < freeze_start and b"STOP" in d]
    assert len(drive_packets) >= 10 and not early_stops, "must keep driving while the main loop is alive"
    time.sleep(0.9)                                    # main loop 'freezes': no touch() for 0.9 s
    stops = [d for ts, d in got if ts > freeze_start + 0.6 and b"STOP" in d]
    assert len(stops) >= 4, "the watchdog must switch the sender to STOP when the main loop freezes"
    link.close()
    th.join()
    assert any(b"STOP" in d for _, d in got[-4:]), "close() must send STOP"
    print(f"udp: {len(drive_packets)} DRIVE repeats while alive, STOP by itself after the freeze, STOP on close OK")


def test_windows_reset():
    class Flaky:
        def __init__(self):
            self.calls = 0

        def recvfrom(self, n):
            self.calls += 1
            if self.calls == 1:
                raise ConnectionResetError(10054, "forcibly closed")
            if self.calls == 2:
                return b"TEL,40,8,8,0,1,3", ("127.0.0.1", 4210)
            raise socket.timeout()

    link = EspLink.__new__(EspLink)
    link.sock, link.timeout, link._tel = Flaky(), 0.5, None
    link._lock, link._running = threading.Lock(), True
    th = threading.Thread(target=link._recv_loop, daemon=True)
    th.start()
    time.sleep(0.3)
    link._running = False
    th.join(timeout=1)
    assert link._tel is not None and link._tel.ack_seq == 3
    print("windows: receive loop survives ConnectionResetError (WinError 10054) OK")


if __name__ == "__main__":
    test_protocol()
    test_marker_pose()
    test_scan()
    test_safety()
    test_drive()
    test_autocal()
    test_sway_matters()
    test_esp32_front_block()
    test_udp_and_watchdog()
    test_windows_reset()
    print("\nALL TESTS PASSED")
