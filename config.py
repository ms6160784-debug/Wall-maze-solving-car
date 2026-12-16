"""config.py - every tunable number in one place. Edit values here, not in the other files.

Whole-maze version: a camera looks DOWN at the whole maze, the laptop scans the walls once, finds the
shortest path (BFS) and drives the car along it by watching the ArUco marker on the car.
"""

# ---------------- camera ----------------
SOURCE = "http://192.168.1.5:4747/video"   # DroidCam Wi-Fi (the /video part is required). USB: use an index like 1
CAR_MARKER_ID = 0                          # ArUco 4x4 marker on top of the car (top edge = car front)
CAR_MASK_CM = 8                            # wall colour this close to the car centre is ignored (the car itself)
FRAME_TIMEOUT_S = 0.7                      # no new camera frame for this long -> the car is told to stop

# ---------------- maze geometry (MEASURE THESE) ----------------
MAZE_COLS = 13                             # cells left-right
MAZE_ROWS = 12                             # cells top-bottom
CELL_CM = 18.0                             # pitch: distance between two parallel wall centre-lines
PX_PER_CM = 4                              # resolution of the top-down map
MARGIN_CELLS = 1                           # extra floor around the maze in the map (start / finish approach)
CALIB_FILE = "calib.npz"
MAP_FILE = "maze_map.json"                 # the scanned maze is saved here

# ---------------- wall scan ----------------
SCAN_FRAMES = 15                           # frames averaged when you press m
EDGE_BAND_CM = 2.0                         # half-width of the strip sampled around every grid line
EDGE_INSET_FRAC = 0.25                     # ignore this fraction at both ends of an edge (corner posts)
EDGE_WALL_COVERAGE = 0.6                   # share of the strip's length that must be wall colour

# ---------------- camera lean correction (0 = off) ----------------
# A camera looking straight down at the maze centre sees tall walls leaning outward. Put the camera
# height here to correct for it. Higher and more central is always better than a big correction.
CAM_HEIGHT_CM = 0.0                        # height of the camera above the floor
WALL_HEIGHT_CM = 9.0
MARKER_HEIGHT_CM = 5.0                     # height of the marker above the floor

# ---------------- path following (starting values: TUNE ON THE REAL CAR) ----------------
BASE_PWM = 140                             # straight-driving speed (0-255)
MIN_PWM = 95                               # slowest speed before a corner (below this the motors stall)
TURN_PWM_MIN = 100                         # turn-in-place speed range
TURN_PWM_MAX = 150
KP_STEER = 2.5                             # PWM difference per degree of heading error
STEER_MAX = 60
KP_TURN = 3.0
ALIGN_EXIT_DEG = 6.0                       # turning is "done" inside this heading error
ALIGN_ENTER_DEG = 40.0                     # driving is interrupted by a turn above this error
CORNER_STOP_CM = 4.0                       # stop this far before a corner centre, then turn. Keep it large enough
                                           # that the front sensor still reads above the ESP32's FRONT_STOP_CM there
END_REACH_CM = 3.0
STUCK_S = 3.0                              # no progress for this long -> FAULT
ALIGN_TIMEOUT_S = 8.0                      # a turn lasting this long -> FAULT
FINISH_CONFIRM = 3                         # finish-tile packets in a row before the run counts as finished

# ---------------- network (ESP32 runs as its own Wi-Fi access point) ----------------
ESP_IP = "192.168.4.1"
ESP_PORT = 4210                            # ESP32 listens here
LOCAL_PORT = 4211                          # laptop listens here
COMMAND_HZ = 25
TELEMETRY_TIMEOUT_S = 0.5
WATCHDOG_S = 0.5                           # main loop silent this long -> the sender switches to STOP


# ---------------- derived values (recomputed by recompute(), also used by the tests) ----------------
def recompute():
    global CELL_PX, MARGIN_PX, MAZE_W_PX, MAZE_H_PX, MAP_W, MAP_H
    global LOOKAHEAD_CM, SLOW_ZONE_CM, OFFPATH_CM
    CELL_PX = int(round(CELL_CM * PX_PER_CM))
    MARGIN_PX = MARGIN_CELLS * CELL_PX
    MAZE_W_PX = MAZE_COLS * CELL_PX
    MAZE_H_PX = MAZE_ROWS * CELL_PX
    MAP_W = MAZE_W_PX + 2 * MARGIN_PX
    MAP_H = MAZE_H_PX + 2 * MARGIN_PX
    LOOKAHEAD_CM = 0.5 * CELL_CM           # pure-pursuit look-ahead distance
    SLOW_ZONE_CM = 0.5 * CELL_CM           # start slowing this far before a corner
    OFFPATH_CM = 0.45 * CELL_CM            # further than this from the path centre-line -> FAULT


def nadir_px():
    """Point of the map directly below the camera (assumed: the map centre)."""
    return (MAP_W / 2.0, MAP_H / 2.0)


recompute()

# ---------------- automatic re-calibration from the walls (for a hand-held camera) ----------------
AUTOCAL = True                             # after a scan, keep re-aligning the picture to the scanned walls
AUTOCAL_PERIOD_S = 0.15                    # how often the alignment is refreshed
AUTOCAL_LEVELS = (0.125, 0.25)             # coarse-to-fine: picture sizes used for the alignment (fast)
AUTOCAL_MIN_CC = 0.45                      # alignment quality below this is rejected (0..1)
AUTOCAL_MAX_SHIFT_CM = 14.0                # a correction moving the maze corners more than this is rejected
AUTOCAL_LOST_S = 1.5                       # no accepted alignment for this long -> the car stops
REF_FILE = "maze_ref.png"                  # picture of the walls saved by the scan
