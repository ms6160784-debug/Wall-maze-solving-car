# ESP32 maze car - WHOLE-MAZE version (camera sees the whole maze)

The camera looks down at the whole maze. The laptop scans the walls once, finds the shortest route
(breadth-first search) and drives the car along it by watching the ArUco marker on the car.
Walls must be a DIFFERENT colour from the floor (colour mask). A hand-held camera is OK if it only shakes a little (see Camera).

    pip install -r requirements.txt
    python test_logic.py              # no camera needed
    python main.py --make-marker      # marker_0.png: print it 8-10 cm wide, stick it flat on the car, top edge = front
    python main.py --dry-run          # camera + scan + route only, nothing is sent
    python fake_esp32.py              # (2nd window) fake ESP32; then: python main.py --esp-ip 127.0.0.1
    python main.py                    # the real car (laptop connected to the ESP32 Wi-Fi)

## Before you start: measure and edit config.py
MAZE_COLS, MAZE_ROWS (13 x 12 for your picture), CELL_CM (distance between two parallel wall centre-lines),
SOURCE (camera). AUTOCAL = True keeps a hand-held camera aligned. If the camera is not straight above the maze centre, set CAM_HEIGHT_CM (and WALL_HEIGHT_CM,
MARKER_HEIGHT_CM) - tall walls lean outward in the picture and this corrects it. A higher, more central camera is always better.

## Camera (hand-held is OK within limits)
Best: a tripod / stand, looking straight down, the WHOLE maze plus about one cell of floor around it in view.
If a person holds it: after the maze is scanned (m) the program keeps the picture aligned with the walls by itself
(autocal.py, a few times per second, no extra markers). In simulation it removed shakes of up to +-4 cm and
+-1.5 degrees to about 0.1 cm and followed a wandering camera, and it never accepted a wrong alignment (bad cases
were refused). Rules for the person holding it:
 - keep the whole maze in view, hold it roughly where it was when you scanned (height, direction)
 - the Map window shows "AUTO-CAL: ok" while it is locked on. SPACE does not start unless it is ok.
 - if it says "AUTO-CAL: LOST" for 1.5 s while driving, the car stops. Hold steadier (or press c to calibrate again, then m).
 - big or fast movements (more than about 6 cm or 2 degrees between two looks) can be refused: move slowly.
USB (DroidCam Client) is preferred, so the laptop Wi-Fi stays free for the ESP32.

## Using it
1. c      click the 4 OUTER corners of the maze (middle of the corner wall): top-left, top-right, bottom-right, bottom-left
2. Click a wall in the Map window to pick its colour. The "Wall mask" window must show the walls in white. Grid lines in the Map must sit on the real walls.
3. Car OUT of the maze, press m. The maze is scanned (15 frames), the route is drawn in green and printed as text, and saved to maze_map.json.
   If it says PROBLEM or "hidden", fix the colour / calibration / car position and scan again.
4. Put the car at the entrance, facing into the maze, press SPACE. SPACE again = stop.
Other keys: l = load the saved maze, r = reset calibration, q = quit. The car never moves before SPACE.
Every run writes logs/run_*.csv (position, heading, errors, wheel speeds) so you can see why it did what it did.

## What the car does
Straight segments: steers toward a point 0.5 cell ahead on the segment centre-line (stays centred).
Corners: slows down, stops at the corner centre, turns in place until it faces the next segment, drives on.
It STOPS by itself if: the picture can no longer be aligned with the maze (AUTO-CAL lost), the marker is lost (resumes when seen again), the ESP32 is silent, the car is more than
0.45 cell from the route centre-line, it makes no progress for 3 s, a turn takes more than 8 s, the finish tile is
seen in 3 packets in a row, or the program freezes (watchdog: the sender switches to STOP after 0.5 s).
It does NOT replan around a blocked route; it stops with a FAULT message.

## What the ESP32 must do
Laptop -> ESP32, repeated 25x per second:

    CMD,<seq>,DRIVE,<left>,<right>     wheel PWM -255..255 (negative = backwards); opposite signs = turn in place
    CMD,<seq>,STOP

Act on EVERY packet (seq can be ignored). Stop the motors if nothing arrives for 300 ms.
Block only FORWARD motion (never turning or reversing) while the front distance is under about 4 cm. This is a crash
backstop only: the camera stops the car at each corner centre, where the front sensor reads only about
(cell/2 - wall/2 - sensor offset + CORNER_STOP_CM) = 7 cm for an 18 cm cell. A 15 cm block would freeze the car before every corner
(simulated: 6 of 6 drives stuck). Keep FRONT_STOP_CM at least 2 cm below that reading, and CORNER_STOP_CM in config.py consistent with it.
A ready sketch is maze_car_esp32.ino (tested against these exact messages).
ESP32 -> laptop, about 10x per second:   TEL,<front_cm>,<left_cm>,<right_cm>,<finish>,<turn_done>[,<ack_seq>]
-1 = no reading. finish = 1 on the black tile (send 0 if you have no sensor). turn_done: send 1.

## Tune on the real car (config.py)
BASE_PWM / MIN_PWM (lowest speed at which both motors still move), TURN_PWM_MIN/MAX, KP_STEER, KP_TURN.
Watch logs/*.csv: cross_cm should stay within a few cm, head_err_deg should drop to under 6 during turns.
Defaults were tested only in simulation (also with motors 30% weaker / 40% stronger): the real car will need tuning.

## Files
config.py (all settings) | autocal.py (keeps the view aligned with the walls) | vision.py (camera, calibration, marker pose, colour mask) | maze_map.py (wall grid, start/finish, BFS route, save/load)
follower.py (route following + safety stops) | comms.py (UDP + watchdog) | protocol.py (messages) | ui.py (windows) | datalog.py (CSV)
main.py (glue) | fake_esp32.py, test_logic.py (testing without the car)
