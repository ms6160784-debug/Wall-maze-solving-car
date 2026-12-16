"""fake_esp32.py - pretends to be the ESP32 so you can test the laptop program without the car.

Terminal 1:  python fake_esp32.py
Terminal 2:  python main.py --esp-ip 127.0.0.1
Type in the fake ESP32 window (then Enter):  f = finish tile on / off,  w = front wall close / far,  q = quit
"""
import socket
import sys
import threading
import time

import config
from protocol import encode_telemetry, parse_command

state = {"front": 60.0, "finish": False, "quit": False}


def keyboard():
    for line in sys.stdin:
        key = line.strip().lower()
        if key == "f":
            state["finish"] = not state["finish"]
            print("finish tile:", state["finish"])
        elif key == "w":
            state["front"] = 3.0 if state["front"] > 20 else 60.0
            print("front distance:", state["front"])
        elif key == "q":
            state["quit"] = True
            return


def main():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("", config.ESP_PORT))
    sock.settimeout(0.05)
    threading.Thread(target=keyboard, daemon=True).start()
    print(f"fake ESP32 listening on UDP {config.ESP_PORT}. Type f / w / q + Enter.")

    laptop = None
    last_rx, last_tel, last_text, moving = 0.0, 0.0, "", False
    while not state["quit"]:
        now = time.monotonic()
        try:
            data, laptop = sock.recvfrom(256)
            cmd = parse_command(data)
            if cmd is not None:
                last_rx = now
                text = cmd.verb + (" " + cmd.arg if cmd.arg else "")
                if cmd.verb == "DRIVE" and state["front"] < 4:
                    left, right = cmd.wheels()
                    if left > 0 and right > 0:
                        text += "  (front < 4 cm: forward blocked)"
                if text != last_text:
                    print("got", text)
                    last_text = text
                moving = cmd.verb == "DRIVE"
        except (socket.timeout, ConnectionResetError):
            pass
        if moving and now - last_rx > 0.3:
            moving = False
            print("failsafe: no command for 300 ms -> motors stopped")
        if laptop and now - last_tel >= 0.1:
            last_tel = now
            sock.sendto(encode_telemetry(state["front"], -1, -1, state["finish"], True, 0), laptop)
    sock.close()


if __name__ == "__main__":
    main()
