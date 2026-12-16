"""protocol.py - the messages exchanged with the ESP32 (shared by laptop code and tests).

Laptop -> ESP32 (UDP, re-sent 25 times per second):
    CMD,<seq>,DRIVE,<left>,<right>   wheel PWM, -255..255 (negative = backwards). Turning in place =
                                     opposite signs. Act on EVERY packet; <seq> can be ignored.
    CMD,<seq>,STOP                   stop the motors
  The ESP32 stops the motors if nothing arrives for 300 ms, and blocks FORWARD motion (never turning
  or reversing) while the front distance is under about 4 cm (a crash backstop only: the camera already stops
  the car at each corner centre, where the sensor reads about 7 cm; 15 cm would freeze the car before corners).

ESP32 -> laptop (UDP, about 10 per second):
    TEL,<front_cm>,<left_cm>,<right_cm>,<finish>,<turn_done>[,<ack_seq>]
  distances in cm, -1 (or 0) = no reading. finish: 1 on the black finish tile (optional, send 0 if you
  have no sensor). turn_done and ack_seq are not used in this version (send 1 and the last seq).
"""
from dataclasses import dataclass
from typing import Optional


@dataclass(frozen=True)
class Command:
    seq: int
    verb: str                      # "STOP" or "DRIVE"
    arg: Optional[str] = None      # "left,right" for DRIVE

    def encode(self) -> bytes:
        parts = ["CMD", str(self.seq), self.verb]
        if self.arg:
            parts.append(self.arg)
        return ",".join(parts).encode()

    def wheels(self):
        """(left, right) PWM of a DRIVE command, (0, 0) for anything else."""
        if self.verb == "DRIVE" and self.arg:
            left, right = self.arg.split(",")
            return int(left), int(right)
        return 0, 0


@dataclass(frozen=True)
class Telemetry:
    front_cm: Optional[float]
    left_cm: Optional[float]
    right_cm: Optional[float]
    finish: bool
    turn_done: bool
    ack_seq: Optional[int] = None
    t: float = 0.0                 # laptop clock (time.monotonic) when it was received


def _dist(text):
    value = float(text)
    return value if value > 0 else None


def parse_telemetry(data, now):
    """bytes -> Telemetry, or None if the packet is malformed."""
    try:
        parts = data.decode().strip().split(",")
        if parts[0] != "TEL" or len(parts) < 6:
            return None
        ack = int(parts[6]) if len(parts) > 6 and parts[6] != "" else None
        return Telemetry(_dist(parts[1]), _dist(parts[2]), _dist(parts[3]),
                         parts[4].strip() == "1", parts[5].strip() == "1", ack, now)
    except (ValueError, UnicodeDecodeError):
        return None


def parse_command(data):
    """bytes -> Command, or None (used by the fake ESP32 and the tests)."""
    try:
        parts = data.decode().strip().split(",")
        if parts[0] != "CMD" or len(parts) < 3:
            return None
        arg = ",".join(parts[3:]) if len(parts) > 3 else None
        return Command(int(parts[1]), parts[2], arg)
    except (ValueError, UnicodeDecodeError):
        return None


def encode_telemetry(front, left, right, finish, turn_done, ack_seq=None):
    """Helper for the fake ESP32 / tests (None -> -1)."""
    f = lambda v: -1 if v is None else round(v, 1)
    text = f"TEL,{f(front)},{f(left)},{f(right)},{int(finish)},{int(turn_done)}"
    if ack_seq is not None:
        text += f",{ack_seq}"
    return text.encode()
