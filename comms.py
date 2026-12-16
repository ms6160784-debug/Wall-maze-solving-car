"""comms.py - UDP link to the ESP32.

EspLink     : real link. One thread re-sends the current command 25 times per second, another receives
              telemetry. WATCHDOG: main.py calls touch() every loop; if that stops for WATCHDOG_S
              (frozen program) the sender switches to STOP by itself, because the ESP32 would otherwise
              keep receiving the last DRIVE command forever.
DryRunLink  : same interface, no network. Prints the commands. Use it to test camera + planning.
"""
import socket
import threading
import time

from protocol import Command, Telemetry, parse_telemetry


class EspLink:
    def __init__(self, esp_ip, esp_port, local_port, hz=25, telemetry_timeout=0.5, watchdog_s=0.5):
        self.addr = (esp_ip, esp_port)
        self.period = 1.0 / hz
        self.timeout = telemetry_timeout
        self.watchdog = watchdog_s
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("", local_port))
        self.sock.settimeout(0.1)
        self._cmd = Command(0, "STOP")
        self._tel = None
        self._alive = time.monotonic()
        self._lock = threading.Lock()
        self._running = False
        self._threads = []

    def start(self):
        self._alive = time.monotonic()
        self._running = True
        for target in (self._send_loop, self._recv_loop):
            t = threading.Thread(target=target, daemon=True)
            t.start()
            self._threads.append(t)

    def touch(self):
        """Called by the main loop every pass: 'I am alive'."""
        self._alive = time.monotonic()

    def set_command(self, cmd):
        with self._lock:
            self._cmd = cmd

    def latest(self):
        """Newest telemetry, or None if nothing arrived in the last `telemetry_timeout` seconds."""
        with self._lock:
            tel = self._tel
        if tel is None or time.monotonic() - tel.t > self.timeout:
            return None
        return tel

    def close(self):
        self._running = False
        for t in self._threads:
            t.join(timeout=0.5)
        with self._lock:
            stop = Command(self._cmd.seq + 1, "STOP")
        for _ in range(3):                                  # make sure the car hears STOP
            try:
                self.sock.sendto(stop.encode(), self.addr)
            except OSError:
                break
            time.sleep(0.02)
        self.sock.close()

    def _send_loop(self):
        while self._running:
            with self._lock:
                cmd = self._cmd
            if time.monotonic() - self._alive > self.watchdog:
                cmd = Command(cmd.seq, "STOP")              # main loop frozen: never keep driving
            try:
                self.sock.sendto(cmd.encode(), self.addr)
            except OSError:
                pass
            time.sleep(self.period)

    def _recv_loop(self):
        while self._running:
            try:
                data, _ = self.sock.recvfrom(256)
            except socket.timeout:
                continue
            except ConnectionResetError:
                continue               # Windows: an earlier packet hit a closed port (ESP32 not ready yet)
            except OSError:
                return
            tel = parse_telemetry(data, time.monotonic())
            if tel is not None:
                with self._lock:
                    self._tel = tel


class DryRunLink:
    def __init__(self):
        self._cmd = Command(0, "STOP")

    def start(self):
        print("[dry-run] no ESP32 - commands are only printed")

    def touch(self):
        pass

    def set_command(self, cmd):
        if cmd.verb != self._cmd.verb or (cmd.verb == "STOP") != (self._cmd.verb == "STOP"):
            print("[dry-run] ->", cmd.encode().decode())
        self._cmd = cmd

    def latest(self):
        now = time.monotonic()
        return Telemetry(None, None, None, False, True, self._cmd.seq, now)

    def close(self):
        pass
