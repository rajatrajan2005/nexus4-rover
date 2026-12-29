"""Python driver for the Pi side of NEXUS-4 motor firmware (esp32/nexus_motor.ino).

Your ESP32 firmware expects lines of the form:
    "<left> <right>\\n"     # each -255..255, e.g. "120 120\\n"

Wiring (firmware uses Serial2 on ESP32 GPIO16=RX, GPIO17=TX):
    Pi GPIO14 (TXD) -> ESP32 GPIO16 (RX)
    Pi GPIO15 (RXD) <- ESP32 GPIO17 (TX)   # optional: firmware never transmits
    Pi GND          <-> ESP32 GND          # any Pi GND pin

Important: nexus_motor.ino has a 500 ms watchdog, so while the rover is moving
we must repeat the last command every ~100 ms. This driver does that in a
background keepalive thread, so your tour logic can just call set_motors() and
carry on doing other work (speech, sensors, navigation).
"""

from __future__ import annotations

import threading
import time

import serial


class NexusRover:
    """Control the NEXUS-4 rover over UART at 115200 baud (one-way commands)."""

    def __init__(
        self,
        port: str = "/dev/serial0",
        baudrate: int = 115200,
        keepalive_s: float = 0.1,  # must be well under the ESP32's 0.5 s watchdog
    ):
        self.ser = serial.Serial(port, baudrate, timeout=0.1)
        self.ser.reset_input_buffer()
        self.keepalive_s = keepalive_s
        self._lock = threading.Lock()
        self._last: tuple[int, int] | None = None
        self._stop = threading.Event()
        self._keepalive = threading.Thread(target=self._keepalive_loop, name="nexus-keepalive", daemon=True)
        self._drain = threading.Thread(target=self._drain_loop, name="nexus-rx-drain", daemon=True)
        self._keepalive.start()
        self._drain.start()

    def _write(self, left: int, right: int) -> None:
        self.ser.write(f"{left} {right}\n".encode("ascii"))
        self.ser.flush()

    def _keepalive_loop(self) -> None:
        while not self._stop.wait(self.keepalive_s):
            with self._lock:
                cmd = self._last
            if cmd is not None:
                try:
                    self._write(*cmd)
                except serial.SerialException:
                    break

    def _drain_loop(self) -> None:
        """Discard any boot text/garbage coming from the ESP32's TX pin."""
        while not self._stop.is_set():
            try:
                self.ser.read(64)
            except serial.SerialException:
                break

    # ---------- rover commands ----------

    def set_motors(self, left: int, right: int) -> None:
        """Set wheel speeds in -255..255 (negative = reverse). Keeps them alive."""
        if not (-255 <= left <= 255 and -255 <= right <= 255):
            raise ValueError("motor speeds must be in -255..255")
        with self._lock:
            self._last = (left, right)
            self._write(left, right)

    def stop(self) -> None:
        """Stop both motors and cancel keepalive."""
        with self._lock:
            self._last = None
            self._write(0, 0)
            self._write(0, 0)  # second line for robustness

    def drive(self, left: int, right: int, duration_s: float) -> None:
        """Drive for duration_s, then always stop (even on error/Ctrl-C)."""
        try:
            self.set_motors(left, right)
            time.sleep(duration_s)
        finally:
            self.stop()

    # ---------- lifecycle ----------

    def close(self) -> None:
        self._stop.set()
        self._keepalive.join(timeout=0.5)
        self._drain.join(timeout=0.5)
        try:
            self.stop()
        except Exception:
            pass
        self.ser.close()

    def __enter__(self) -> "NexusRover":
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()


if __name__ == "__main__":
    print("Connecting to NEXUS-4 on /dev/serial0 ...")
    with NexusRover() as rover:
        print("Forward 1s ...")
        rover.drive(120, 120, 1.0)
        print("Turn right 0.5s ...")
        rover.drive(120, -120, 0.5)
        print("Stopped.")
