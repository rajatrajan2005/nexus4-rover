"""Serial link from the Raspberry Pi (brain) to the ESP32 (motor controller).

Wiring (ESP32 Mode 1, labeled TX/RX pins):
        Pi GPIO14 (TXD) -> ESP32 RX
        Pi GPIO15 (RXD) <- ESP32 TX
        Pi GND          <-> ESP32 GND

Enable UART with `sudo raspi-config` -> Interface Options -> Serial Port
(login shell: NO, hardware: YES), then reboot. /dev/serial0 is the right
device on Pi 3/4/5 regardless of which physical UART backs it.
"""

from __future__ import annotations

import queue
import threading
import time
from typing import Optional

import serial


class RoverLink:
    """Line-based ASCII protocol over UART at 115200 baud."""

    def __init__(self, port: str = "/dev/serial0", baudrate: int = 115200, timeout: float = 0.2):
        self.ser = serial.Serial(port, baudrate, timeout=timeout)
        self.ser.reset_input_buffer()
        self._rx_queue: queue.Queue[str] = queue.Queue()
        self._stop = threading.Event()
        self._reader = threading.Thread(target=self._read_loop, name="rover-uart-reader", daemon=True)
        self._reader.start()

    def _read_loop(self) -> None:
        while not self._stop.is_set():
            try:
                raw = self.ser.readline()
            except serial.SerialException:
                break
            if not raw:
                continue
            line = raw.decode("utf-8", errors="replace").strip()
            if line:
                self._rx_queue.put(line)

    # ---------- low level ----------

    def send(self, cmd: str) -> None:
        """Send one command line to the ESP32."""
        self.ser.write((cmd.strip() + "\n").encode("utf-8"))
        self.ser.flush()

    def read_line(self, timeout: float = 1.0) -> Optional[str]:
        """Wait for the next line from the ESP32, or None on timeout."""
        try:
            return self._rx_queue.get(timeout=timeout)
        except queue.Empty:
            return None

    def request(self, cmd: str, expect_prefix: str, timeout: float = 1.0) -> Optional[str]:
        """Send a command and wait for a reply starting with expect_prefix."""
        self.send(cmd)
        deadline = time.monotonic() + timeout
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            line = self.read_line(timeout=remaining)
            if line is None:
                return None
            if line.startswith(expect_prefix):
                return line
            # Ignore/forward unsolicited EVENT lines while waiting

    # ---------- rover commands ----------

    def wait_ready(self, timeout: float = 5.0) -> bool:
        """Wait for EVT:ESP32_READY (ignores boot noise on UART0)."""
        deadline = time.monotonic() + timeout
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return False
            line = self.read_line(timeout=remaining)
            if line == "EVT:ESP32_READY":
                return True

    def ping(self) -> bool:
        return self.request("PING", "PONG", timeout=0.5) == "PONG"

    def status(self) -> Optional[str]:
        return self.request("STATUS", "STATUS:", timeout=1.0)

    def set_motors(self, left: int, right: int) -> Optional[str]:
        """Set wheel speeds in -255..255. Negative = reverse."""
        if not (-255 <= left <= 255 and -255 <= right <= 255):
            raise ValueError("motor speeds must be in -255..255")
        return self.request(f"MOTOR:{left}:{right}", ("OK:", "ERR:"), timeout=0.5)

    def stop(self) -> Optional[str]:
        """Stop both motors immediately."""
        return self.request("STOP", ("OK:", "ERR:"), timeout=0.5)

    def drive(self, left: int, right: int, duration_s: float) -> None:
        """Drive for duration_s, then always stop (even if interrupted)."""
        try:
            self.set_motors(left, right)
            time.sleep(duration_s)
        finally:
            self.stop()

    def notify(self, text: str) -> Optional[str]:
        """Send a tour/display event string to the ESP32 (no colon/newlines)."""
        clean = text.replace(":", "_").replace("\n", " ").strip()
        return self.request(f"EVENT:{clean}", ("OK:", "ERR:"), timeout=0.5)

    # ---------- lifecycle ----------

    def close(self) -> None:
        if self.ser.is_open:
            try:
                self.stop()  # never leave the rover moving
            except Exception:
                pass
        self._stop.set()
        self._reader.join(timeout=0.5)
        self.ser.close()

    def __enter__(self) -> "RoverLink":
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()


if __name__ == "__main__":
    print("Connecting to ESP32 on /dev/serial0 ...")
    with RoverLink() as rover:
        print("Waiting for ESP32:", "READY" if rover.wait_ready() else "TIMEOUT (reboot ESP32 or check wiring)")
        print("PING:", "OK" if rover.ping() else "NO REPLY (check wiring / UART)")
        print("STATUS:", rover.status())
        print("Driving forward 1s ...")
        rover.drive(120, 120, 1.0)
        print("STATUS:", rover.status())
