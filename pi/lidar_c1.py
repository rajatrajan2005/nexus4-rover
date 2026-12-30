"""Minimal pure-pyserial driver for the Slamtec RPLidar C1 on the Pi 5.

C1 specs (per Slamtec rplidar_ros / S&C series protocol v2.8):
    USB serial : /dev/ttyUSB0 (or /dev/ttyACM0), 460800 baud, 8N1
    START_SCAN : 0xA5 0x20  (standard scan, 5-byte response nodes)
    STOP       : 0xA5 0x25
    RESET      : 0xA5 0x40
    C1 node (S&C protocol v2.8):
          [b0]: bits 7..2 = quality S, bits 1..0 = C (01/10 valid node)
          [b1,b2]: angle_deg = ((b1>>1) | (b2<<7)) / 64
          [b3,b4]: distance_mm = (b3 | (b4<<8)) / 4
          New revolution detected from angle wrap (see _read_loop).

No Slamtec SDK or ROS needed — only pyserial. Returns points in radians and
metres, ready for nav_core.OccupancyGrid / Navigator.
"""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass, field
from typing import Iterator

import serial

DEFAULT_PORT = "/dev/ttyUSB0"
C1_BAUD = 460800
SYNC_BYTE = 0xA5
START_SCAN_CMD = b"\xa5\x20"
STOP_CMD = b"\xa5\x25"
RESET_CMD = b"\xa5\x40"
DESCRIPTOR_LEN = 7  # A5 5A + 4-byte length + checksum


@dataclass
class LidarScan:
    """One revolution (or partial sweep) of (angle_rad, distance_m, valid).

    Field name `readings` matches nav_core.LidarScan so scans can be passed
    directly into OccupancyGrid / PurePursuit / Navigator.
    """

    readings: list[tuple[float, float, bool]] = field(default_factory=list)
    timestamp: float = field(default_factory=time.monotonic)

    @classmethod
    def from_points(cls, points: list[tuple[float, float, bool]]) -> "LidarScan":
        return cls(list(points))

    def __iter__(self) -> Iterator[tuple[float, float, bool]]:
        return iter(self.readings)

    def __len__(self) -> int:
        return len(self.readings)

    @property
    def valid_points(self) -> list[tuple[float, float]]:
        return [(a, d) for a, d, ok in self.readings if ok]


class RPLidarC1:
    def __init__(
        self,
        port: str = DEFAULT_PORT,
        baud: int = C1_BAUD,
        angle_offset_deg: float = 0.0,
        max_distance_m: float = 12.0,
    ):
        self.port = port
        self.baud = baud
        # 0 deg = C1's internal zero (confirmed by calibration: sync C=01 at ~0 deg).
        # Set angle_offset_deg to the physical mounting offset from rover forward (+x).
        self.angle_offset_deg = angle_offset_deg
        self.max_distance_m = max_distance_m
        self.ser = serial.Serial(port, baud, timeout=0.2)
        self._lock = threading.Lock()
        self._buf = bytearray()
        self._starting = True
        self._current = LidarScan()
        self._ready = LidarScan()
        self._prev_angle: float | None = None
        self._running = False
        self._thread: threading.Thread | None = None

    # ---------- protocol ----------

    def _write_cmd(self, cmd: bytes) -> None:
        self.ser.write(cmd)
        self.ser.flush()

    def reset(self) -> None:
        self._write_cmd(RESET_CMD)
        time.sleep(0.5)
        self.ser.reset_input_buffer()

    def start(self) -> None:
        self.stop_motor_only()
        self.ser.reset_input_buffer()
        self._write_cmd(START_SCAN_CMD)
        self._buf.clear()
        self._current = LidarScan()
        self._prev_angle = None
        self._starting = True
        self._running = True
        self._thread = threading.Thread(target=self._read_loop, name="rplidar-c1", daemon=True)
        self._thread.start()

    def stop_motor_only(self) -> None:
        self._write_cmd(STOP_CMD)
        time.sleep(0.1)

    def stop(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        self.stop_motor_only()
        self.ser.close()

    @staticmethod
    def _parse_node(b0: int, b1: int, b2: int, b3: int, b4: int) -> tuple[bool, float, float, bool]:
        """Return (new_scan, angle_deg, distance_mm, valid).

        C1 (S&C protocol v2.8) 5-byte node:
          b0 bits 7..2 = quality S, bits 1..0 = C (01/10 = valid node)
          b1,b2 angle_q6, b3,b4 distance_q2 (mm)
        The new-revolution boundary is detected from the angle wrap (see _read_loop).
        """
        if (b0 & 0x03) not in (1, 2):
            return False, 0.0, 0.0, False  # invalid C field — resync
        new_scan = (b0 & 0x03) == 1  # C field 01 marks first node of a revolution
        quality_ok = (b0 >> 2) > 0  # upper 6 bits are C1 quality; 0 = invalid
        angle_deg = ((b1 >> 1) | (b2 << 7)) / 64.0
        dist_mm = (b3 | (b4 << 8)) / 4.0
        return new_scan, angle_deg, dist_mm, quality_ok and dist_mm > 0.0

    def _resync(self) -> None:
        """Drop bytes until the 0xA5 0x5A response descriptor (or a sync node)."""
        buf = self._buf
        for i in range(len(buf) - 1):
            if buf[i] == 0xA5 and buf[i + 1] == 0x5A:
                if len(buf) < i + DESCRIPTOR_LEN:
                    if i:
                        del buf[:i]
                    return  # descriptor split across reads; wait for the rest
                del buf[: i + DESCRIPTOR_LEN]
                self._starting = False
                return
            # Normal-node sync checks (official SDK): b0 C field 01/10 and b1 check bit 1
            if (buf[i] & 0x03) in (1, 2) and (buf[i + 1] & 1):
                del buf[:i]
                self._starting = False
                return
        if buf and buf[-1] == 0xA5:
            del buf[:-1]  # keep a trailing sync byte that may pair with next read
        else:
            buf.clear()

    def _read_loop(self) -> None:
        while self._running:
            try:
                chunk = self.ser.read(1024)
            except serial.SerialException:
                break
            if not chunk:
                continue
            self._buf.extend(chunk)

            if self._starting:
                self._resync()
                if self._starting:
                    continue

            while len(self._buf) >= 5:
                # Normal-node sync checks (official SDK): C field 01/10 + b1 check bit
                if (self._buf[0] & 0x03) not in (1, 2) or not (self._buf[1] & 1):
                    del self._buf[0]
                    continue
                b0, b1, b2, b3, b4 = (self._buf[i] for i in range(5))
                del self._buf[:5]
                sync_node, angle_deg, dist_mm, valid = self._parse_node(b0, b1, b2, b3, b4)
                prev_angle = self._prev_angle
                self._prev_angle = angle_deg
                # Hardware C=01 sync is primary; angle-wrap is a fallback (calibration
                # confirmed both agree on all 62 revolutions in an 8 s capture).
                new_scan = sync_node or (prev_angle is not None and angle_deg < prev_angle - 180.0)
                if new_scan and len(self._current.readings) >= 20:
                    with self._lock:
                        self._ready = self._current
                    self._current = LidarScan()
                angle_rad = math.radians(angle_deg + self.angle_offset_deg) % (2 * math.pi)
                dist_m = dist_mm / 1000.0
                if not valid or dist_m > self.max_distance_m:
                    continue
                self._current.readings.append((angle_rad, dist_m, True))

    def get_scan(self, timeout_s: float = 0.5) -> LidarScan:
        """Wait for a fresh completed revolution (falls back to latest partial)."""
        deadline = time.monotonic() + timeout_s
        first_ts = self._ready.timestamp
        while time.monotonic() < deadline:
            with self._lock:
                if self._ready.timestamp > first_ts:
                    return self._ready
            time.sleep(0.01)
        with self._lock:
            return self._ready

    def latest_scan(self) -> LidarScan:
        with self._lock:
            return self._ready

    def __enter__(self) -> "RPLidarC1":
        self.start()
        return self

    def __exit__(self, exc_type: object, exc: object, tb: object) -> None:
        self.stop()


def open_lidar(port: str, **kwargs: object) -> RPLidarC1:
    """Construct and start the C1 reader, closing the serial port on failure.

    Every hardware UI must use this (or RPLidarC1.start()) before calling
    latest_scan(): an unstarted driver returns an empty scan forever.
    """
    lidar = RPLidarC1(port, **kwargs)
    try:
        lidar.start()
    except Exception:
        try:
            lidar.stop()
        except Exception:
            pass
        raise
    return lidar


def find_lidar_port() -> str | None:
    """Best-effort USB serial port discovery (RPLidar C1 uses CP210x / CH340)."""
    from serial.tools import list_ports

    ports = list(list_ports.comports())
    # Prefer the RPLidar's CP2102N adapter specifically: the ESP32's
    # CP2102 (non-N) matches the same generic heuristics, and comports
    # order follows USB enumeration, so first-match is a coin flip
    # whenever the ESP32 is USB-plugged into the Pi (verified 2026-12-30:
    # service opened the ESP32 and reported LIDAR 0).
    for p in ports:
        if "cp2102n" in (p.description or "").lower():
            return p.device
    # A plain CP2102 (non-N) present with no CP2102N means the LiDAR is
    # unplugged and the ESP32 is what's on USB — never grab it as a LiDAR.
    if any("cp2102" in (p.description or "").lower() and "cp2102n" not in (p.description or "").lower()
           for p in ports):
        return None
    for p in ports:
        vid = f"{p.vid:04x}" if p.vid is not None else "????"
        pid = f"{p.pid:04x}" if p.pid is not None else "????"
        desc = f"{p.description or ''} {p.manufacturer or ''} {vid}:{pid}".lower()
        if any(key in desc for key in ("cp210", "ch340", "silicon labs", "wch", "10c4", "1a86")):
            return p.device
    return None


if __name__ == "__main__":
    import argparse

    ap = argparse.ArgumentParser(description="Test the RPLidar C1")
    ap.add_argument("--port", default=None, help="serial port (auto-detected by default)")
    ap.add_argument("--offset", type=float, default=0.0, help="angle offset in degrees")
    ap.add_argument("--seconds", type=float, default=5.0)
    args = ap.parse_args()

    port = args.port or find_lidar_port() or DEFAULT_PORT
    print(f"Opening RPLidar C1 on {port} @ {C1_BAUD} baud ...")
    with RPLidarC1(port, angle_offset_deg=args.offset) as lidar:
        t0 = time.monotonic()
        while time.monotonic() - t0 < args.seconds:
            scan = lidar.get_scan(timeout_s=1.0)
            if scan.readings:
                dists = [d for _, d, _ in scan.readings]
                print(
                    f"scan: {len(scan):4d} pts, "
                    f"min={min(dists):.2f} m, max={max(dists):.2f} m, "
                    f"age={time.monotonic() - scan.timestamp:.2f} s"
                )
            else:
                print("waiting for first scan ...")
