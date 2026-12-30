#!/usr/bin/env python3
"""Manual drive + waypoint calibration helper for NEXUS-4 (Wi-Fi link).

Use to measure the real positions of Library / Reception / Management Office /
Exit Door before running autonomous tours:

    python3 calibrate.py                 # interactive WASD/arrow driving
    python3 calibrate.py --record 1       # save current (x,y) as destination 1

Keys: W forward, S back, A turn left, D turn right, Space stop, Q quit.
The pose shown is dead-reckoned from motor commands (no wheel encoders), so
verify it with a tape measure and edit tour_map.json directly for best accuracy.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time

from nav_core import Pose, apply_deadband
from tour_gui import load_config
from wifi_link import DEFAULT_ESP_IP, WifiRover

MAP_FILE = __import__("pathlib").Path(__file__).resolve().parent / "tour_map.json"


def drive_key(rover: WifiRover, key: str, speed: int) -> tuple[int, int]:
    if key in ("w", "up"):
        return speed, speed
    if key in ("s", "down"):
        return -speed, -speed
    if key in ("a", "left"):
        return -speed, speed
    if key in ("d", "right"):
        return speed, -speed
    return 0, 0


def update_pose(pose: Pose, left: int, right: int, dt: float, cfg: dict) -> None:
    r = cfg["robot"]
    _s = r["max_linear_speed_mps"] / max(r["max_wheel_speed"], 1)
    kL = float(r.get("left_k_mps_per_duty", _s)); kR = float(r.get("right_k_mps_per_duty", _s))
    dbL = int(r.get("deadband_left_pwm", r.get("deadband_pwm", 0)))
    dbR = int(r.get("deadband_right_pwm", r.get("deadband_pwm", 0)))
    vl, vr = apply_deadband(left, dbL) * kL, apply_deadband(right, dbR) * kR
    v, omega = 0.5 * (vl + vr), (vr - vl) / max(r["wheel_base_m"], 0.01)
    pose.x += v * math.cos(pose.theta) * dt
    pose.y += v * math.sin(pose.theta) * dt
    pose.theta += omega * dt


class ManualOdometry:
    """Integrate the currently commanded wheels over wall-clock time.

    The interactive loop blocks on stdin between key events, while WifiRover's
    keepalive keeps the last command alive. Advancing only when a key arrives
    loses all motion after the final direction key (and caps long holds), so
    every event -- including STOP, record and quit -- first integrates the
    previous command up to that instant.
    """

    def __init__(self, pose: Pose, cfg: dict):
        self.pose = pose
        self.cfg = cfg
        self.active: tuple[int, int] = (0, 0)
        self._last_t: float | None = None

    def tick(self, now: float) -> None:
        if self._last_t is None:
            self._last_t = now
            return
        dt = max(0.0, now - self._last_t)
        self._last_t = now
        if dt > 0.0 and (self.active[0] != 0 or self.active[1] != 0):
            update_pose(self.pose, self.active[0], self.active[1], dt, self.cfg)

    def set_command(self, left: int, right: int, now: float) -> None:
        self.tick(now)
        self.active = (left, right)

    def stop(self, now: float) -> None:
        self.tick(now)
        self.active = (0, 0)


def record(key: str, pose: Pose) -> None:
    cfg = load_config()
    if key not in cfg["destinations"]:
        raise SystemExit(f"Unknown destination key {key} (expected 1-4)")
    cfg["destinations"][key]["x"] = round(pose.x, 2)
    cfg["destinations"][key]["y"] = round(pose.y, 2)
    with open(MAP_FILE, "w", encoding="utf-8") as f:
        json.dump(cfg, f, indent=2)
        f.write("\n")
    print(f"Saved {key}. {cfg['destinations'][key]['name']} -> ({pose.x:.2f}, {pose.y:.2f})")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default=DEFAULT_ESP_IP)
    ap.add_argument("--speed", type=int, default=90)
    ap.add_argument("--record", choices=["1", "2", "3", "4"])
    ap.add_argument("--x", type=float, default=None)
    ap.add_argument("--y", type=float, default=None)
    args = ap.parse_args()

    cfg = load_config()
    if args.record and args.x is not None and args.y is not None:
        p = Pose(args.x, args.y)
        record(args.record, p)
        return

    rover = WifiRover(host=args.host)
    pose = Pose(**cfg["start_pose"])
    odo = ManualOdometry(pose, cfg)
    print(f"Connected to {args.host}: {rover.health()}")
    print("WASD / arrows to drive, Space stop, 1-4 record waypoint, Q quit")

    import termios
    import tty

    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        while True:
            ch = sys.stdin.read(1).lower()
            now = time.monotonic()
            odo.tick(now)
            if ch in ("q", "\x03"):
                break
            if ch in ("1", "2", "3", "4"):
                record(ch, odo.pose)
                continue
            if ch == " ":
                rover.stop()
                odo.stop(now)
                continue
            names = {"w": "up", "s": "down", "a": "left", "d": "right",
                     "\x1b": "arrow", "[": "arrow"}
            if ch in names and ch != "q":
                # Arrow keys emit ESC [ A/B/C/D; read the rest when ESC arrives
                if ch == "\x1b":
                    seq = sys.stdin.read(2)
                    ch = {"A": "w", "B": "s", "C": "d", "D": "a"}.get(seq[-1], "")
                lr = drive_key(rover, ch, args.speed)
                if lr != (0, 0):
                    rover.set_motors(*lr)
                    odo.set_command(*lr, now)
                    print(f"\r({odo.pose.x:.2f}, {odo.pose.y:.2f}, {math.degrees(odo.pose.theta):.0f}°)  ", end="", flush=True)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        rover.stop()
        rover.close()
        print()


if __name__ == "__main__":
    main()
