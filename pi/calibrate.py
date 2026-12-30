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
    print(f"Connected to {args.host}: {rover.health()}")
    print("WASD / arrows to drive, Space stop, 1-4 record waypoint, Q quit")

    import termios
    import tty

    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    last_t = time.monotonic()
    try:
        tty.setraw(fd)
        while True:
            ch = sys.stdin.read(1).lower()
            now = time.monotonic()
            dt = min(now - last_t, 0.3)
            last_t = now
            if ch in ("q", "\x03"):
                break
            if ch in ("1", "2", "3", "4"):
                record(ch, pose)
                continue
            if ch == " ":
                rover.stop()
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
                    update_pose(pose, *lr, 0.1, cfg)
                    print(f"\r({pose.x:.2f}, {pose.y:.2f}, {math.degrees(pose.theta):.0f}°)  ", end="", flush=True)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        rover.stop()
        rover.close()
        print()


if __name__ == "__main__":
    main()
