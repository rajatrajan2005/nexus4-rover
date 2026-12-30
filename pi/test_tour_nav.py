#!/usr/bin/env python3
"""Headless end-to-end test of the GUI's navigation stack (TourNavigator + SimHardware)."""
from __future__ import annotations

import copy
import time

from nav_core import Pose
from tour_gui import SimHardware, TourNavigator, load_config


def main() -> int:
    cfg = copy.deepcopy(load_config())
    # Calibrated cruise (0.19 m/s) makes long routes take ~85 s of sim
    # time; run the sim control loop at 100 Hz so wall time stays short.
    cfg["navigation"]["control_hz"] = 100
    hw = SimHardware(cfg)
    ok = True
    for key, dest in sorted(cfg["destinations"].items()):
        hw.pose = Pose(**cfg["start_pose"])
        nav = TourNavigator(cfg, hw, hw)
        t0 = time.monotonic()
        nav.start(key)
        while nav._thread and nav._thread.is_alive() and time.monotonic() - t0 < 120:
            time.sleep(0.05)
        if nav._thread and nav._thread.is_alive():
            nav.cancel("test timeout")
        s = nav.snapshot()
        err = ((hw.pose.x - dest["x"]) ** 2 + (hw.pose.y - dest["y"]) ** 2) ** 0.5
        passed = s["state"] == "arrived" or err <= cfg["navigation"]["goal_tolerance_m"] + 0.1
        print(
            f"{'PASS' if passed else 'FAIL'}  {key}. {dest['name']:18s} "
            f"state={s['state']:8s} err={err:.2f}m  {s['detail']}",
            flush=True,
        )
        ok = ok and passed
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
