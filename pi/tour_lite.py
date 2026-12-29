#!/usr/bin/env python3
"""NEXUS-4 terminal tour menu for Raspberry Pi OS Lite (headless / over SSH).

No desktop, X server, or browser needed:
    python3 tour_lite.py            # on the Pi or over SSH
    python3 tour_lite.py --simulate # test on any machine without hardware
"""

from __future__ import annotations

import argparse
import time

from lidar_c1 import RPLidarC1, find_lidar_port
from tour_gui import SimHardware, TourNavigator, load_config
from wifi_link import DEFAULT_ESP_IP, WifiRover


def wait_arrival(nav: TourNavigator) -> None:
    last = ""
    while nav._thread and nav._thread.is_alive():
        s = nav.snapshot()
        line = f"  {s['state']} | {s['destination']} | {s['detail']} | link={s['link']} pts={s['lidar_pts']}"
        if line != last:
            print(line, flush=True)
            last = line
        time.sleep(0.5)
    print("  ->", nav.snapshot()["detail"], flush=True)


def main() -> None:
    ap = argparse.ArgumentParser(description="NEXUS-4 terminal tour menu (Pi OS Lite)")
    ap.add_argument("--simulate", action="store_true")
    ap.add_argument("--host", default=DEFAULT_ESP_IP)
    ap.add_argument("--lidar-port", default=None)
    args = ap.parse_args()

    cfg = load_config()
    if args.simulate:
        hw = SimHardware(cfg)
        rover, lidar = hw, hw
    else:
        rover = WifiRover(host=args.host)
        port = args.lidar_port or find_lidar_port() or "/dev/ttyUSB0"
        lidar = RPLidarC1(port)

    nav = TourNavigator(cfg, rover, lidar)
    try:
        while True:
            print("\n" + "=" * 56)
            print("  NEXUS-4 COLLEGE TOUR GUIDE")
            print("=" * 56)
            for k, v in sorted(cfg["destinations"].items()):
                print(f"  {k}. {v['name']}")
            print("-" * 56)
            choice = input("  Select 1-4, [s]top, [e]-stop, [r]eset pose, [q]uit: ").strip().lower()
            if choice in cfg["destinations"]:
                if hasattr(rover, "clear_estop"):
                    try:
                        rover.clear_estop()
                    except Exception:
                        pass
                nav.start(choice)
                wait_arrival(nav)
            elif choice in ("s", "stop"):
                nav.cancel("Stopped")
            elif choice in ("e", "estop"):
                try:
                    if hasattr(rover, "estop"):
                        rover.estop()
                except Exception as exc:
                    print("  E-STOP warning:", exc)
                nav.cancel("EMERGENCY STOP")
            elif choice in ("r", "reset"):
                nav.reset_pose()
            elif choice in ("q", "quit", ""):
                break
            else:
                print("  Invalid selection")
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        nav.cancel("Shutting down")
        try:
            lidar.stop()
        except Exception:
            pass
        rover.close()
        print("\nStopped safely.")


if __name__ == "__main__":
    main()
