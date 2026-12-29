#!/usr/bin/env python3
"""Stationary LiDAR scan-match validation harness.

Stop nexus4-touch first (it owns /dev/ttyUSB0), restart after:

    sudo systemctl stop nexus4-touch
    python3 pi/scanmatch_check.py --x X --y Y --theta-deg D [--lidar-offset-deg DEG]
    sudo systemctl start nexus4-touch

Live mode reads one LiDAR scan at the tape-measured pose (--x/--y in
metres, --theta-deg in degrees), runs nav_core.match_pose against the
uninflated match grid from tour_map.json, and prints the correction the
matcher would apply (or NO MATCH when the gates reject). It is a
diagnostic only: live mode always exits 0, except 2 when the LiDAR
cannot be opened.

--selftest needs no hardware: it raycasts a synthetic scan from a known
true pose, perturbs the estimate, and exits 0 iff the matcher recovers
the truth within 0.15 m / 0.05 rad.
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import time

# Make local imports work when run from repo root or pi/ directory.
THIS_DIR = os.path.dirname(os.path.abspath(__file__))
if THIS_DIR not in sys.path:
    sys.path.insert(0, THIS_DIR)

from nav_core import LidarScan, Pose, match_pose, normalize_angle
from simulator import SimulatorMap
from tour_gui import build_match_grid, load_config


def _match_kwargs(cfg: dict) -> dict:
    """match_pose kwargs from navigation.scan_match, mirroring the
    whitelist in tour_gui.TourNavigator.__init__ (Task 3): max_range
    resolves scan_match.max_range -> grid.lidar_max_range_m -> 8.0.
    """
    sm = cfg.get("navigation", {}).get("scan_match", {}) or {}
    if not isinstance(sm, dict):
        sm = {}
    return {
        "max_range": float(
            sm.get("max_range", cfg.get("grid", {}).get("lidar_max_range_m", 8.0))
        ),
        "search_xy_m": float(sm.get("search_xy_m", 0.3)),
        "search_theta_rad": float(sm.get("search_theta_rad", 0.12)),
        "xy_step_m": float(sm.get("xy_step_m", 0.1)),
        "theta_step_rad": float(sm.get("theta_step_rad", 0.04)),
        "min_hit_frac": float(sm.get("min_hit_frac", 0.35)),
        "min_improve": float(sm.get("min_improve", 0.10)),
        "min_margin": float(sm.get("min_margin", 0.05)),
    }


def _print_result(before: Pose, corrected: Pose, info: dict | None, kwargs: dict) -> None:
    if info is None:
        print("NO MATCH (gates rejected)")
        return
    print(
        f"before=({before.x:.2f},{before.y:.2f},{math.degrees(normalize_angle(before.theta)):.2f}) "
        f"after=({corrected.x:.2f},{corrected.y:.2f},{math.degrees(normalize_angle(corrected.theta)):.2f}) "
        f"dx={info['dx']:+.2f} dy={info['dy']:+.2f} "
        f"dth_deg={math.degrees(info['dtheta']):+.2f} "
        f"score {info['score_before']:.3f}->{info['score_after']:.3f} n={info['n_points']}"
    )
    if abs(info["dtheta"]) >= kwargs["search_theta_rad"] - 1e-9:
        print(
            f"EDGE WARNING: dtheta={math.degrees(info['dtheta']):+.2f} deg sits at the "
            f"search_theta edge (+/-{math.degrees(kwargs['search_theta_rad']):.2f} deg); "
            "accepted edge corrections are intended, but this is the live signal "
            "for a LiDAR mounting offset - measure/set angle_offset_deg"
        )


def _synthetic_room_cfg() -> dict:
    """Task 1 synthetic room (same rects as test_scan_match.room_cfg)."""
    return {
        "grid": {"width_m": 10, "height_m": 8, "resolution_m": 0.1},
        "known_obstacles": [
            {"name": "bottom_wall", "x1": 0, "y1": 0, "x2": 10, "y2": 0.3},
            {"name": "top_wall", "x1": 0, "y1": 7.7, "x2": 10, "y2": 8.0},
            {"name": "left_wall", "x1": 0, "y1": 0, "x2": 0.3, "y2": 8},
            {"name": "right_wall", "x1": 9.7, "y1": 0, "x2": 10, "y2": 8},
            {"name": "interior", "x1": 4, "y1": 3.5, "x2": 6, "y2": 3.8},
        ],
    }


def run_selftest() -> int:
    cfg = _synthetic_room_cfg()
    grid = build_match_grid(cfg)
    kwargs = _match_kwargs(cfg)
    max_range = kwargs["max_range"]

    true_pose = Pose(3.0, 4.0, math.radians(30.0))
    # Task 1's perturbation is +0.08 rad (~+4.6 deg); use that exact value -
    # at radians(4.6) the margin gate rejects (see task-5 report).
    estimate = Pose(
        true_pose.x + 0.25,
        true_pose.y - 0.2,
        true_pose.theta + 0.08,
    )

    sim_map = SimulatorMap(cfg)
    readings = []
    for i in range(120):
        angle_rel = -math.pi + i * math.radians(3)
        dist = sim_map.raycast(
            true_pose.x, true_pose.y, true_pose.theta + angle_rel, max_range
        )
        readings.append((angle_rel, dist, dist < max_range))
    scan = LidarScan(readings)

    corrected, info = match_pose(grid, estimate, scan, **kwargs)
    _print_result(estimate, corrected, info, kwargs)
    if info is None:
        return 1
    err_xy = math.hypot(corrected.x - true_pose.x, corrected.y - true_pose.y)
    err_theta = abs(normalize_angle(corrected.theta - true_pose.theta))
    return 0 if err_xy <= 0.15 and err_theta <= 0.05 else 1


def run_live(args: argparse.Namespace) -> int:
    from lidar_c1 import DEFAULT_PORT, RPLidarC1, find_lidar_port

    print(
        "NOTE: stop nexus4-touch first (it owns /dev/ttyUSB0); "
        "restart it after this run.",
        flush=True,
    )
    cfg = load_config()
    grid = build_match_grid(cfg)
    kwargs = _match_kwargs(cfg)

    port = args.port or find_lidar_port() or DEFAULT_PORT
    lidar = None
    try:
        lidar = RPLidarC1(port, angle_offset_deg=args.lidar_offset_deg)
        lidar.start()
    except Exception as e:
        print(f"failed to open LiDAR on {port}: {e}", file=sys.stderr)
        if lidar is not None:
            try:
                lidar.stop()
            except Exception:
                pass
        return 2

    try:
        # Wait for the first non-empty scan (~2 s once spinning; poll
        # latest_scan() like calibrate_lidar.py's driver check).
        deadline = time.monotonic() + 10.0
        scan = lidar.latest_scan()
        while not scan.readings and time.monotonic() < deadline:
            time.sleep(0.05)
            scan = lidar.latest_scan()
    finally:
        try:
            lidar.stop()
        except Exception:
            pass

    tape_pose = Pose(args.x, args.y, math.radians(args.theta_deg))
    corrected, info = match_pose(grid, tape_pose, scan, **kwargs)
    _print_result(tape_pose, corrected, info, kwargs)
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="LiDAR scan-match validation harness")
    parser.add_argument("--x", type=float, default=None, help="tape pose x (m), live mode")
    parser.add_argument("--y", type=float, default=None, help="tape pose y (m), live mode")
    parser.add_argument(
        "--theta-deg", type=float, default=None, help="tape pose heading (deg), live mode"
    )
    parser.add_argument("--port", default=None, help="LiDAR serial port (auto-detected)")
    parser.add_argument(
        "--lidar-offset-deg",
        type=float,
        default=0.0,
        help="LiDAR angle offset / mounting offset (deg)",
    )
    parser.add_argument(
        "--selftest", action="store_true", help="synthetic self-test, no hardware"
    )
    args = parser.parse_args(argv)

    if args.selftest:
        return run_selftest()
    if args.x is None or args.y is None or args.theta_deg is None:
        parser.error("--x, --y and --theta-deg are required in live mode")
    return run_live(args)


if __name__ == "__main__":
    raise SystemExit(main())
