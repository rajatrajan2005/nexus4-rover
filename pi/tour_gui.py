#!/usr/bin/env python3
"""NEXUS-4 touchscreen tour menu + autonomous navigation (Pi 5).

Displays four large destination buttons:
    1. Library          2. Reception
    3. Management Office 4. Exit Door
plus a persistent E-STOP. Selecting a destination starts A* path planning on a
LiDAR-updated occupancy grid and drives the ESP32 over the Pi's Wi-Fi AP.

Hardware:
    - RPLidar C1 on /dev/ttyUSB0 (460800 baud)
    - ESP32 at 192.168.50.2 (esp32/nexus_wifi/nexus_wifi.ino)
    - Pi AP "NEXUS-4-PI" (pi/setup_ap.sh)

Test without hardware:
    python3 tour_gui.py --simulate
"""

from __future__ import annotations

import argparse
import json
import math
import os
import threading
import time
from pathlib import Path

try:  # tkinter is absent on Raspberry Pi OS Lite — the web/terminal UIs don't need it
    import tkinter as tk
except ImportError:
    tk = None
from typing import Any

import nav_core
from lidar_c1 import RPLidarC1, find_lidar_port, open_lidar
from nav_core import LidarScan, OccupancyGrid, Pose, PurePursuit, apply_deadband, astar, match_pose, wheel_speed_from_pwm
from wifi_link import DEFAULT_ESP_IP, WifiRover
from ride_recorder import NullRideRecorder, RideRecorder, default_rides_dir

HERE = Path(__file__).resolve().parent
MAP_FILE = HERE / "tour_map.json"

# ---------------------------------------------------------------------------
# Map / grid setup
# ---------------------------------------------------------------------------


def load_config(path: Path = MAP_FILE) -> dict[str, Any]:
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


def build_grid(cfg: dict[str, Any]) -> OccupancyGrid:
    g = cfg["grid"]
    grid = OccupancyGrid(g["width_m"], g["height_m"], g["resolution_m"])
    for rect in cfg.get("known_obstacles", []):
        mark_rectangle(grid, rect["x1"], rect["y1"], rect["x2"], rect["y2"])
    grid.inflate(g.get("inflation_m", 0.35))
    return grid


def build_match_grid(cfg: dict[str, Any]) -> OccupancyGrid:
    """Uninflated scoring grid for scan matching (same rects as build_grid)."""
    g = cfg["grid"]
    grid = OccupancyGrid(g["width_m"], g["height_m"], g["resolution_m"])
    for rect in cfg.get("known_obstacles", []):
        mark_rectangle(grid, rect["x1"], rect["y1"], rect["x2"], rect["y2"])
    return grid


def mark_rectangle(grid: OccupancyGrid, x1: float, y1: float, x2: float, y2: float) -> None:
    c1 = grid.world_to_cell(min(x1, x2), min(y1, y2))
    c2 = grid.world_to_cell(max(x1, x2), max(y1, y2))
    for cy in range(c1[1], c2[1] + 1):
        for cx in range(c1[0], c2[0] + 1):
            grid.mark_obstacle_cell(cx, cy)


def _scan_match_enabled(value: Any) -> bool:
    """True only for boolean True or int 1; strings/None/etc. are disabled."""
    return value is True or (type(value) is int and value == 1)


def _wheel_sync_verified(cfg: dict[str, Any]) -> bool:
    """True only if robot.wheel_sync_verified is boolean True or int 1.

    Fail-safe gate (same strict parsing as _scan_match_enabled): the
    firmware drives two motors per BTS7960 channel, so one reversed
    motor lead makes a wheel fight its pair and no software trim can
    fix it. A real rover must not start a tour until a lifted
    wheel_sync_test.py run has passed and this flag is set in
    tour_map.json (robot.wheel_sync_verified). Missing/anything else
    means NOT verified. SimHardware is exempt (no physical wheels)."""
    robot = cfg.get("robot", {}) if isinstance(cfg, dict) else {}
    if not isinstance(robot, dict):
        robot = {}
    return _scan_match_enabled(robot.get("wheel_sync_verified", False))


def _finite_float_or_default(value: Any, default: float) -> float:
    """float(value) iff value is a finite non-bool int/float, else default."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return float(default)
    number = float(value)
    return number if math.isfinite(number) else float(default)


def _checked_float(
    value: Any, default: float, *, positive: bool = False, nonnegative: bool = False
) -> float:
    number = _finite_float_or_default(value, default)
    if positive and not number > 0:
        return float(default)
    if nonnegative and not number >= 0:
        return float(default)
    return number


def parse_scan_match_cfg(cfg: dict[str, Any]) -> dict[str, Any]:
    """Strict, fail-safe parser for navigation.scan_match (shared parser).

    Hand-edited values never raise: enabled is True only for boolean True
    or int 1, numerics must be finite non-bool int/float, steps must be
    > 0 and search/period >= 0; any invalid value falls back to that
    key's spec default. max_range precedence is preserved:
    scan_match.max_range -> grid.lidar_max_range_m -> 8.0 (an invalid
    value at one level falls through to the next level's default).
    """
    if not isinstance(cfg, dict):
        cfg = {}
    navigation = cfg.get("navigation", {})
    if not isinstance(navigation, dict):
        navigation = {}
    sm = navigation.get("scan_match", {})
    if not isinstance(sm, dict):
        sm = {}
    grid_cfg = cfg.get("grid", {})
    if not isinstance(grid_cfg, dict):
        grid_cfg = {}
    grid_max_range = _finite_float_or_default(grid_cfg.get("lidar_max_range_m"), 8.0)
    return {
        "enabled": _scan_match_enabled(sm.get("enabled", False)),
        "period_s": _checked_float(sm.get("period_s"), 1.0, nonnegative=True),
        "max_range": _finite_float_or_default(sm.get("max_range"), grid_max_range),
        "search_xy_m": _checked_float(sm.get("search_xy_m"), 0.3, nonnegative=True),
        "search_theta_rad": _checked_float(
            sm.get("search_theta_rad"), 0.12, nonnegative=True
        ),
        "xy_step_m": _checked_float(sm.get("xy_step_m"), 0.1, positive=True),
        "theta_step_rad": _checked_float(sm.get("theta_step_rad"), 0.04, positive=True),
        "min_hit_frac": _finite_float_or_default(sm.get("min_hit_frac"), 0.35),
        "min_improve": _finite_float_or_default(sm.get("min_improve"), 0.10),
        "min_margin": _finite_float_or_default(sm.get("min_margin"), 0.05),
    }


def make_controller(cfg: dict[str, Any]) -> PurePursuit:
    r, n = cfg["robot"], cfg["navigation"]
    return PurePursuit(
        wheel_base_m=r["wheel_base_m"],
        wheel_diameter_m=r["wheel_diameter_m"],
        motor_to_front_body_m=float(r.get("motor_to_front_body_m", 0.04)),
        max_pwm=r["max_wheel_speed"],
        max_linear_speed_mps=r["max_linear_speed_mps"],
        cruise_speed_mps=r["cruise_speed_mps"],
        slow_speed_mps=r["slow_speed_mps"],
        lookahead_m=n["lookahead_m"],
        goal_tolerance_m=n["goal_tolerance_m"],
        heading_slowdown_rad=n["heading_slowdown_rad"],
        obstacle_stop_distance_m=n["obstacle_stop_distance_m"],
        obstacle_slow_distance_m=n["obstacle_slow_distance_m"],
        deadband_pwm=int(r.get("deadband_pwm", 0)),
        left_k_mps_per_duty=r.get("left_k_mps_per_duty"),
        right_k_mps_per_duty=r.get("right_k_mps_per_duty"),
        left_reverse_k_mps_per_duty=r.get("left_reverse_k_mps_per_duty"),
        right_reverse_k_mps_per_duty=r.get("right_reverse_k_mps_per_duty"),
        reverse_speed_factor=float(r.get("reverse_speed_factor", 1.0)),
        deadband_left_pwm=r.get("deadband_left_pwm"),
        deadband_right_pwm=r.get("deadband_right_pwm"),
    )


# ---------------------------------------------------------------------------
# Synthetic LiDAR / rover for --simulate (also usable as a test harness)
# ---------------------------------------------------------------------------


class SimHardware:
    """Raycasting LiDAR + differential-drive kinematics against the known map."""

    def __init__(self, cfg: dict[str, Any]):
        self.cfg = cfg
        self.obstacles = [
            (r["x1"], r["y1"], r["x2"], r["y2"]) for r in cfg.get("known_obstacles", [])
        ]
        self.pose = Pose(**cfg["start_pose"])
        self.max_range = 8.0
        self.n_rays = 180

    def _ray_hit(self, ox: float, oy: float, angle: float) -> float:
        dx, dy = math.cos(angle), math.sin(angle)
        best = self.max_range
        g = self.cfg["grid"]
        for x1, y1, x2, y2 in self.obstacles:
            # Slab intersection with rectangle
            tmin, tmax = 0.0, best
            for o, d, lo, hi in ((ox, dx, x1, x2), (oy, dy, y1, y2)):
                if abs(d) < 1e-9:
                    if o < lo or o > hi:
                        tmin = float("inf")
                        break
                else:
                    t1, t2 = (lo - o) / d, (hi - o) / d
                    if t1 > t2:
                        t1, t2 = t2, t1
                    tmin = max(tmin, t1)
                    tmax = min(tmax, t2)
            if tmin <= tmax and 0.0 <= tmin < best:
                best = tmin
        best = min(best, -ox / dx if dx < -1e-9 else best)
        best = min(best, -oy / dy if dy < -1e-9 else best)
        best = min(best, (g["width_m"] - ox) / dx if dx > 1e-9 else best)
        best = min(best, (g["height_m"] - oy) / dy if dy > 1e-9 else best)
        return best

    def get_scan(self, timeout_s: float = 0.2) -> LidarScan:
        readings = []
        for i in range(self.n_rays):
            a_rel = 2.0 * math.pi * i / self.n_rays - math.pi
            dist = self._ray_hit(self.pose.x, self.pose.y, self.pose.theta + a_rel)
            readings.append((a_rel, dist, dist < self.max_range - 0.01))
        return LidarScan(readings)

    def latest_scan(self) -> LidarScan:
        return self.get_scan()

    def set_motors(self, left: int, right: int, dt: float | None = None) -> None:
        r = self.cfg["robot"]
        if dt is None:
            dt = 1.0 / self.cfg["navigation"]["control_hz"]
        vl = wheel_speed_from_pwm(left, "L", r)
        vr = wheel_speed_from_pwm(right, "R", r)
        v = 0.5 * (vl + vr)
        omega = (vr - vl) / max(r["wheel_base_m"], 0.01)
        self.pose.x += v * math.cos(self.pose.theta) * dt
        self.pose.y += v * math.sin(self.pose.theta) * dt
        self.pose.theta += omega * dt

    def stop(self) -> None:
        pass

    def close(self) -> None:
        pass

    def health(self) -> dict[str, Any]:
        return {"ok": True, "wifi": "SIM", "s": "RUN"}

    @property
    def connected(self) -> bool:
        return True


# ---------------------------------------------------------------------------
# Navigation controller (shared by real hardware and simulator)
# ---------------------------------------------------------------------------


class TourNavigator:
    def __init__(self, cfg: dict[str, Any], rover: Any, lidar: Any, recorder: Any = None):
        self.cfg = cfg
        self.rover = rover
        self.lidar = lidar
        self.recorder = self._resolve_recorder(recorder)
        self.base_grid = build_grid(cfg)
        self.match_grid = build_match_grid(cfg)
        self.grid = self._fresh_grid()
        self.controller = make_controller(cfg)
        self.pose = Pose(**cfg["start_pose"])
        self._cancel = threading.Event()
        self._run_gen = 0  # bumped by cancel(); a superseded _run thread checks it and exits
        self._lock = threading.Lock()
        self._cmd_lock = threading.RLock()  # serializes drive commands vs cancel/start
        self._total_dist = 0.0
        self._scan_match_cfg: dict[str, Any] = parse_scan_match_cfg(cfg)
        self._last_match_t = 0.0
        self._scan_match_warned = False
        self.status: dict[str, Any] = {
            "state": "READY",
            "destination": "",
            "detail": "Choose a destination",
            "pose": (self.pose.x, self.pose.y, self.pose.theta),
            "lidar_pts": 0,
            "link": "unknown",
            "elapsed": 0.0,
            "dist_remaining": None,
            "progress": None,
            "loc_score": None,
            "loc_correction": None,
        }
        self._thread: threading.Thread | None = None

    def _resolve_recorder(self, recorder: Any) -> Any:
        """Use an injected recorder, else auto-record real Wi-Fi runs.

        SimHardware/no-host test doubles get a no-op recorder so unit tests
        never write into the user's home directory. Real hardware records
        every run to logging.rides_dir (default ~/nexus4/rides).
        """
        if recorder is not None:
            return recorder
        log_cfg = self.cfg.get("logging", {}) if isinstance(self.cfg, dict) else {}
        if not isinstance(log_cfg, dict):
            log_cfg = {}
        if log_cfg.get("enabled", True) is False:
            return NullRideRecorder()
        if isinstance(self.rover, SimHardware) or not hasattr(self.rover, "host"):
            return NullRideRecorder()
        rides_dir = log_cfg.get("rides_dir") or os.environ.get("NEXUS4_RIDES_DIR") or str(default_rides_dir())
        try:
            return RideRecorder(
                rides_dir,
                config=self.cfg,
                queue_max=int(log_cfg.get("queue_max", 512)),
                batch_size=int(log_cfg.get("batch_size", 32)),
                flush_interval_s=float(log_cfg.get("flush_interval_s", 0.25)),
                max_file_bytes=int(log_cfg.get("max_file_bytes", 5 * 1024 * 1024)),
                max_points=int(log_cfg.get("max_points", 120)),
            )
        except Exception:
            return NullRideRecorder()

    def _fresh_grid(self) -> OccupancyGrid:
        """Copy of static map; dynamic LiDAR hits are added per control tick."""
        b = self.base_grid
        g = OccupancyGrid(b.width_m, b.height_m, b.resolution)
        g._cells = [row[:] for row in b._cells]
        g._blocked = [row[:] for row in b._blocked]
        return g

    def _is_current_run(self, gen: int) -> bool:
        with self._lock:
            return gen == self._run_gen

    def cancel(self, message: str = "Stopped") -> None:
        with self._cmd_lock:
            with self._lock:
                self._run_gen += 1  # supersede any live _run thread, even if start() clears _cancel
            self._cancel.set()
            try:
                self.rover.stop()
            except Exception:
                pass
            with self._lock:
                self.status["state"] = "IDLE"
                self.status["detail"] = message
                self.status["destination"] = ""
                self.status["dist_remaining"] = None
                self.status["progress"] = None

    def _status_if_current(self, gen: int | None, **updates: Any) -> bool:
        with self._lock:
            if gen is not None and gen != self._run_gen:
                return False
            self.status.update(updates)
            return True

    def reset_pose(self) -> None:
        sp = self.cfg["start_pose"]
        with self._lock:
            self.pose = Pose(sp["x"], sp["y"], sp["theta"])
            self.status["pose"] = (self.pose.x, self.pose.y, self.pose.theta)
            self.status["detail"] = "Pose reset to start"
            if self.status.get("state") not in ("DRIVING", "BLOCKED", "AVOID"):
                self._total_dist = 0.0
                self.status["dist_remaining"] = None
                self.status["progress"] = None

    def _progress_for(self, dist_remaining: float) -> float:
        """Fraction of the initial start->goal distance covered (0.0..1.0)."""
        total = self._total_dist
        if total <= 1e-9:
            return 0.0
        return min(1.0, max(0.0, 1.0 - dist_remaining / total))

    def start(self, dest_key: str) -> None:
        # Serialize the whole cancel/clear/spawn sequence: two concurrent
        # starts (e.g. double-tap on the web UI) must not share one generation.
        with self._cmd_lock:
            dest = self.cfg["destinations"][dest_key]
            goal = (float(dest["x"]), float(dest["y"]))
            self.cancel("")
            self._cancel.clear()
            with self._lock:
                gen = self._run_gen
                total = math.hypot(goal[0] - self.pose.x, goal[1] - self.pose.y)
                self._total_dist = total
                self.status.update(
                    state="DRIVING",
                    destination=f"{dest_key}. {dest['name']}",
                    detail="Planning route ...",
                    elapsed=0.0,
                    dist_remaining=total,
                    progress=0.0,
                )
            self._thread = threading.Thread(
                target=self._run, args=(dest_key, gen), name=f"tour-{dest_key}", daemon=True
            )
            self._thread.start()

    def _update_pose(self, left: int, right: int, dt: float) -> None:
        r = self.cfg["robot"]
        vl = wheel_speed_from_pwm(left, "L", r)
        vr = wheel_speed_from_pwm(right, "R", r)
        v = 0.5 * (vl + vr)
        omega = (vr - vl) / max(r["wheel_base_m"], 0.01)
        self.pose.x += v * math.cos(self.pose.theta) * dt
        self.pose.y += v * math.sin(self.pose.theta) * dt
        self.pose.theta += omega * dt
        g = self.cfg["grid"]
        self.pose.x = min(max(self.pose.x, 0.0), g["width_m"])
        self.pose.y = min(max(self.pose.y, 0.0), g["height_m"])

    def _maybe_scan_match(self, scan: LidarScan, now: float | None = None,
                          gen: int | None = None) -> bool:
        """Correct self.pose from scan matching; True iff a correction applied.

        Runs on the _run thread only (same as _update_pose); status writes
        take self._lock. _last_match_t stamps every attempt (accepted or
        rejected by the match gates) so attempts throttle to period_s.
        """
        cfg = self._scan_match_cfg
        if not cfg.get("enabled", False):
            return False
        if isinstance(self.rover, SimHardware):
            return False
        if now is None:
            now = time.monotonic()
        if now - self._last_match_t < cfg.get("period_s", 1.0):
            return False
        self._last_match_t = now
        # Task 3's whitelist already carries max_range (scan_match.max_range
        # falling back to grid.lidar_max_range_m, default 8.0); the rest of
        # the keys map 1:1 onto match_pose kwargs.
        kwargs = {k: v for k, v in cfg.items() if k not in ("enabled", "period_s")}
        try:
            corrected, info = match_pose(self.match_grid, self.pose, scan, **kwargs)
        except ValueError as exc:
            # Safe failure is keeping the dead-reckoned pose, not aborting
            # the drive; _last_match_t was already stamped above.
            if not getattr(self, "_scan_match_warned", False):
                self._scan_match_warned = True
                print(
                    f"SCANMATCH skipped: invalid matcher parameters ({exc}); "
                    "keeping dead-reckoned pose",
                    flush=True,
                )
            return False
        if info is None:
            return False
        if gen is not None and not self._is_current_run(gen):
            return False
        self.pose = corrected
        with self._lock:
            if gen is not None and gen != self._run_gen:
                return False
            self.status["loc_score"] = info["score_after"]
            self.status["loc_correction"] = (info["dx"], info["dy"], info["dtheta"])
            self.status["pose"] = (self.pose.x, self.pose.y, self.pose.theta)
        try:
            self.recorder.log_scan_match(info, self.pose)
        except Exception:
            pass
        print(
            f"SCANMATCH dx={info['dx']:+.2f} dy={info['dy']:+.2f} "
            f"dth={info['dtheta']:+.2f} "
            f"score {info['score_before']:.2f}->{info['score_after']:.2f}",
            flush=True,
        )
        return True

    def _tick_grid(self, pose: Pose, scan: Any, max_range: float) -> OccupancyGrid:
        """Fresh static grid + this tick's scan hits, inflated once.

        The static grid is already inflated, and OccupancyGrid.inflate()
        marks its halo as OCCUPIED, so a full inflate() here would expand
        that halo a second time (0.35 m -> ~0.7 m around static geometry)
        and cost O(all occupied cells) every control tick. Inflate only
        the new scan hits instead (same approach as nav_core.Navigator).
        """
        grid = self._fresh_grid()
        if scan is not None and getattr(scan, "readings", None):
            grid.from_scan(pose, scan, max_range)
            inflation = float(self.cfg["grid"].get("inflation_m", 0.35))
            r_cells = int(math.ceil(inflation / grid.resolution))
            new_hits = [
                (cx, cy)
                for cy in range(grid.rows)
                for cx in range(grid.cols)
                if grid._cells[cy][cx] == grid.OCCUPIED
                and not self.base_grid._blocked[cy][cx]
            ]
            for cx, cy in new_hits:
                for dy in range(-r_cells, r_cells + 1):
                    for dx in range(-r_cells, r_cells + 1):
                        nx, ny = cx + dx, cy + dy
                        if not grid.in_bounds(nx, ny):
                            continue
                        if dx * dx + dy * dy <= r_cells * r_cells:
                            grid._blocked[ny][nx] = True
                            grid._cells[ny][nx] = grid.OCCUPIED
        return grid

    def _run(self, dest_key: str, gen: int | None = None) -> None:
        if gen is None:
            gen = self._run_gen
        dest = self.cfg["destinations"][dest_key]
        goal = (float(dest["x"]), float(dest["y"]))
        hz = float(self.cfg["navigation"]["control_hz"])
        period = 1.0 / hz
        max_range = float(self.cfg["grid"].get("lidar_max_range_m", 8.0))
        start_t = time.monotonic()
        prev_tick = start_t
        timeout_s = 300.0  # calibrated cruise 0.10 m/s: 15 m routes need ~170 s
        rec = self.recorder
        log_cfg = self.cfg.get("logging", {}) if isinstance(self.cfg, dict) else {}
        scan_log_period = float(log_cfg.get("scan_period_s", 0.5)) if isinstance(log_cfg, dict) else 0.5
        last_scan_log_t = -1e9
        run_started = False

        try:
            try:
                rec.start_run(
                    config=self.cfg,
                    source="tour_navigator",
                    name=f"{dest_key}:{dest.get('name', '')}",
                    meta={"dest_key": dest_key, "goal": [goal[0], goal[1]],
                          "wheel_sync_verified": bool(self.cfg.get("robot", {}).get("wheel_sync_verified", False))},
                )
                run_started = True
            except Exception:
                pass
            if not isinstance(self.rover, SimHardware) and not _wheel_sync_verified(self.cfg):
                self._finish(
                    "error",
                    "Wheel sync not verified - run wheel_sync_test.py lifted first",
                    gen,
                )
                return
            try:
                if hasattr(self.rover, "health"):
                    rec.log_health(self.rover.health(), phase="start")
            except Exception:
                pass
            if hasattr(self.rover, "clear_estop"):
                with self._cmd_lock:
                    if not self._is_current_run(gen):
                        return
                    self.rover.clear_estop()

            while not self._cancel.is_set() and self._is_current_run(gen):
                t0 = time.monotonic()
                dt = min(max(t0 - prev_tick, 0.01), 0.2)
                prev_tick = t0
                elapsed = t0 - start_t
                if elapsed > timeout_s:
                    self._finish("timeout", f"Timed out heading to {dest['name']}", gen)
                    return

                scan = self.lidar.latest_scan()
                if t0 - last_scan_log_t >= scan_log_period:
                    last_scan_log_t = t0
                    try:
                        rec.log_scan(scan, pose=self.pose, kind="tick")
                    except Exception:
                        pass
                self._maybe_scan_match(scan, gen=gen)
                if not self._is_current_run(gen):
                    return
                npts = len(scan.readings) if hasattr(scan, "readings") else 0
                self.grid = self._tick_grid(self.pose, scan, max_range)

                link = "OK" if getattr(self.rover, "connected", True) else "LOST"
                if link == "LOST":
                    never_seen = getattr(self.rover, "last_contact", 1.0) == 0.0
                    msg = ("ESP32 at 192.168.50.2 not found - flash ESP32 and enable AP"
                           if never_seen else "Wi-Fi link to ESP32 lost")
                    self._finish("error", msg, gen)
                    return

                dist_goal = math.hypot(goal[0] - self.pose.x, goal[1] - self.pose.y)
                if dist_goal <= self.controller.goal_tolerance_m:
                    self._finish("arrived", f"Arrived at {dest['name']} in {elapsed:.1f}s", gen)
                    return

                path = astar(self.grid, (self.pose.x, self.pose.y), goal)
                if not path:
                    with self._cmd_lock:
                        if not self._is_current_run(gen):
                            return
                        self.rover.stop()
                        self._status_if_current(
                            gen,
                            state="BLOCKED",
                            detail="No route — waiting for clearance",
                            dist_remaining=dist_goal,
                            progress=self._progress_for(dist_goal),
                            elapsed=elapsed,
                        )
                    time.sleep(0.3)
                    continue

                left, right, ctrl_status = self.controller.compute(self.pose, path, scan)
                if ctrl_status == "blocked":
                    with self._cmd_lock:
                        if not self._is_current_run(gen):
                            return
                        self.rover.stop()
                        self._status_if_current(
                            gen,
                            state="AVOID",
                            detail="Obstacle ahead — waiting/replanning",
                            dist_remaining=dist_goal,
                            progress=self._progress_for(dist_goal),
                            elapsed=elapsed,
                        )
                elif ctrl_status == "arrived":
                    self._finish("arrived", f"Arrived at {dest['name']} in {elapsed:.1f}s", gen)
                    return
                else:
                    # Hold _cmd_lock across the generation check + command +
                    # pose update so cancel()/start() cannot slip a stop in
                    # before this command and leave it latched in keepalive.
                    with self._cmd_lock:
                        if not self._is_current_run(gen):
                            return
                        if isinstance(self.rover, SimHardware):
                            self.rover.set_motors(left, right, dt)
                            self.pose = self.rover.pose.copy()
                        else:
                            self.rover.set_motors(left, right)
                            self._update_pose(left, right, dt)
                        try:
                            rec.log_command(left, right, pose=self.pose, dt=dt)
                        except Exception:
                            pass
                        self._status_if_current(
                            gen,
                            state="DRIVING",
                            detail=f"En route · {dist_goal:.1f} m remaining · {left},{right}",
                            elapsed=elapsed,
                            dist_remaining=dist_goal,
                            progress=self._progress_for(dist_goal),
                        )

                if not self._status_if_current(
                    gen,
                    lidar_pts=npts,
                    link=link,
                    pose=(self.pose.x, self.pose.y, self.pose.theta),
                ):
                    return

                time.sleep(max(0.0, period - (time.monotonic() - t0)))
        except Exception as exc:
            self._finish("error", f"Navigation error: {exc}", gen)
        finally:
            # A superseded run must not stop the rover out from under its replacement.
            with self._cmd_lock:
                if self._is_current_run(gen):
                    try:
                        self.rover.stop()
                    except Exception:
                        pass
            if run_started:
                try:
                    rec.log_command(0, 0, pose=self.pose, reason="run_finish")
                    rec.finish_run("finished", state=self.status.get("state"),
                                   detail=self.status.get("detail"),
                                   pose=(self.pose.x, self.pose.y, self.pose.theta))
                except Exception:
                    pass

    def _finish(self, state: str, detail: str, gen: int | None = None) -> None:
        with self._cmd_lock:
            if gen is not None and not self._is_current_run(gen):
                return
            try:
                self.rover.stop()
            except Exception:
                pass
        with self._lock:
            if gen is not None and gen != self._run_gen:
                return
            if state == "arrived":
                dist_remaining: float | None = 0.0
                progress: float | None = 1.0
            else:
                dist_remaining = None
                progress = None
            self.status.update(
                state=state,
                detail=detail,
                destination="",
                dist_remaining=dist_remaining,
                progress=progress,
            )

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return dict(self.status)


# ---------------------------------------------------------------------------
# Touchscreen GUI
# ---------------------------------------------------------------------------


class TourApp:
    def __init__(self, root: tk.Tk, cfg: dict[str, Any], nav: TourNavigator, fullscreen: bool):
        self.root = root
        self.cfg = cfg
        self.nav = nav
        self.root.title("NEXUS-4 College Tour Guide")
        if fullscreen:
            self.root.attributes("-fullscreen", True)
        else:
            self.root.geometry("1024x700")

        bg, fg, accent = "#101827", "#e6edf7", "#2b7fff"
        root.configure(bg=bg)
        self.style = {"bg": bg, "fg": fg, "accent": accent}

        header = tk.Frame(root, bg=bg)
        header.pack(fill="x", padx=24, pady=(18, 8))
        tk.Label(
            header, text="NEXUS-4  ·  WHERE TO?", bg=bg, fg=fg,
            font=("DejaVu Sans", 28, "bold"),
        ).pack(side="left")
        tk.Button(
            header, text="E-STOP", bg="#d32f2f", fg="white",
            font=("DejaVu Sans", 18, "bold"), width=10,
            command=self.estop,
        ).pack(side="right")

        self.status_var = tk.StringVar(value="READY · Choose a destination")
        self.status_lbl = tk.Label(
            root, textvariable=self.status_var, bg="#1b263b", fg="#8ad4ff",
            font=("DejaVu Sans", 15), anchor="w", padx=16, pady=10,
        )
        self.status_lbl.pack(fill="x", padx=24, pady=(0, 12))

        grid_frame = tk.Frame(root, bg=bg)
        grid_frame.pack(expand=True, fill="both", padx=24, pady=8)
        grid_frame.columnconfigure(0, weight=1)
        grid_frame.columnconfigure(1, weight=1)
        grid_frame.rowconfigure(0, weight=1)
        grid_frame.rowconfigure(1, weight=1)

        dests = self.cfg["destinations"]
        for idx, (key, info) in enumerate(sorted(dests.items())):
            r, c = divmod(idx, 2)
            btn = tk.Button(
                grid_frame,
                text=f"{key}.  {info['name'].upper()}",
                bg=accent, fg="white",
                activebackground="#1e64d8", activeforeground="white",
                font=("DejaVu Sans", 22, "bold"),
                relief="flat", cursor="hand2",
                command=lambda k=key: self.choose(k),
            )
            btn.grid(row=r, column=c, sticky="nsew", padx=10, pady=10)

        footer = tk.Frame(root, bg=bg)
        footer.pack(fill="x", padx=24, pady=(8, 16))
        self.info_var = tk.StringVar()
        tk.Label(footer, textvariable=self.info_var, bg=bg, fg="#9fb3c8",
                 font=("DejaVu Sans", 12), anchor="w").pack(side="left")
        tk.Button(footer, text="Reset Pose", bg="#24324a", fg=fg,
                  font=("DejaVu Sans", 12), command=self.nav.reset_pose).pack(side="right")
        tk.Button(footer, text="Exit", bg="#24324a", fg=fg,
                  font=("DejaVu Sans", 12), command=self.root.destroy).pack(side="right", padx=8)

        self.root.bind("<Escape>", lambda e: self.root.destroy())
        self.refresh()

    def choose(self, key: str) -> None:
        name = self.cfg["destinations"][key]["name"]
        # TourNavigator._run clears the ESP32 estop latch itself, under the
        # same lock/generation guard that owns drive commands.
        self.nav.start(key)
        self.status_var.set(f"DRIVING · {key}. {name}")

    def estop(self) -> None:
        # Cancel first so an in-flight run cannot clear the estop latch after
        # this call; then latch the ESP32 emergency stop.
        self.nav.cancel("EMERGENCY STOP — press a destination to resume")
        try:
            if hasattr(self.nav.rover, "estop"):
                self.nav.rover.estop()
        except Exception as exc:
            self.status_var.set(f"E-STOP (ESP32 unreachable: {exc})")
        self.status_var.set("E-STOP · Motors disabled")

    def refresh(self) -> None:
        s = self.nav.snapshot()
        color = "#8ad4ff"
        if s["state"] in ("BLOCKED", "AVOID"):
            color = "#ffd166"
        elif s["state"] in ("error", "timeout"):
            color = "#ff6b6b"
        elif s["state"] == "arrived":
            color = "#6ee7b7"
        self.status_lbl.configure(fg=color)
        self.status_var.set(f"{s['state']}  ·  {s['destination']}  ·  {s['detail']}")
        x, y, th = s["pose"]
        self.info_var.set(
            f"Wi-Fi: {s['link']}   LiDAR: {s['lidar_pts']} pts   "
            f"Pose: ({x:.2f}, {y:.2f}) m, {math.degrees(th):.0f}°   "
            f"t={s['elapsed']:.1f}s"
        )
        self.root.after(150, self.refresh)


def main() -> None:
    ap = argparse.ArgumentParser(description="NEXUS-4 4-option tour guide GUI")
    ap.add_argument("--simulate", action="store_true", help="use synthetic LiDAR/rover (no hardware)")
    ap.add_argument("--host", default=DEFAULT_ESP_IP, help="ESP32 IP on the Pi AP")
    ap.add_argument("--lidar-port", default=None, help="RPLidar C1 serial port")
    ap.add_argument("--windowed", action="store_true", help="don't start fullscreen")
    ap.add_argument("--list", action="store_true", help="print the 4 destinations and exit")
    args = ap.parse_args()

    cfg = load_config()
    if args.list:
        for k, v in sorted(cfg["destinations"].items()):
            print(f"{k}. {v['name']}  ({v['x']}, {v['y']})")
        return

    if tk is None:
        raise SystemExit(
            "Tkinter is not installed (Pi OS Lite has no desktop). "
            "Use 'python3 tour_web.py' (touchscreen in any browser) or "
            "'python3 tour_lite.py' (SSH terminal menu). "
            "To use Tkinter anyway: sudo apt install python3-tk xserver-xorg"
        )

    if args.simulate:
        print("SIMULATE mode: synthetic LiDAR + kinematics")
        hw = SimHardware(cfg)
        lidar = hw
        rover = hw
    else:
        print(f"Connecting to ESP32 at http://{args.host} ...")
        rover = WifiRover(host=args.host)
        port = args.lidar_port or find_lidar_port() or "/dev/ttyUSB0"
        print(f"Starting RPLidar C1 on {port} @ 460800 baud ...")
        lidar = open_lidar(port)

    nav = TourNavigator(cfg, rover, lidar)
    root = tk.Tk()
    app = TourApp(root, cfg, nav, fullscreen=not args.windowed)
    try:
        root.mainloop()
    finally:
        nav.cancel("Shutting down")
        try:
            lidar.stop()
        except Exception:
            pass
        rover.close()


if __name__ == "__main__":
    main()
