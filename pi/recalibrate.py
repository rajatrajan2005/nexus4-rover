#!/usr/bin/env python3
"""LiDAR-anchored recalibration for NEXUS-4 per-side speed slopes.

Reads ride JSONL recordings (ride_recorder.RideRecorder) and/or legacy saved
scan manifests, scan-matches the start/end LiDAR sweep of every straight
command leg with pure-Python robust ICP, then fits per-side forward/reverse
k (m/s per effective duty above the fixed deadband) by least squares.

The scan match is the external anchor: dead-reckoning is only used as an ICP
initial seed and is never accepted without a quality-gated LiDAR alignment.

CLI:
    python3 recalibrate.py report [--rides-dir DIR] [--manifest FILE]... [--json]
    python3 recalibrate.py apply  [--rides-dir DIR] [--manifest FILE]... [--dry-run]
                                  [--max-change 0.25] [--report-out FILE]
    python3 recalibrate.py backup [--tour-map FILE] [--backup-dir DIR]
    python3 recalibrate.py rollback [--tour-map FILE] [--backup-dir DIR] [--backup-file FILE]
"""
from __future__ import annotations

import argparse
import copy
import heapq
import json
import math
import os
import shutil
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Iterable, Optional

THIS_DIR = Path(__file__).resolve().parent
if str(THIS_DIR) not in sys.path:
    sys.path.insert(0, str(THIS_DIR))

from nav_core import apply_deadband, side_wheel_model  # noqa: E402
from ride_recorder import default_rides_dir, iter_jsonl  # noqa: E402

DEFAULT_DEADBAND_PWM = 60
K_MIN = 0.0005
K_MAX = 0.0200
RATIO_MIN = 0.85
RATIO_MAX = 1.18
MAX_CHANGE_FRACTION = 0.25
MIN_INLIERS = 18
MIN_INLIER_FRACTION = 0.18
MIN_MEDIAN_RESIDUAL = 0.16


class RecalibrationError(RuntimeError):
    pass


@dataclass
class LegObservation:
    name: str
    direction: str  # "forward" | "reverse"
    duration_s: float
    duty_left: float   # positive effective-duty-seconds magnitude
    duty_right: float
    scan_start: list[tuple[float, float]]  # (angle_rad, range_m)
    scan_end: list[tuple[float, float]]
    seed_fwd_m: float | None = None
    seed_lat_m: float | None = None
    seed_dtheta_deg: float | None = None
    source: str = ""
    meta: dict[str, Any] = field(default_factory=dict)
    # filled by match_leg
    accepted: bool = False
    reason: str = ""
    path_m: float = 0.0
    dtheta_rad: float = 0.0
    chord_m: float = 0.0
    lat_m: float = 0.0
    inliers: int = 0
    inlier_fraction: float = 0.0
    median_residual_m: float = 9.0
    match_score: float = 9.0


# ---------------------------------------------------------------------------
# Scan loading / geometry
# ---------------------------------------------------------------------------


def _raw_to_points(raw: Iterable[Any], min_range: float = 0.25, max_range: float = 12.0,
                   angle_min: float | None = None, angle_max: float | None = None) -> list[tuple[float, float]]:
    pts: list[tuple[float, float]] = []
    for item in raw or []:
        try:
            a, r = float(item[0]), float(item[1])
        except Exception:
            continue
        if not (min_range < r < max_range):
            continue
        if angle_min is not None and a < angle_min:
            continue
        if angle_max is not None and a > angle_max:
            continue
        pts.append((r * math.cos(a), r * math.sin(a)))
    return pts


def scan_spec_to_points(spec: Any, *, tol_angle: bool = True) -> list[tuple[float, float]]:
    """Load a scan from a manifest spec (path/key/points) into XY points."""
    if spec is None:
        return []
    if isinstance(spec, list):
        return _raw_to_points(spec)
    if not isinstance(spec, dict):
        return []
    min_range = float(spec.get("min_range_m", 0.25))
    max_range = float(spec.get("max_range_m", 12.0))
    amin = spec.get("angle_min_rad")
    amax = spec.get("angle_max_rad")
    if "points_xy" in spec:
        return [(float(p[0]), float(p[1])) for p in spec["points_xy"]]
    if "points" in spec:
        return _raw_to_points(spec["points"], min_range, max_range, amin, amax)
    path = spec.get("path")
    if not path:
        return []
    p = Path(path).expanduser()
    if not p.is_absolute():
        p = (Path.cwd() / p).resolve()
    with open(p, "r", encoding="utf-8") as fh:
        data = json.load(fh)
    key = spec.get("key")
    if key:
        for part in str(key).split("."):
            data = data[part]
    raw = data.get("raw") if isinstance(data, dict) else data
    return _raw_to_points(raw, min_range, max_range, amin, amax)


def _points_from_scan_event_fields(scan_field: Any) -> list[tuple[float, float]]:
    if scan_field is None:
        return []
    if isinstance(scan_field, dict):
        raw = scan_field.get("points", scan_field.get("raw", []))
        return _raw_to_points(raw)
    if isinstance(scan_field, list):
        return _raw_to_points(scan_field)
    return []


# ---------------------------------------------------------------------------
# Pure-Python robust ICP (same conventions as nav_core: +x forward, +y left)
# ---------------------------------------------------------------------------


class _NN:
    def __init__(self, pts: list[tuple[float, float]], cell: float = 0.25):
        self.cell = cell
        self.grid: dict[tuple[int, int], list[tuple[float, float]]] = {}
        for x, y in pts:
            self.grid.setdefault((int(math.floor(x / cell)), int(math.floor(y / cell))), []).append((x, y))
        self.n = len(pts)

    def query(self, x: float, y: float, rad: int = 3) -> tuple[float, tuple[float, float] | None]:
        cell = self.cell
        cx, cy = int(math.floor(x / cell)), int(math.floor(y / cell))
        best = 1e18
        bp = None
        for dx in range(-rad, rad + 1):
            for dy in range(-rad, rad + 1):
                for bx, by in self.grid.get((cx + dx, cy + dy), ()):
                    dd = (bx - x) ** 2 + (by - y) ** 2
                    if dd < best:
                        best = dd
                        bp = (bx, by)
        if bp is None:
            return 9.0, None
        return math.sqrt(best), bp


def _T_from_pose(yaw: float, fwd: float, lat: float) -> tuple[float, float, float]:
    c, s = math.cos(yaw), math.sin(yaw)
    return yaw, -(c * fwd - s * lat), -(s * fwd + c * lat)


def _d_from_T(yaw: float, tx: float, ty: float) -> tuple[float, float]:
    c, s = math.cos(-yaw), math.sin(-yaw)
    return -(c * tx - s * ty), -(s * tx + c * ty)


def _transform(pts: list[tuple[float, float]], yaw: float, tx: float, ty: float) -> list[tuple[float, float]]:
    c, s = math.cos(yaw), math.sin(yaw)
    return [(c * x - s * y + tx, s * x + c * y + ty) for x, y in pts]


def _score_candidate(src: list[tuple[float, float]], nn: _NN, yaw: float, tx: float, ty: float,
                     inlier_tol: float = 0.15, cap: float = 0.30) -> tuple[int, float]:
    ds = []
    c, s = math.cos(yaw), math.sin(yaw)
    for x, y in src:
        d, _ = nn.query(c * x - s * y + tx, s * x + c * y + ty, rad=2)
        ds.append(d)
    inl = sum(1 for d in ds if d <= inlier_tol)
    mean = sum(min(d, cap) for d in ds) / max(len(ds), 1)
    return inl, mean


def _refine_icp(src: list[tuple[float, float]], nn: _NN, yaw: float, tx: float, ty: float,
                iters: int = 80, tau: float = 0.25, trim: float = 0.75) -> tuple[float, float, float]:
    for _ in range(iters):
        c, s = math.cos(yaw), math.sin(yaw)
        pairs = []
        for x, y in src:
            px, py = c * x - s * y + tx, s * x + c * y + ty
            d, b = nn.query(px, py, rad=3)
            if b is not None and d <= tau:
                pairs.append((px, py, b[0], b[1], d))
        if len(pairs) < 8:
            break
        pairs.sort(key=lambda t: t[4])
        use = pairs[:max(8, int(len(pairs) * trim))]
        n = len(use)
        mpx = sum(p[0] for p in use) / n
        mpy = sum(p[1] for p in use) / n
        mbx = sum(p[2] for p in use) / n
        mby = sum(p[3] for p in use) / n
        sxx = sxy = syx = syy = 0.0
        for p in use:
            ax, ay = p[0] - mpx, p[1] - mpy
            bx, by = p[2] - mbx, p[3] - mby
            sxx += ax * bx
            sxy += ax * by
            syx += ay * bx
            syy += ay * by
        dth = math.atan2(sxy - syx, sxx + syy)
        c2, s2 = math.cos(dth), math.sin(dth)
        ddx = mbx - (c2 * mpx - s2 * mpy)
        ddy = mby - (s2 * mpx + c2 * mpy)
        nyaw = yaw + dth
        ntx = c2 * tx - s2 * ty + ddx
        nty = s2 * tx + c2 * ty + ddy
        if abs(dth) < 1e-5 and abs(ntx - tx) < 1e-5 and abs(nty - ty) < 1e-5:
            yaw, tx, ty = nyaw, ntx, nty
            break
        yaw, tx, ty = nyaw, ntx, nty
    return yaw, tx, ty


def match_scans(
    pts_a: list[tuple[float, float]],
    pts_b: list[tuple[float, float]],
    *,
    seed_fwd_m: float = 0.0,
    seed_lat_m: float = 0.0,
    seed_dtheta_deg: float = 0.0,
    yaw_search_deg: float = 12.0,
    fwd_search_m: float = 0.75,
    lat_search_m: float = 0.60,
    inlier_tol: float = 0.12,
    min_inliers: int = MIN_INLIERS,
    min_inlier_fraction: float = MIN_INLIER_FRACTION,
    max_median_residual: float = MIN_MEDIAN_RESIDUAL,
) -> dict[str, Any]:
    """Scan-match A -> B; returns physical rover displacement and quality."""
    if len(pts_a) < 8 or len(pts_b) < 8:
        return {"accepted": False, "reason": "too few points"}
    nn = _NN(pts_b)
    src = pts_a[::max(1, len(pts_a) // 80)]
    # yaw_raw = -dtheta_physical
    yaw0 = -math.radians(seed_dtheta_deg)
    steps_y = max(1, int(round(yaw_search_deg)))
    steps_f = max(2, int(round(fwd_search_m / 0.15)))
    steps_l = max(2, int(round(lat_search_m / 0.15)))
    cands: list[tuple[tuple[int, float], float, float, float]] = []
    for iy in range(-steps_y, steps_y + 1):
        yd = math.radians(iy)
        y = yaw0 + yd
        for ifd in range(-steps_f, steps_f + 1):
            fwd = seed_fwd_m + ifd * 0.15
            for ild in range(-steps_l, steps_l + 1):
                lat = seed_lat_m + ild * 0.15
                _, tx, ty = _T_from_pose(y, fwd, lat)
                inl, mean = _score_candidate(src, nn, y, tx, ty, inlier_tol=0.15)
                key = (inl, -mean)
                if len(cands) < 10:
                    heapq.heappush(cands, (key, y, tx, ty))
                elif key > cands[0][0]:
                    heapq.heapreplace(cands, (key, y, tx, ty))
    best = None
    for key, y, tx, ty in sorted(cands, key=lambda c: c[0], reverse=True):
        ry, rtx, rty = _refine_icp(pts_a, nn, y, tx, ty)
        dx, dy = _d_from_T(ry, rtx, rty)
        ds = []
        c, s = math.cos(ry), math.sin(ry)
        for x, yy in pts_a:
            d, _ = nn.query(c * x - s * yy + rtx, s * x + c * yy + rty, rad=4)
            ds.append(d)
        inlier_ds = sorted(d for d in ds if d <= inlier_tol)
        inliers = len(inlier_ds)
        frac = inliers / max(len(ds), 1)
        # Quality is measured on the overlapping (inlier) subset; partial-start
        # scans legitimately have non-overlapping points far from B.
        med = inlier_ds[len(inlier_ds) // 2] if inlier_ds else 9.0
        med_all = sorted(min(d, 0.5) for d in ds)[max(0, len(ds) // 2)] if ds else 9.0
        mean_trunc = sum(min(d, 0.3) for d in ds) / max(len(ds), 1)
        res = {
            "accepted": False,
            "yaw_raw_rad": ry,
            "dtheta_rad": -ry,
            "dtheta_deg": math.degrees(-ry),
            "d_raw_fwd": dx,
            "d_raw_lat": dy,
            "chord_m": math.hypot(dx, dy),
            "lat_m": dy,
            "inliers": inliers,
            "inlier_fraction": frac,
            "median_residual_m": med,
            "median_residual_all_m": med_all,
            "score": mean_trunc,
        }
        if best is None or (inliers, -mean_trunc) > (best["inliers"], -best["score"]):
            best = res
    assert best is not None
    reasons = []
    if best["inliers"] < min_inliers:
        reasons.append(f"inliers {best['inliers']}<{min_inliers}")
    if best["inlier_fraction"] < min_inlier_fraction:
        reasons.append(f"inlier_frac {best['inlier_fraction']:.2f}<{min_inlier_fraction:.2f}")
    if best["median_residual_m"] > max_median_residual:
        reasons.append(f"median_res {best['median_residual_m']:.3f}>{max_median_residual:.2f}")
    if reasons:
        best["reason"] = "; ".join(reasons)
    else:
        best["accepted"] = True
        dth = abs(best["dtheta_rad"])
        chord = max(best["chord_m"], 1e-6)
        if dth > 1e-5:
            s_arc = chord * (dth / 2.0) / max(math.sin(dth / 2.0), 1e-9)
        else:
            s_arc = chord
        best["path_m"] = s_arc
        d_raw = (best["d_raw_fwd"], best["d_raw_lat"])
        best["d_body"] = d_raw
    return best


# ---------------------------------------------------------------------------
# Leg extraction / manifest ingest
# ---------------------------------------------------------------------------


def _predict_seed(leg: LegObservation, robot: dict) -> tuple[float, float, float]:
    if leg.duration_s <= 0 or (leg.duty_left <= 0 and leg.duty_right <= 0):
        return 0.0, 0.0, 0.0
    reverse = leg.direction == "reverse"
    sign = -1.0 if reverse else 1.0
    T = leg.duration_s
    kL, _ = side_wheel_model(robot, "L", reverse=reverse)
    kR, _ = side_wheel_model(robot, "R", reverse=reverse)
    vL = sign * kL * (leg.duty_left / T)
    vR = sign * kR * (leg.duty_right / T)
    v = 0.5 * (vL + vR)
    omega = (vR - vL) / max(float(robot.get("wheel_base_m", 0.42)), 0.01)
    theta = omega * T
    if abs(omega) > 1e-6:
        R = v / omega
        dx = R * math.sin(theta)
        dy = R * (1.0 - math.cos(theta))
    else:
        dx, dy = v * T, 0.0
    return dx, dy, math.degrees(theta)


def match_leg(leg: LegObservation, robot: dict, *,
              yaw_search_deg: float = 12.0, fwd_search_m: float = 0.75,
              lat_search_m: float = 0.60,
              inlier_tol: float = 0.12) -> LegObservation:
    sf, sl, sd = leg.seed_fwd_m, leg.seed_lat_m, leg.seed_dtheta_deg
    if sf is None or sl is None or sd is None:
        pf, pl, pd = _predict_seed(leg, robot)
        sf = pf if sf is None else sf
        sl = pl if sl is None else sl
        sd = pd if sd is None else sd
    res = match_scans(
        leg.scan_start, leg.scan_end,
        seed_fwd_m=float(sf), seed_lat_m=float(sl), seed_dtheta_deg=float(sd),
        yaw_search_deg=yaw_search_deg, fwd_search_m=fwd_search_m, lat_search_m=lat_search_m,
        inlier_tol=inlier_tol,
        min_inliers=int(leg.meta.get("min_inliers", MIN_INLIERS)),
        min_inlier_fraction=float(leg.meta.get("min_inlier_fraction", MIN_INLIER_FRACTION)),
        max_median_residual=float(leg.meta.get("max_median_residual", MIN_MEDIAN_RESIDUAL)),
    )
    leg.accepted = bool(res.get("accepted"))
    leg.reason = str(res.get("reason", ""))
    if leg.accepted:
        leg.path_m = float(res["path_m"])
        leg.dtheta_rad = float(res["dtheta_rad"])
        leg.chord_m = float(res["chord_m"])
        leg.lat_m = float(res["lat_m"])
        leg.inliers = int(res["inliers"])
        leg.inlier_fraction = float(res["inlier_fraction"])
        leg.median_residual_m = float(res["median_residual_m"])
        leg.match_score = float(res["score"])
        if leg.path_m < 0.08:
            leg.accepted = False
            leg.reason = f"matched motion too small ({leg.path_m:.3f} m)"
    return leg


def _duty_integrals_from_pairs(robot: dict, direction: str, duration_s: float,
                               pairs: list[dict[str, Any]]) -> tuple[float, float]:
    sign = -1 if direction == "reverse" else 1
    dbL = int(robot.get("deadband_left_pwm", robot.get("deadband_pwm", DEFAULT_DEADBAND_PWM)))
    dbR = int(robot.get("deadband_right_pwm", robot.get("deadband_pwm", DEFAULT_DEADBAND_PWM)))
    DL = DR = 0.0
    total_share = sum(float(p.get("share", 1.0)) for p in pairs) or 1.0
    for p in pairs:
        share = float(p.get("share", 1.0)) / total_share
        dL = float(p.get("left", p.get("l", 0)))
        dR = float(p.get("right", p.get("r", 0)))
        eL = abs(apply_deadband(sign * dL, dbL))
        eR = abs(apply_deadband(sign * dR, dbR))
        DL += share * eL * duration_s
        DR += share * eR * duration_s
    return DL, DR


def load_manifest(path: str | os.PathLike[str], robot: dict) -> list[LegObservation]:
    with open(path, "r", encoding="utf-8") as fh:
        data = json.load(fh)
    items = data.get("legs", data) if isinstance(data, dict) else data
    legs: list[LegObservation] = []
    for i, item in enumerate(items or []):
        direction = str(item.get("direction", "forward")).lower()
        if direction not in ("forward", "reverse"):
            raise RecalibrationError(f"manifest leg {i}: bad direction {direction!r}")
        duration = float(item.get("duration_s", 0.0))
        if "pairs" in item:
            pairs = item["pairs"]
        elif "segments" in item:
            pairs = item["segments"]
        else:
            pairs = [{"share": 1.0, "left": item.get("left", 0), "right": item.get("right", 0)}]
        DL, DR = _duty_integrals_from_pairs(robot, direction, duration, pairs)
        ss = scan_spec_to_points(item.get("scan_start"))
        se = scan_spec_to_points(item.get("scan_end"))
        meta = dict(item.get("meta", {})) if isinstance(item.get("meta"), dict) else {}
        for k in ("min_inliers", "min_inlier_fraction", "max_median_residual"):
            if k in item:
                meta[k] = item[k]
        legs.append(LegObservation(
            name=str(item.get("name", f"leg{i}")),
            direction=direction,
            duration_s=duration,
            duty_left=DL,
            duty_right=DR,
            scan_start=ss,
            scan_end=se,
            seed_fwd_m=item.get("seed_fwd_m"),
            seed_lat_m=item.get("seed_lat_m"),
            seed_dtheta_deg=item.get("seed_dtheta_deg"),
            source=str(item.get("source", "manifest")),
            meta=meta,
        ))
    return legs


def _commands_integral(events: list[dict[str, Any]], start_ts: float, end_ts: float,
                       robot: dict) -> tuple[float, float, str, float] | None:
    dbL = int(robot.get("deadband_left_pwm", robot.get("deadband_pwm", DEFAULT_DEADBAND_PWM)))
    dbR = int(robot.get("deadband_right_pwm", robot.get("deadband_pwm", DEFAULT_DEADBAND_PWM)))
    cmds = [e for e in events if e.get("type") == "command" and isinstance(e.get("ts"), (int, float))
            and float(e["ts"]) <= end_ts + 1e-6]
    if not cmds:
        return None
    cmds.sort(key=lambda e: float(e["ts"]))
    # Include the latest command at/before start as the active command at start.
    prior = [e for e in cmds if float(e["ts"]) <= start_ts + 1e-6]
    active = [prior[-1]] if prior else []
    active += [e for e in cmds if start_ts + 1e-6 < float(e["ts"]) <= end_ts + 1e-6]
    if not active:
        return None
    DL = DR = 0.0
    signL = signR = 0
    active_time = 0.0
    for idx, e in enumerate(active):
        t0 = max(start_ts, float(e["ts"]))
        t1 = min(end_ts, float(active[idx + 1]["ts"]) if idx + 1 < len(active) else end_ts)
        dt = t1 - t0
        if dt <= 0:
            continue
        if "actual_left" in e and "actual_right" in e:
            l = int(e["actual_left"])
            r = int(e["actual_right"])
        elif "t" in e and "r" in e:
            l, r = int(e["t"]) + int(e["r"]), int(e["t"]) - int(e["r"])
        else:
            l, r = int(e.get("left", 0)), int(e.get("right", 0))
        el = apply_deadband(l, dbL)
        er = apply_deadband(r, dbR)
        if el == 0 and er == 0:
            continue
        sl = 1 if el > 0 else -1 if el < 0 else 0
        sr = 1 if er > 0 else -1 if er < 0 else 0
        if sl != 0 and sr != 0 and sl != sr:
            return None  # pivot/turn segment, not a straight leg
        if sl != 0:
            if signL != 0 and signL != sl:
                return None
            signL = sl
        if sr != 0:
            if signR != 0 and signR != sr:
                return None
            signR = sr
        DL += abs(el) * dt
        DR += abs(er) * dt
        active_time += dt
    if signL and signR and signL != signR:
        return None
    direction = "forward" if (signL or signR) > 0 else "reverse"
    if DL <= 0 and DR <= 0:
        return None
    return DL, DR, direction, active_time


def collect_recorded_legs(rides_dir: str | os.PathLike[str], robot: dict) -> list[LegObservation]:
    base = Path(rides_dir).expanduser()
    if not base.exists():
        return []
    by_run: dict[str, list[dict[str, Any]]] = {}
    for rec in iter_jsonl(base):
        run_id = str(rec.get("run_id") or "unknown")
        by_run.setdefault(run_id, []).append(rec)
    legs: list[LegObservation] = []
    for run_id, events in by_run.items():
        events.sort(key=lambda r: (float(r.get("ts", 0.0)), int(r.get("seq", 0))))
        scans = [e for e in events if e.get("type") == "scan" and e.get("points")]
        # Explicit legs first.
        leg_starts = {e.get("leg_id"): e for e in events if e.get("type") == "leg_start"}
        leg_ends = {e.get("leg_id"): e for e in events if e.get("type") == "leg_end"}
        used_explicit = False
        for lid, ls in leg_starts.items():
            le = leg_ends.get(lid)
            if le is None:
                continue
            start_ts = float(ls.get("start_ts", ls.get("ts", 0.0)))
            end_ts = float(le.get("end_ts", le.get("ts", 0.0)))
            if end_ts <= start_ts:
                continue
            integ = _commands_integral(events, start_ts, end_ts, robot)
            if integ is None:
                continue
            DL, DR, direction, active_time = integ
            if ls.get("direction") in ("forward", "reverse"):
                direction = ls["direction"]
            ss = _points_from_scan_event_fields(ls.get("scan"))
            se = _points_from_scan_event_fields(le.get("scan"))
            if not ss:
                cand = [s for s in scans if isinstance(s.get("points"), list)]
                if cand:
                    nearest = min(cand, key=lambda s: abs(float(s.get("ts", 0.0)) - start_ts))
                    ss = _points_from_scan_event_fields(nearest.get("points"))
            if not se:
                cand = [s for s in scans if isinstance(s.get("points"), list)]
                if cand:
                    nearest = min(cand, key=lambda s: abs(float(s.get("ts", 0.0)) - end_ts))
                    se = _points_from_scan_event_fields(nearest.get("points"))
            dur = float(le.get("duration_s", end_ts - start_ts)) or (end_ts - start_ts)
            used_explicit = True
            legs.append(LegObservation(
                name=f"{run_id}:{ls.get('name', lid)}",
                direction=direction,
                duration_s=max(dur, 1e-6),
                duty_left=DL,
                duty_right=DR,
                scan_start=ss,
                scan_end=se,
                source="recording",
                meta={"run_id": run_id, "leg_id": lid},
            ))
        if used_explicit:
            continue
        # Auto-segment consecutive scan events with uniform-sign straight commands.
        for i in range(len(scans) - 1):
            a, b = scans[i], scans[i + 1]
            t0, t1 = float(a.get("ts", 0.0)), float(b.get("ts", 0.0))
            if t1 - t0 < 0.2 or t1 - t0 > 30.0:
                continue
            integ = _commands_integral(events, t0, t1, robot)
            if integ is None:
                continue
            DL, DR, direction, active_time = integ
            if active_time < 0.2:
                continue
            legs.append(LegObservation(
                name=f"{run_id}:scan{i}-{i + 1}",
                direction=direction,
                duration_s=max(t1 - t0, 1e-6),
                duty_left=DL,
                duty_right=DR,
                scan_start=_points_from_scan_event_fields(a.get("points")),
                scan_end=_points_from_scan_event_fields(b.get("points")),
                source="recording",
                meta={"run_id": run_id, "window": [t0, t1]},
            ))
    return legs


# ---------------------------------------------------------------------------
# Fit / clamps / report / apply / rollback
# ---------------------------------------------------------------------------


def _solve_2x2(rows: list[tuple[float, float, float, float]]) -> tuple[float, float]:
    s11 = s12 = s22 = b1 = b2 = 0.0
    for a, c, y, w in rows:
        s11 += w * a * a
        s12 += w * a * c
        s22 += w * c * c
        b1 += w * a * y
        b2 += w * c * y
    det = s11 * s22 - s12 * s12
    if abs(det) < 1e-18:
        raise RecalibrationError("degenerate calibration system")
    return (b1 * s22 - b2 * s12) / det, (s11 * b2 - s12 * b1) / det


def fit_calibration(legs: list[LegObservation], robot: dict) -> dict[str, Any]:
    """Fit per-side slopes from accepted LiDAR-anchored straight legs."""
    b = float(robot.get("wheel_base_m", 0.42))
    dbL = int(robot.get("deadband_left_pwm", robot.get("deadband_pwm", DEFAULT_DEADBAND_PWM)))
    dbR = int(robot.get("deadband_right_pwm", robot.get("deadband_pwm", DEFAULT_DEADBAND_PWM)))
    out: dict[str, Any] = {"forward": None, "reverse": None, "warnings": [], "legs": []}
    for leg in legs:
        info = {
            "name": leg.name, "direction": leg.direction, "source": leg.source,
            "accepted": leg.accepted, "reason": leg.reason,
            "path_m": round(leg.path_m, 4), "dtheta_deg": round(math.degrees(leg.dtheta_rad), 3),
            "duty_left": round(leg.duty_left, 3), "duty_right": round(leg.duty_right, 3),
            "inliers": leg.inliers, "inlier_fraction": round(leg.inlier_fraction, 3),
            "median_residual_m": round(leg.median_residual_m, 4),
        }
        out["legs"].append(info)
    for direction, prefix in (("forward", "fwd"), ("reverse", "rev")):
        good = [l for l in legs if l.accepted and l.direction == direction and l.path_m > 0.05]
        if not good:
            out["warnings"].append(f"insufficient accepted {direction} legs")
            continue
        rows: list[tuple[float, float, float, float]] = []
        for leg in good:
            s = max(leg.path_m, 1e-6)
            # Normalise each leg by its path length so every verified run has
            # comparable weight despite different durations.
            rows.append((0.5 * leg.duty_left / s, 0.5 * leg.duty_right / s, 1.0, 1.0))
            if direction == "forward":
                rows.append((-leg.duty_left / s, leg.duty_right / s, b * leg.dtheta_rad / s, 1.0))
            else:
                rows.append((leg.duty_left / s, -leg.duty_right / s, b * leg.dtheta_rad / s, 1.0))
        try:
            kL, kR = _solve_2x2(rows)
        except RecalibrationError as exc:
            out["warnings"].append(f"{direction} fit failed: {exc}")
            continue
        res = [a * kL + c * kR - y for a, c, y, _ in rows]
        rms = math.sqrt(sum(r * r for r in res) / len(res))
        out[direction] = {
            "k_left": kL,
            "k_right": kR,
            "ratio": kL / kR if kR else 0.0,
            "k_avg": 0.5 * (kL + kR),
            "n_legs": len(good),
            "rms_relative_residual": rms,
            "legs": [l.name for l in good],
        }
    out["deadband"] = {"left": dbL, "right": dbR, "note": "fixed/inherited; not enough duty diversity to fit"}
    return out


def clamp_slopes(fit: dict[str, Any], current_robot: dict,
                 max_change: float = MAX_CHANGE_FRACTION,
                 k_min: float = K_MIN, k_max: float = K_MAX,
                 ratio_min: float = RATIO_MIN, ratio_max: float = RATIO_MAX) -> dict[str, Any]:
    """Clamp fitted slopes to sane bounds and max change from current config."""
    clamped: dict[str, Any] = {}
    warnings: list[str] = list(fit.get("warnings", []))
    specs = {
        "forward": ("left_k_mps_per_duty", "right_k_mps_per_duty"),
        "reverse": ("left_reverse_k_mps_per_duty", "right_reverse_k_mps_per_duty"),
    }
    for direction, (kl_key, kr_key) in specs.items():
        f = fit.get(direction)
        if not f:
            continue
        cur_l = float(current_robot.get(kl_key, f["k_left"]))
        cur_r = float(current_robot.get(kr_key, f["k_right"]))
        kl, kr = float(f["k_left"]), float(f["k_right"])
        raw = (kl, kr)
        # Clamp relative change from current config.
        if max_change is not None and max_change > 0:
            kl = max(cur_l * (1.0 - max_change), min(cur_l * (1.0 + max_change), kl))
            kr = max(cur_r * (1.0 - max_change), min(cur_r * (1.0 + max_change), kr))
        kl = max(k_min, min(k_max, kl))
        kr = max(k_min, min(k_max, kr))
        if kr <= 0 or kl <= 0:
            warnings.append(f"{direction}: non-positive clamped slope; skipped")
            continue
        ratio = kl / kr
        if ratio < ratio_min or ratio > ratio_max:
            r = max(ratio_min, min(ratio_max, ratio))
            gm = math.sqrt(kl * kr)
            kl = gm * math.sqrt(r)
            kr = gm / math.sqrt(r)
            kl = max(k_min, min(k_max, kl))
            kr = max(k_min, min(k_max, kr))
            warnings.append(f"{direction}: side ratio {ratio:.3f} clamped to {r:.3f}")
        if abs(kl - raw[0]) > 1e-9 or abs(kr - raw[1]) > 1e-9:
            warnings.append(f"{direction}: slopes clamped from ({raw[0]:.6f},{raw[1]:.6f}) "
                            f"to ({kl:.6f},{kr:.6f})")
        klo, kro = round(kl, 6), round(kr, 6)
        # 6-decimal rounding can nudge the ratio just outside the clamp; step
        # one unit in the safe direction.
        for _ in range(20):
            rr = klo / kro if kro else 0.0
            if rr > ratio_max:
                klo = round(klo - 1e-6, 6)
            elif rr < ratio_min:
                klo = round(klo + 1e-6, 6)
            else:
                break
        klo = max(k_min, min(k_max, klo))
        kro = max(k_min, min(k_max, kro))
        clamped[direction] = {
            "k_left": klo,
            "k_right": kro,
            "raw_k_left": round(raw[0], 6),
            "raw_k_right": round(raw[1], 6),
            "ratio": round(klo / kro, 5) if kro else 0.0,
            "n_legs": f.get("n_legs", 0),
        }
    clamped["forward_keys"] = [specs["forward"][0], specs["forward"][1]]
    clamped["reverse_keys"] = [specs["reverse"][0], specs["reverse"][1]]
    clamped["warnings"] = warnings
    return clamped


def _backup_dir_default(tour_map_path: Path, backup_dir: str | os.PathLike[str] | None) -> Path:
    if backup_dir is not None:
        return Path(backup_dir).expanduser()
    return tour_map_path.parent / ".calibration_backups"


def _atomic_write_json(path: Path, data: dict[str, Any]) -> None:
    tmp = path.with_name(path.name + f".tmp-{os.getpid()}")
    with open(tmp, "w", encoding="utf-8") as fh:
        json.dump(data, fh, indent=2)
        fh.write("\n")
        fh.flush()
        os.fsync(fh.fileno())
    os.replace(tmp, path)


def backup_map(tour_map_path: str | os.PathLike[str], backup_dir: str | os.PathLike[str] | None = None) -> Path:
    src = Path(tour_map_path).expanduser()
    if not src.exists():
        raise RecalibrationError(f"tour map not found: {src}")
    with open(src, "r", encoding="utf-8") as fh:
        cfg = json.load(fh)
    ver = cfg.get("calibration_version", 1)
    bdir = _backup_dir_default(src, backup_dir)
    bdir.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
    dst = bdir / f"{src.stem}.v{ver}.{stamp}.{os.getpid()}.json"
    n = 1
    while dst.exists():
        dst = bdir / f"{src.stem}.v{ver}.{stamp}.{os.getpid()}-{n}.json"
        n += 1
    shutil.copy2(src, dst)
    return dst


def rollback_map(tour_map_path: str | os.PathLike[str], backup_dir: str | os.PathLike[str] | None = None,
                 backup_file: str | os.PathLike[str] | None = None) -> Path:
    src = Path(tour_map_path).expanduser()
    bdir = _backup_dir_default(src, backup_dir)
    if backup_file is not None:
        bf = Path(backup_file).expanduser()
    else:
        if not bdir.exists():
            raise RecalibrationError(f"no backup directory: {bdir}")
        backups = sorted([p for p in bdir.glob("*.json") if p.is_file()],
                         key=lambda p: (p.stat().st_mtime, p.name))
        if not backups:
            raise RecalibrationError(f"no backups in {bdir}")
        bf = backups[-1]
    if not bf.exists():
        raise RecalibrationError(f"backup not found: {bf}")
    with open(bf, "r", encoding="utf-8") as fh:
        data = json.load(fh)
    if not isinstance(data, dict) or "robot" not in data:
        raise RecalibrationError(f"invalid backup (no robot config): {bf}")
    _atomic_write_json(src, data)
    return bf


def apply_calibration(
    tour_map_path: str | os.PathLike[str],
    fit: dict[str, Any],
    *,
    backup_dir: str | os.PathLike[str] | None = None,
    max_change: float = MAX_CHANGE_FRACTION,
    dry_run: bool = False,
    require_both: bool = True,
) -> dict[str, Any]:
    path = Path(tour_map_path).expanduser()
    with open(path, "r", encoding="utf-8") as fh:
        cfg = json.load(fh)
    robot = cfg.setdefault("robot", {})
    if require_both and (not fit.get("forward") or not fit.get("reverse")):
        missing = [d for d in ("forward", "reverse") if not fit.get(d)]
        raise RecalibrationError(
            "insufficient LiDAR-anchored data to apply calibration (missing "
            + ", ".join(missing) + "); no changes written"
        )
    clamped = clamp_slopes(fit, robot, max_change=max_change)
    plan = {
        "tour_map": str(path),
        "dry_run": bool(dry_run),
        "warnings": list(clamped.get("warnings", [])),
        "changes": {},
    }
    if not clamped.get("forward") and not clamped.get("reverse"):
        raise RecalibrationError("no fitted slopes to apply; no changes written")
    for direction, kLkey, kRkey in (
        ("forward", "left_k_mps_per_duty", "right_k_mps_per_duty"),
        ("reverse", "left_reverse_k_mps_per_duty", "right_reverse_k_mps_per_duty"),
    ):
        c = clamped.get(direction)
        if not c:
            continue
        plan["changes"][direction] = {
            "before": [robot.get(kLkey), robot.get(kRkey)],
            "after": [c["k_left"], c["k_right"]],
            "raw": [c["raw_k_left"], c["raw_k_right"]],
        }
        if not dry_run:
            robot[kLkey] = c["k_left"]
            robot[kRkey] = c["k_right"]
    if dry_run:
        plan["backup"] = None
        plan["version"] = cfg.get("calibration_version", 1)
        return plan
    backup = backup_map(path, backup_dir)
    plan["backup"] = str(backup)
    old_ver = int(cfg.get("calibration_version", 1) or 1)
    cfg["calibration_version"] = old_ver + 1
    cfg["calibration_updated_utc"] = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())
    cfg["calibration_method"] = "lidar_scan_match_recalibrate"
    _atomic_write_json(path, cfg)
    plan["version"] = cfg["calibration_version"]
    return plan


def run_recalibration(
    *,
    rides_dir: str | os.PathLike[str] | None = None,
    manifests: list[str] | None = None,
    tour_map_path: str | os.PathLike[str] = str(THIS_DIR / "tour_map.json"),
    max_change: float = MAX_CHANGE_FRACTION,
    min_inliers: int = MIN_INLIERS,
    min_inlier_fraction: float = MIN_INLIER_FRACTION,
    apply: bool = False,
    dry_run: bool = False,
    backup_dir: str | os.PathLike[str] | None = None,
    yaw_search_deg: float = 12.0,
) -> dict[str, Any]:
    with open(tour_map_path, "r", encoding="utf-8") as fh:
        cfg = json.load(fh)
    robot = cfg.get("robot", {})
    legs: list[LegObservation] = []
    if manifests:
        for m in manifests:
            legs.extend(load_manifest(m, robot))
    if rides_dir is not None:
        legs.extend(collect_recorded_legs(rides_dir, robot))
    for leg in legs:
        leg.meta.setdefault("min_inliers", min_inliers)
        leg.meta.setdefault("min_inlier_fraction", min_inlier_fraction)
        match_leg(leg, robot, yaw_search_deg=yaw_search_deg)
    fit = fit_calibration(legs, robot)
    plan = None
    error = None
    if apply:
        try:
            plan = apply_calibration(tour_map_path, fit, backup_dir=backup_dir,
                                     max_change=max_change, dry_run=dry_run)
        except RecalibrationError as exc:
            error = str(exc)
    return {
        "tour_map": str(tour_map_path),
        "legs": fit.get("legs", []),
        "fit": fit,
        "apply": plan,
        "error": error,
    }


def format_report(result: dict[str, Any]) -> str:
    lines = []
    lines.append(f"Recalibration report: {result.get('tour_map')}")
    lines.append("Legs:")
    for leg in result.get("legs", []):
        status = "OK" if leg["accepted"] else f"REJECT({leg.get('reason')})"
        lines.append(
            f"  {leg['name']:28s} {leg['direction']:7s} {status:12s} "
            f"s={leg['path_m']:.3f}m dth={leg['dtheta_deg']:+.2f}deg "
            f"D=({leg['duty_left']:.1f},{leg['duty_right']:.1f}) "
            f"inl={leg['inliers']} frac={leg['inlier_fraction']:.2f} "
            f"res={leg['median_residual_m']:.3f}"
        )
    fit = result.get("fit", {})
    for direction in ("forward", "reverse"):
        f = fit.get(direction)
        if f:
            lines.append(
                f"Fit {direction:7s}: kL={f['k_left']:.6f} kR={f['k_right']:.6f} "
                f"ratio={f['ratio']:.4f} n={f['n_legs']} rms={f['rms_relative_residual']:.4f}"
            )
        else:
            lines.append(f"Fit {direction:7s}: NONE")
    warnings = list(fit.get("warnings", []))
    if result.get("apply"):
        ap = result["apply"]
        lines.append(f"Apply: dry_run={ap.get('dry_run')} version={ap.get('version')} backup={ap.get('backup')}")
        for d, ch in ap.get("changes", {}).items():
            lines.append(f"  {d}: {ch['before']} -> {ch['after']} (raw {ch['raw']})")
        warnings.extend(ap.get("warnings", []))
    if result.get("error"):
        lines.append(f"ERROR: {result['error']}")
    for w in dict.fromkeys(warnings):
        lines.append(f"WARNING: {w}")
    return "\n".join(lines)


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="LiDAR-anchored NEXUS-4 calibration recalibration")
    sub = parser.add_subparsers(dest="cmd", required=True)
    for name in ("report", "apply"):
        p = sub.add_parser(name)
        p.add_argument("--rides-dir", default=None,
                       help="recorded ride JSONL directory (pass '' to disable default dir)")
        p.add_argument("--manifest", action="append", default=[],
                       help="legacy/saved-scan manifest JSON (repeatable)")
        p.add_argument("--tour-map", default=str(THIS_DIR / "tour_map.json"))
        p.add_argument("--min-inliers", type=int, default=MIN_INLIERS)
        p.add_argument("--min-inlier-fraction", type=float, default=MIN_INLIER_FRACTION)
        p.add_argument("--yaw-search-deg", type=float, default=12.0)
        p.add_argument("--json", action="store_true", help="emit JSON instead of text")
        if name == "apply":
            p.add_argument("--dry-run", action="store_true")
            p.add_argument("--backup-dir", default=None)
            p.add_argument("--max-change", type=float, default=MAX_CHANGE_FRACTION)
            p.add_argument("--report-out", default=None)
    p_b = sub.add_parser("backup")
    p_b.add_argument("--tour-map", default=str(THIS_DIR / "tour_map.json"))
    p_b.add_argument("--backup-dir", default=None)
    p_b.add_argument("--json", action="store_true")
    p_r = sub.add_parser("rollback")
    p_r.add_argument("--tour-map", default=str(THIS_DIR / "tour_map.json"))
    p_r.add_argument("--backup-dir", default=None)
    p_r.add_argument("--backup-file", default=None)
    p_r.add_argument("--json", action="store_true")

    args = parser.parse_args(argv)
    try:
        if args.cmd in ("report", "apply"):
            rides_dir = args.rides_dir
            if rides_dir is None:
                # Default to the standard onboard rides dir only if it exists.
                default = default_rides_dir()
                rides_dir = str(default) if default.exists() else None
            elif rides_dir == "":
                rides_dir = None
            result = run_recalibration(
                rides_dir=rides_dir,
                manifests=list(args.manifest),
                tour_map_path=args.tour_map,
                max_change=getattr(args, "max_change", MAX_CHANGE_FRACTION),
                min_inliers=args.min_inliers,
                min_inlier_fraction=args.min_inlier_fraction,
                apply=(args.cmd == "apply"),
                dry_run=bool(getattr(args, "dry_run", False)),
                backup_dir=getattr(args, "backup_dir", None),
                yaw_search_deg=args.yaw_search_deg,
            )
            if getattr(args, "report_out", None):
                with open(args.report_out, "w", encoding="utf-8") as fh:
                    json.dump(result, fh, indent=2)
            if args.json:
                print(json.dumps(result, indent=2))
            else:
                print(format_report(result))
            if args.cmd == "apply" and result.get("error"):
                return 2
            return 0
        if args.cmd == "backup":
            bf = backup_map(args.tour_map, args.backup_dir)
            if args.json:
                print(json.dumps({"backup": str(bf)}))
            else:
                print(f"backup written: {bf}")
            return 0
        if args.cmd == "rollback":
            bf = rollback_map(args.tour_map, args.backup_dir, args.backup_file)
            if args.json:
                print(json.dumps({"restored_from": str(bf), "tour_map": args.tour_map}))
            else:
                print(f"rollback restored {args.tour_map} from {bf}")
            return 0
    except RecalibrationError as exc:
        if getattr(args, "json", False):
            print(json.dumps({"error": str(exc)}))
        else:
            print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
