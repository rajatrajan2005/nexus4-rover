#!/usr/bin/env python3
"""Lightweight append-only ride recorder for NEXUS-4 runs.

Every run can be recorded as JSONL (one file per run, rotated into
``<run_id>-partNNN.jsonl`` files when ``max_file_bytes`` is reached).
Writing is asynchronous: callers enqueue small JSON-serialisable records
without blocking; a daemon writer thread batches and flushes them. Under
backpressure the oldest queued records are dropped (the control loop is
never delayed). All failures are swallowed and counted so recording can
never break driving.

Typical direct-drive use::

    rec = RideRecorder(rides_dir="~/nexus4/rides", config=cfg)
    run_id = rec.start_run(name="straight_5m", source="direct")
    rec.begin_leg("forward", direction="forward", scan=scan0, pose=pose0)
    rec.log_command(left, right, pose=pose)
    rec.end_leg(scan=scan1, pose=pose1)
    rec.finish_run("ok")
    rec.close()

TourNavigator creates a recorder automatically for real Wi-Fi hardware and
uses ``NullRideRecorder`` for SimHardware/no-hardware tests.
"""
from __future__ import annotations

import hashlib
import json
import os
import queue
import threading
import time
import uuid
from collections import deque
from pathlib import Path
from typing import Any, Iterable

try:
    from wifi_link import encode_drive_pair
except Exception:  # pragma: no cover - import fallback for unusual loaders
    encode_drive_pair = None  # type: ignore[assignment]


def default_rides_dir() -> Path:
    return Path(os.environ.get("NEXUS4_RIDES_DIR", str(Path.home() / "nexus4" / "rides"))).expanduser()


def config_digest(config: Any) -> str:
    """Stable short hash of a config/robot calibration snapshot."""
    try:
        blob = json.dumps(config, sort_keys=True, separators=(",", ":")).encode("utf-8")
        return hashlib.sha256(blob).hexdigest()[:16]
    except Exception:
        return ""


def scan_points(scan: Any, max_points: int = 120, min_range: float = 0.05,
                max_range: float = 12.0) -> list[list[float]]:
    """Return evenly downsampled valid [angle_rad, range_m] pairs.

    Accepts nav_core.LidarScan / RPLidar scan objects (``.readings`` of
    (angle, dist, valid)), saved scan dicts (``{"raw": [[angle, dist], ...]}``),
    or a raw iterable of 2/3-tuples. Never raises on malformed input.
    """
    pts: list[tuple[float, float]] = []
    try:
        if scan is None:
            return []
        if isinstance(scan, dict):
            raw = scan.get("raw", scan.get("points", []))
            iterable = ((p[0], p[1], True) for p in raw if isinstance(p, (list, tuple)) and len(p) >= 2)
        elif hasattr(scan, "readings"):
            iterable = scan.readings
        else:
            iterable = scan
        for item in iterable:
            try:
                if len(item) >= 3:
                    a, d, ok = item[0], item[1], item[2]
                    if not ok or d is None:
                        continue
                else:
                    a, d = item[0], item[1]
                a = float(a)
                d = float(d)
                if min_range < d < max_range:
                    pts.append((a, d))
            except Exception:
                continue
    except Exception:
        return []
    if max_points > 0 and len(pts) > max_points:
        # Keep evenly spaced points across the scan (preserves angular coverage).
        step = len(pts) / float(max_points)
        pts = [pts[int(i * step)] for i in range(max_points)]
    return [[round(a, 4), round(d, 3)] for a, d in pts]


def _pose_fields(pose: Any) -> dict[str, Any] | None:
    if pose is None:
        return None
    try:
        if hasattr(pose, "x") and hasattr(pose, "y") and hasattr(pose, "theta"):
            return {"x": round(float(pose.x), 4), "y": round(float(pose.y), 4),
                    "theta": round(float(pose.theta), 5)}
        if isinstance(pose, (list, tuple)) and len(pose) >= 3:
            return {"x": round(float(pose[0]), 4), "y": round(float(pose[1]), 4),
                    "theta": round(float(pose[2]), 5)}
        if isinstance(pose, dict):
            return {k: round(float(pose[k]), 5) for k in ("x", "y", "theta") if k in pose}
    except Exception:
        return None
    return None


class NullRideRecorder:
    """No-op recorder used by SimHardware/tests/disabled configs."""

    enabled = False

    def __init__(self, *_: Any, **__: Any):
        self.run_id: str | None = None
        self.leg_id: str | None = None
        self.stats: dict[str, int] = {
            "queued": 0, "dropped": 0, "written": 0, "errors": 0, "files": 0,
        }

    def start_run(self, *_: Any, **__: Any) -> str:
        return ""

    def record(self, *_: Any, **__: Any) -> bool:
        return False

    def log_scan(self, *_: Any, **__: Any) -> bool:
        return False

    def log_command(self, *_: Any, **__: Any) -> bool:
        return False

    def log_pose(self, *_: Any, **__: Any) -> bool:
        return False

    def log_health(self, *_: Any, **__: Any) -> bool:
        return False

    def log_scan_match(self, *_: Any, **__: Any) -> bool:
        return False

    def begin_leg(self, *_: Any, **__: Any) -> str:
        return ""

    def end_leg(self, *_: Any, **__: Any) -> bool:
        return False

    def finish_run(self, *_: Any, **__: Any) -> bool:
        return False

    def close(self, *_: Any, **__: Any) -> None:
        pass

    def __enter__(self) -> "NullRideRecorder":
        return self

    def __exit__(self, *_: Any) -> None:
        self.close()


class RideRecorder:
    """Append-only JSONL ride recorder with async drop-oldest queue."""

    enabled = True

    def __init__(
        self,
        rides_dir: str | os.PathLike[str] | None = None,
        *,
        config: dict[str, Any] | None = None,
        queue_max: int = 512,
        batch_size: int = 32,
        flush_interval_s: float = 0.25,
        max_file_bytes: int = 5 * 1024 * 1024,
        max_points: int = 120,
        clock: Any = time.time,
    ):
        self.rides_dir = Path(rides_dir).expanduser() if rides_dir is not None else default_rides_dir()
        self.config = config
        self.queue_max = max(1, int(queue_max))
        self.batch_size = max(1, int(batch_size))
        self.flush_interval_s = max(0.001, float(flush_interval_s))
        self.max_file_bytes = max(256, int(max_file_bytes))
        self.max_points = max(1, int(max_points))
        self._clock = clock
        self._q: deque[dict[str, Any]] = deque()
        self._cond = threading.Condition()
        self._stop = threading.Event()
        self._dropped = 0
        self._written = 0
        self._errors = 0
        self._files_opened = 0
        self._seq = 0
        self._run_counter = 0
        self._leg_counter = 0
        self._run_id: str | None = None
        self._active_leg: dict[str, Any] | None = None
        self._open_files: dict[tuple[str, int], Any] = {}
        self._part_sizes: dict[tuple[str, int], int] = {}
        self._thread: threading.Thread | None = None
        try:
            self.rides_dir.mkdir(parents=True, exist_ok=True)
        except Exception:
            self._errors += 1
        if not self._stop.is_set():
            self._thread = threading.Thread(target=self._writer_loop, name="ride-recorder", daemon=True)
            self._thread.start()

    # ------------------------------------------------------------------ helpers
    @property
    def stats(self) -> dict[str, int]:
        with self._cond:
            return {
                "queued": len(self._q),
                "dropped": self._dropped,
                "written": self._written,
                "errors": self._errors,
                "files": self._files_opened,
            }

    def _next_seq(self) -> int:
        with self._cond:
            self._seq += 1
            return self._seq

    def _enqueue(self, record: dict[str, Any]) -> bool:
        if self._stop.is_set():
            return False
        try:
            with self._cond:
                if len(self._q) >= self.queue_max:
                    self._q.popleft()
                    self._dropped += 1
                self._q.append(record)
                self._cond.notify()
            return True
        except Exception:
            with self._cond:
                self._errors += 1
            return False

    def _make_record(self, etype: str, fields: dict[str, Any] | None = None) -> dict[str, Any]:
        rec: dict[str, Any] = {
            "ts": round(float(self._clock()), 4),
            "run_id": self._run_id,
            "seq": self._next_seq(),
            "type": etype,
        }
        if fields:
            rec.update(fields)
        return rec

    # --------------------------------------------------------------- public API
    def start_run(self, meta: dict[str, Any] | None = None, *, config: dict[str, Any] | None = None,
                  source: str = "", name: str = "") -> str:
        cfg = config if config is not None else self.config
        with self._cond:
            self._run_counter += 1
            counter = self._run_counter
            self._active_leg = None
        stamp = time.strftime("%Y%m%d-%H%M%S", time.gmtime(float(self._clock())))
        self._run_id = f"run-{stamp}-{os.getpid()}-{counter:03d}-{uuid.uuid4().hex[:6]}"
        robot = {}
        version = None
        if isinstance(cfg, dict):
            robot = cfg.get("robot", {}) if isinstance(cfg.get("robot", {}), dict) else {}
            version = cfg.get("calibration_version", robot.get("calibration_version"))
        elif isinstance(cfg, dict) is False and cfg is not None:
            robot = {}
        fields: dict[str, Any] = {
            "source": source,
            "name": name,
            "config_version": version,
            "config_digest": config_digest(cfg),
            "robot": robot,
        }
        if meta:
            fields["meta"] = meta
        self._enqueue(self._make_record("run_start", fields))
        return self._run_id

    def record(self, etype: str, **fields: Any) -> bool:
        try:
            return self._enqueue(self._make_record(etype, fields))
        except Exception:
            return False

    def log_scan(self, scan: Any, pose: Any = None, kind: str = "", max_points: int | None = None,
                 **extra: Any) -> bool:
        try:
            pts = scan_points(scan, self.max_points if max_points is None else int(max_points))
            fields: dict[str, Any] = {
                "kind": kind,
                "n_points": len(pts),
                "points": pts,
            }
            p = _pose_fields(pose)
            if p is not None:
                fields["pose"] = p
            if extra:
                fields.update(extra)
            return self._enqueue(self._make_record("scan", fields))
        except Exception:
            return False

    def log_command(self, left: int, right: int, pose: Any = None, *, t_r: tuple[int, int] | None = None,
                    dt: float | None = None, **extra: Any) -> bool:
        try:
            left_i = int(left)
            right_i = int(right)
            if t_r is not None:
                t, r = int(t_r[0]), int(t_r[1])
            elif encode_drive_pair is not None:
                t, r = encode_drive_pair(left_i, right_i)
            else:
                t = int(round((left_i + right_i) / 2.0))
                r = int(round((left_i - right_i) / 2.0))
            fields: dict[str, Any] = {
                "left": left_i,
                "right": right_i,
                "t": t,
                "r": r,
                "actual_left": t + r,
                "actual_right": t - r,
            }
            if dt is not None:
                fields["dt"] = round(float(dt), 5)
            p = _pose_fields(pose)
            if p is not None:
                fields["pose"] = p
            if extra:
                fields.update(extra)
            return self._enqueue(self._make_record("command", fields))
        except Exception:
            return False

    def log_pose(self, pose: Any, **extra: Any) -> bool:
        p = _pose_fields(pose)
        if p is None:
            return False
        fields: dict[str, Any] = {"pose": p}
        fields.update(extra)
        return self._enqueue(self._make_record("pose", fields))

    def log_health(self, health: Any, **extra: Any) -> bool:
        try:
            fields: dict[str, Any] = {}
            if isinstance(health, dict):
                fields["health"] = health
                fields["rssi"] = health.get("rssi")
                fields["state"] = health.get("s", health.get("state"))
            else:
                fields["health"] = str(health)
            if extra:
                fields.update(extra)
            return self._enqueue(self._make_record("health", fields))
        except Exception:
            return False

    def log_scan_match(self, info: dict[str, Any] | None, pose: Any = None, **extra: Any) -> bool:
        fields: dict[str, Any] = {"accepted": info is not None}
        if info:
            for k in ("dx", "dy", "dtheta", "score_before", "score_after", "n_points"):
                if k in info:
                    fields[k] = info[k]
        p = _pose_fields(pose)
        if p is not None:
            fields["pose"] = p
        if extra:
            fields.update(extra)
        return self._enqueue(self._make_record("scan_match", fields))

    def begin_leg(self, name: str = "", *, direction: str = "", target_distance_m: float | None = None,
                  scan: Any = None, pose: Any = None, **meta: Any) -> str:
        with self._cond:
            self._leg_counter += 1
            lid = f"leg-{self._leg_counter:03d}"
            start_ts = round(float(self._clock()), 4)
            self._active_leg = {"leg_id": lid, "start_ts": start_ts, "name": name, "run_id": self._run_id}
        fields: dict[str, Any] = {"leg_id": lid, "name": name, "direction": direction, "start_ts": start_ts}
        if target_distance_m is not None:
            fields["target_distance_m"] = float(target_distance_m)
        p = _pose_fields(pose)
        if p is not None:
            fields["pose"] = p
        if scan is not None:
            fields["scan"] = scan_points(scan, self.max_points)
        if meta:
            fields.update(meta)
        self._enqueue(self._make_record("leg_start", fields))
        return lid

    def end_leg(self, reason: str = "ok", *, scan: Any = None, pose: Any = None, **meta: Any) -> bool:
        with self._cond:
            active = self._active_leg
            self._active_leg = None
        now = round(float(self._clock()), 4)
        fields: dict[str, Any] = {"leg_id": active["leg_id"] if active else None, "reason": reason,
                                  "end_ts": now}
        if active:
            fields["duration_s"] = round(max(0.0, now - float(active.get("start_ts", now))), 4)
        p = _pose_fields(pose)
        if p is not None:
            fields["pose"] = p
        if scan is not None:
            fields["scan"] = scan_points(scan, self.max_points)
        if meta:
            fields.update(meta)
        return self._enqueue(self._make_record("leg_end", fields))

    def finish_run(self, reason: str = "done", **fields: Any) -> bool:
        with self._cond:
            self._active_leg = None
        rec_fields: dict[str, Any] = {"reason": reason}
        rec_fields.update(fields)
        ok = self._enqueue(self._make_record("run_end", rec_fields))
        self._run_id = None
        return ok

    def close(self, timeout: float = 2.0) -> None:
        self._stop.set()
        with self._cond:
            self._cond.notify_all()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=timeout)
        # Close any files still open (writer normally closed them).
        for fh in list(self._open_files.values()):
            try:
                fh.flush()
                fh.close()
            except Exception:
                pass
        self._open_files.clear()

    def __enter__(self) -> "RideRecorder":
        return self

    def __exit__(self, *_: Any) -> None:
        self.close()

    # ------------------------------------------------------------------- writer
    def _file_for(self, run_id: str, line_len: int):
        key_base = run_id or "unknown-run"
        part = 0
        # Find latest open part for this run.
        existing = [p for (rid, p) in self._open_files.keys() if rid == key_base]
        if existing:
            part = max(existing)
        key = (key_base, part)
        fh = self._open_files.get(key)
        size = self._part_sizes.get(key, 0)
        if fh is None:
            path = self.rides_dir / f"{key_base}-part{part:03d}.jsonl"
            try:
                size = path.stat().st_size if path.exists() else 0
            except Exception:
                size = 0
            try:
                fh = open(path, "a", encoding="utf-8")
                self._open_files[key] = fh
                self._part_sizes[key] = size
                if size == 0:
                    self._files_opened += 1
            except Exception:
                self._errors += 1
                return None, 0
        if size > 0 and size + line_len > self.max_file_bytes:
            try:
                fh.close()
            except Exception:
                pass
            self._open_files.pop(key, None)
            part += 1
            key = (key_base, part)
            path = self.rides_dir / f"{key_base}-part{part:03d}.jsonl"
            try:
                fh = open(path, "a", encoding="utf-8")
                self._open_files[key] = fh
                self._part_sizes[key] = 0
                size = 0
                self._files_opened += 1
            except Exception:
                self._errors += 1
                return None, 0
        return key, size

    def _write_batch(self, batch: list[dict[str, Any]]) -> None:
        for rec in batch:
            try:
                line = json.dumps(rec, separators=(",", ":"), ensure_ascii=False) + "\n"
                line_len = len(line.encode("utf-8"))
                key, size = self._file_for(str(rec.get("run_id") or ""), line_len)
                if key is None:
                    continue
                fh = self._open_files[key]
                fh.write(line)
                self._part_sizes[key] = size + line_len
                with self._cond:
                    self._written += 1
            except Exception:
                with self._cond:
                    self._errors += 1
        # Flush all open files once per batch.
        for fh in list(self._open_files.values()):
            try:
                fh.flush()
            except Exception:
                with self._cond:
                    self._errors += 1

    def _writer_loop(self) -> None:
        batch: list[dict[str, Any]] = []
        next_flush = time.monotonic() + self.flush_interval_s
        while True:
            with self._cond:
                if not self._q and not self._stop.is_set():
                    now = time.monotonic()
                    wait = max(0.0, min(self.flush_interval_s, next_flush - now))
                    if wait > 0:
                        self._cond.wait(timeout=wait)
                while self._q and len(batch) < self.batch_size:
                    batch.append(self._q.popleft())
                stopping = self._stop.is_set() and not self._q
            now = time.monotonic()
            if batch and (len(batch) >= self.batch_size or now >= next_flush or self._stop.is_set()):
                self._write_batch(batch)
                batch = []
                next_flush = time.monotonic() + self.flush_interval_s
            if stopping and not batch:
                break
            if self._stop.is_set() and not self._q and not batch:
                break
            if not batch and not self._q:
                time.sleep(0.002)


def iter_jsonl(path: str | os.PathLike[str]) -> Iterable[dict[str, Any]]:
    """Yield parsed records from a JSONL file or directory of *.jsonl."""
    p = Path(path).expanduser()
    files = sorted(p.glob("*.jsonl")) if p.is_dir() else [p]
    for f in files:
        try:
            with open(f, "r", encoding="utf-8", errors="replace") as fh:
                for line in fh:
                    line = line.strip()
                    if not line:
                        continue
                    try:
                        rec = json.loads(line)
                        if isinstance(rec, dict):
                            yield rec
                    except Exception:
                        continue
        except Exception:
            continue


def load_run_records(path: str | os.PathLike[str]) -> list[dict[str, Any]]:
    return list(iter_jsonl(path))
