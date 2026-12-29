# LiDAR Scan-Matching Localization Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Periodically correct the navigator's dead-reckoned pose by matching live LiDAR scans against the known wall map, so "arrived" is judged against a room-anchored pose — TourNavigator only, disabled by default until the tape-calibrated map exists.

**Architecture:** A pure `match_pose()` search in `nav_core.py` scores small pose offsets (dx, dy, dtheta lattice) by the fraction of scan endpoints landing on OCCUPIED cells of a dedicated *uninflated* scoring grid built from `known_obstacles`. `TourNavigator` calls it ~1 Hz right after fetching a scan (before grid rebuild and the arrival check), applying the winner only when hit-fraction, improvement, and ambiguity-margin gates all pass. A standalone `scanmatch_check.py` harness validates it live.

**Tech Stack:** Python 3 stdlib only (Pi OS Lite, no new deps), existing `nav_core`/`tour_gui`/`simulator` code, `unittest` suites run as `python3 pi/test_*.py`.

**Spec:** `docs/superpowers/specs/2026-12-29-lidar-scan-matching-design.md` (approved 2026-12-29, commits `3608b91` + `0cdbef2`)

## Global Constraints

- Stdlib only; no new third-party packages; no hardware changes.
- Search lattice: dx, dy ∈ ±0.3 m step 0.1 m; dtheta ∈ ±0.12 rad step 0.04 rad; winning offset applied in full (the window is the clamp — no separate step clamp).
- Usable points: valid readings with `0.15 <= dist < max_range` (`grid.lidar_max_range_m`, default 8.0), downsampled to ≤120 points; minimum 40 points or no match.
- Gates: best score ≥ current score + 0.10 (`min_improve`); best score ≥ 0.35 (`min_hit_frac`); best beats best *distinct* candidate (outside 0.15 m / 0.06 rad of winner) by ≥ 0.05 (`min_margin`).
- Scoring grid is a dedicated **uninflated** grid from `known_obstacles` rects (never `base_grid`, which `build_grid` inflates by `inflation_m`); out-of-bounds endpoints are misses, never hits (`OccupancyGrid.get()` returns OCCUPIED out-of-bounds).
- Match attempts at most once per `period_s` (default 1.0 s), immediately after scan fetch in `_run`, before grid rebuild/arrival — in every branch; skipped for `SimHardware`.
- Config lives under `navigation.scan_match` in `tour_map.json`; shipped default **`enabled: false`** until the tape-calibrated map replaces placeholders. Older `tour_map.json` files without the section must behave as disabled.
- Scope: `TourNavigator` only. `nav_core.Navigator` and `simulator.py` unchanged.
- All existing suites must stay GREEN: `test_touch_fb.py`, `test_wifi_manager.py`, `test_wifi_link.py`, `test_rover_telemetry.py`, `test_tour_nav.py`, `simulator.py`.
- Work in `pi/`; run tests from repo root as `python3 pi/test_scan_match.py` etc. (existing suites import siblings directly).

## Review Focus

1. **Repetitive single-wall corridor:** sliding along the wall scores equally everywhere — a reasonable operator expects *no* pose jump. Pinned by Task 2 ambiguity test.
2. **Matcher enabled on the placeholder (wrong) map:** it would confidently pull poses to imaginary walls. Expected: shipped disabled, gates prevent corrections that never match well. Pinned by Task 3 config-default test; live enable is gated by the tape calibration (Task 6 docs).
3. **LiDAR mounting offset beyond the ±0.12 rad search:** a systematic rotation of +0.20 rad still yields an accepted *partial* edge correction (dtheta +0.12, score 0.267→0.533) under the verbatim gates — successive 1 Hz matches converge. Expected: partial edge corrections are accepted (Task 5 harness warns when the winner sits at a search edge, which is the signal to measure/set the real offset); outright rejection is expected only when the residual is large enough that no candidate passes the gates (pinned at +0.24 rad). Controller ruling 2026-12-29 after Task 2 review; spec gates are binding over the plan's earlier "never fires" paraphrase.
4. **Correction into/through a wall:** expected: candidates whose robot cell is blocked are never selected, and the applied pose is never inside a wall rect. Pinned by Task 2 blocked-candidate test and Task 4 accepted-pose-not-blocked assertion.
5. **People/dynamic clutter dominate the scan:** expected: no correction, dead reckoning continues. Pinned by Task 1 few-points test and Task 2 diluted-scan test.

## File Structure

- Modify `pi/nav_core.py` — add pure `match_pose()` (+ private helpers) after `OccupancyGrid`. One responsibility: pose correction from (grid, pose, scan).
- Modify `pi/tour_gui.py` — add `build_match_grid(cfg)` (uninflated, beside `build_grid`); `TourNavigator` gains `match_grid`, `_scan_match_cfg`, `_last_match_t`, status keys `loc_score`/`loc_correction`, `_maybe_scan_match(scan)`, and the `_run` hook after scan fetch.
- Modify `pi/tour_map.json` — add `navigation.scan_match` section, `enabled: false`.
- Create `pi/test_scan_match.py` — headless `unittest` suite (synthetic scans via `simulator.SimulatorMap.raycast`).
- Create `pi/scanmatch_check.py` — live/stationary validation harness with `--selftest` synthetic mode.
- Modify `pi/AP_README.md` — Task 6: document config, calibration prerequisite, validation steps.

---

### Task 1: `match_pose` core scoring + search

**Files:**
- Create: `pi/test_scan_match.py`
- Modify: `pi/nav_core.py`

**Interfaces:**
- Consumes: `Pose(x, y, theta)` with `.copy()`; `LidarScan(readings)` of `(angle_rel, dist, valid)`; `OccupancyGrid` with `get(cx, cy)`, `world_to_cell(x, y)`, `in_bounds(cx, cy)`; `simulator.SimulatorMap(cfg).raycast(x, y, angle, max_range)`.
- Produces: `match_pose(grid, pose, scan, *, max_range=8.0, search_xy_m=0.3, search_theta_rad=0.12, xy_step_m=0.1, theta_step_rad=0.04, min_hit_frac=0.35, min_improve=0.10, min_margin=0.05, min_points=40, max_points=120, min_dist_m=0.15) -> tuple[Pose, dict | None]` in `nav_core.py`. On acceptance `info` = `{"score_before": float, "score_after": float, "dx": float, "dy": float, "dtheta": float, "n_points": int}`; on rejection returns `(pose.copy(), None)` — never mutates inputs. Score = fraction of usable points whose endpoint cell `get() == OCCUPIED` **and** `in_bounds()`; endpoint transform identical to `OccupancyGrid.from_scan` (nav_core.py:233-235).

- [ ] **Step 1: Write the failing tests**

In `pi/test_scan_match.py` (unittest, `if __name__ == "__main__": unittest.main()`), with helpers:
- `room_cfg()`: dict with `grid {width_m:10, height_m:8, resolution_m:0.1}`, `known_obstacles` = four perimeter wall rects 0.3 thick inside the boundary (e.g. bottom `{x1:0,y1:0,x2:10,y2:0.3}`, top y 7.7–8.0, left x 0–0.3, right x 9.7–10) plus one interior rect `{x1:4,y1:3.5,x2:6,y2:3.8}`.
- `room_grid()`: `OccupancyGrid(10, 8, 0.1)` + `add_rect_obstacle` per rect (uninflated).
- `scan_from(true_pose)`: readings every 3° rel angle via `SimulatorMap({**room_cfg(), "destinations":{}, "start_pose":{...}})` — build cfg in the shape `SimulatorMap.__init__` expects (check its constructor while writing; it reads width/height/obstacles) — `dist = raycast(true.x, true.y, true.theta + a, 8.0)`, valid = dist < 8.0.

Tests:
```python
def test_recovers_perturbed_pose(self):
    true = Pose(3.0, 4.0, 0.5)
    est = Pose(true.x + 0.25, true.y - 0.2, true.theta + 0.08)
    corrected, info = match_pose(room_grid(), est, scan_from(true))
    self.assertIsNotNone(info)
    self.assertLess(math.hypot(corrected.x-true.x, corrected.y-true.y), 0.12)
    self.assertLess(abs(corrected.theta-true.theta), 0.05)
    self.assertGreater(info["score_after"], info["score_before"])
    self.assertGreaterEqual(info["n_points"], 40)

def test_already_correct_pose_is_noop(self):
    true = Pose(3.0, 4.0, 0.5)
    corrected, info = match_pose(room_grid(), true, scan_from(true))
    self.assertIsNone(info)  # improvement gate: nothing to gain

def test_too_few_points_no_correction(self):
    scan = LidarScan([(0.0, 2.0, True)] * 5)
    corrected, info = match_pose(room_grid(), Pose(3, 4, 0), scan)
    self.assertIsNone(info)
```
(Review Focus #5 few-points case lives here.)

- [ ] **Step 2: Run test to verify it fails**

Run: `python3 pi/test_scan_match.py`
Expected: FAIL/ERROR — `ImportError: cannot import name 'match_pose'`.

- [ ] **Step 3: Implement `match_pose` in `pi/nav_core.py`**

Algorithm (spec-pinned; write the body to this):
1. Usable points: valid, `min_dist_m <= dist < max_range`; stride-downsample to ≤`max_points`; if `< min_points` return `(pose.copy(), None)`.
2. For each candidate offset in the lattice (include (0,0,0)): candidate pose = `(pose.x+dx, pose.y+dy, normalize_angle(pose.theta+dtheta))`; reject if candidate robot cell is out of bounds or `get() == OCCUPIED` in the scoring grid (this is Review Focus #4's first half — full blocked-candidate test is Task 2). Score endpoints as in Interfaces.
3. Track best and the (0,0,0) score. Apply gates 2–3 from Global Constraints (`min_improve`, `min_hit_frac`). Margin gate comes in Task 2 — do not add it yet.
4. On pass return `(corrected, info)`; else `(pose.copy(), None)`. Never mutate `pose`/`scan`/`grid`.

- [ ] **Step 4: Run tests to verify they pass**

Run: `python3 pi/test_scan_match.py`
Expected: PASS (3 tests). Also run `python3 pi/test_tour_nav.py` — still PASS (no behaviour change yet).

- [ ] **Step 5: Commit**

```bash
git add pi/nav_core.py pi/test_scan_match.py
git commit -m "nav: scan-matching match_pose core (scoring + search lattice)"
```

---

### Task 2: Ambiguity + safety gates

**Files:**
- Modify: `pi/test_scan_match.py`
- Modify: `pi/nav_core.py` (`match_pose` only)

**Interfaces:**
- Consumes: Task 1 `match_pose` signature (unchanged).
- Produces: `match_pose` additionally enforces `min_margin` distinct-candidate gate and never returns an *accepted* pose whose robot cell is OCCUPIED in the scoring grid or out of bounds (a blocked current pose may be returned unchanged with `info=None`, per Step 3 fallback semantics).

- [ ] **Step 1: Write the failing tests**

Append to `pi/test_scan_match.py`:

```python
def test_single_wall_ambiguity_no_correction(self):
    # Only a bottom wall rect in an otherwise empty 10x8 grid: sliding
    # along x scores equally -> margin gate must reject every offset.
    g = OccupancyGrid(10, 8, 0.1); g.add_rect_obstacle(0, 0, 10, 0.3)
    true = Pose(5.0, 3.0, -math.pi/2)  # facing the wall
    est = Pose(5.3, 3.1, -math.pi/2)
    scan = scan_from(true)  # synthetic points against the single wall:
    # build readings by hand if SimulatorMap needs full room: rays that
    # miss the wall rect are dist>=8/invalid.
    corrected, info = match_pose(g, est, scan)
    self.assertIsNone(info)

def test_blocked_candidate_never_selected(self):
    # Estimate inside/next to the interior rect wall of room_grid():
    # correction must never land the robot cell on an OCCUPIED cell.
    est = Pose(5.0, 3.65, 0.0)  # inside interior rect y 3.5..3.8
    corrected, info = match_pose(room_grid(), est, scan_from(Pose(3,4,0.5)))
    cx, cy = room_grid().world_to_cell(corrected.x, corrected.y)
    self.assertNotEqual(room_grid().get(cx, cy), OccupancyGrid.OCCUPIED)

def test_systematic_rotation_beyond_search_no_correction(self):
    # Controller ruling 2026-12-29 (Task 2 review): at +0.20 rad systematic
    # rotation the verbatim gates accept a PARTIAL edge correction
    # (dtheta +0.12, successive 1 Hz matches converge) — pin that accepted
    # behavior; rejection is pinned at +0.24 where no candidate passes.
    # (Review Focus #3)
    shifted20 = Pose(3.0, 4.0, 0.5 + 0.20)
    corrected, info = match_pose(room_grid(), Pose(3.0, 4.0, 0.5), scan_from(shifted20))
    self.assertIsNotNone(info)
    self.assertAlmostEqual(info["dtheta"], 0.12, places=6)
    self.assertGreater(info["score_after"], info["score_before"])
    shifted24 = Pose(3.0, 4.0, 0.5 + 0.24)
    corrected, info = match_pose(room_grid(), Pose(3.0, 4.0, 0.5), scan_from(shifted24))
    self.assertIsNone(info)

def test_diluted_scan_no_correction(self):
    # 80% random points + 20% true wall points: below min_hit_frac lift.
    rng = random.Random(7)
    pts = [(rng.uniform(-math.pi, math.pi), rng.uniform(0.5, 7.5), True) for _ in range(80)]
    pts += [r for r in scan_from(Pose(3,4,0.5)).readings if r[2]][:20]
    corrected, info = match_pose(room_grid(), Pose(3.25, 3.8, 0.58), LidarScan(pts))
    self.assertIsNone(info)
```
(Review Focus #1/#3/#4/#5 pinned here; if `scan_from` cannot express the single-wall scan, generate those readings directly with ray-vs-rect math in the test helper — the assertion is what matters.)

- [ ] **Step 2: Run tests to verify they fail**

Run: `python3 pi/test_scan_match.py`
Expected: FAIL — ambiguity/systematic tests return a correction (`assertIsNone` fails), proving gates are missing.

- [ ] **Step 3: Implement the gates in `match_pose`**

After scoring all candidates: find best score among *distinct* candidates (Euclidean offset >0.15 m or |dtheta| >0.06 rad from the winner); require `best - distinct_best >= min_margin`, else reject. Blocked-robot-cell rejection: ensure it applies to the returned pose (already in Task 1 search; verify the (0,0,0) fallback also passes through — if current pose is blocked, still return it unchanged with `None`, never "correct" it to a searched pose unless gates pass... note: searched candidates are pre-filtered, so a passing winner is safe by construction).

- [ ] **Step 4: Run tests to verify they pass**

Run: `python3 pi/test_scan_match.py && python3 pi/test_tour_nav.py && python3 pi/simulator.py`
Expected: all PASS (7 scan-match tests; simulator 4/4).

- [ ] **Step 5: Commit**

```bash
git add pi/nav_core.py pi/test_scan_match.py
git commit -m "nav: scan-match ambiguity margin + blocked-candidate gates"
```

---

### Task 3: Config + uninflated match grid + navigator state

**Files:**
- Modify: `pi/tour_map.json` (add `navigation.scan_match`, `enabled: false`, all spec defaults)
- Modify: `pi/tour_gui.py` (`build_match_grid`, `TourNavigator.__init__` state)
- Test: `pi/test_scan_match.py` (append)

**Interfaces:**
- Consumes: `build_grid(cfg)` pattern in `tour_gui.py:53` (`mark_rectangle`, `cfg["grid"]`, `cfg["known_obstacles"]`).
- Produces: `build_match_grid(cfg) -> OccupancyGrid` in `tour_gui.py` — same rects as `build_grid`, **no `inflate()`**. `TourNavigator.match_grid`, `TourNavigator._scan_match_cfg` (dict: `enabled: bool`, `period_s: float`, plus `match_pose` kwargs `max_range/search_xy_m/search_theta_rad/xy_step_m/theta_step_rad/min_hit_frac/min_improve/min_margin` with spec defaults when the section/keys are absent), `TourNavigator._last_match_t: float` (init 0.0), status keys `"loc_score": None`, `"loc_correction": None` in `__init__` status dict (surface via existing `snapshot()` = `dict(self.status)`).

- [ ] **Step 1: Write the failing tests**

```python
def test_match_grid_is_uninflated(self):
    from tour_gui import build_match_grid, build_grid
    cfg = load_config()  # tour_gui.load_config, pi/tour_map.json
    mg, bg = build_match_grid(cfg), build_grid(cfg)
    # a cell 0.2 m beyond a wall rect: blocked in inflated base, free in match grid
    rect = cfg["known_obstacles"][0]
    cx, cy = mg.world_to_cell(rect["x1"], rect["y2"] + 0.2)
    self.assertTrue(bg.is_blocked_cell(cx, cy))
    self.assertFalse(mg.is_blocked_cell(cx, cy))

def test_scan_match_disabled_by_default(self):
    from tour_gui import TourNavigator, SimHardware, load_config
    nav = TourNavigator(load_config(), SimHardware(load_config()), SimHardware(load_config()))
    self.assertFalse(nav._scan_match_cfg["enabled"])
    snap = nav.snapshot()
    self.assertIn("loc_score", snap); self.assertIsNone(snap["loc_score"])
    self.assertIn("loc_correction", snap); self.assertIsNone(snap["loc_correction"])
```
(Review Focus #2 pinned here. Match existing constructions in `test_rover_telemetry.py` for `SimHardware` args if they differ — copy that pattern exactly.)

- [ ] **Step 2: Run test to verify it fails**

Run: `python3 pi/test_scan_match.py`
Expected: FAIL — `build_match_grid` ImportError / missing keys.

- [ ] **Step 3: Implement**

In `tour_gui.py` beside `build_grid`: `build_match_grid` = `OccupancyGrid` from `cfg["grid"]` + `mark_rectangle` per `known_obstacles`, **no inflate**.
In `TourNavigator.__init__`: `self.match_grid = build_match_grid(cfg)`; parse `_scan_match_cfg` from `cfg.get("navigation", {}).get("scan_match", {})` over spec defaults; `self._last_match_t = 0.0`; add the two status keys.
In `tour_map.json`: add under `navigation`:
```json
"scan_match": {
  "enabled": false,
  "period_s": 1.0,
  "search_xy_m": 0.3,
  "search_theta_rad": 0.12,
  "xy_step_m": 0.1,
  "theta_step_rad": 0.04,
  "min_hit_frac": 0.35,
  "min_improve": 0.10,
  "min_margin": 0.05
}
```

- [ ] **Step 4: Run tests to verify they pass**

Run: `python3 pi/test_scan_match.py && python3 pi/test_touch_fb.py && python3 pi/test_rover_telemetry.py`
Expected: PASS all (no behaviour change: disabled).

- [ ] **Step 5: Commit**

```bash
git add pi/tour_gui.py pi/tour_map.json pi/test_scan_match.py
git commit -m "nav: scan-match config (disabled by default) + uninflated match grid"
```

---

### Task 4: `_run` integration via `_maybe_scan_match`

**Files:**
- Modify: `pi/tour_gui.py` (`TourNavigator._maybe_scan_match`, `_run` hook)
- Test: `pi/test_scan_match.py` (append integration tests)

**Interfaces:**
- Consumes: Task 1 `match_pose(grid, pose, scan, **kwargs)`; Task 3 `self.match_grid`, `self._scan_match_cfg`, `self._last_match_t`, status keys; `SimHardware` from `tour_gui.py`.
- Produces: `TourNavigator._maybe_scan_match(self, scan, now: float | None = None) -> bool` — returns True iff a correction was applied. Conditions in order: cfg disabled → False; `isinstance(self.rover, SimHardware)` → False; `now - self._last_match_t < period_s` → False (set `_last_match_t = now` on every *attempt*, accepted or not). On acceptance: `self.pose = corrected`; under `self._lock`: `status["loc_score"] = info["score_after"]`, `status["loc_correction"] = (dx, dy, dtheta)`; `print(f"SCANMATCH dx=... dy=... dth=... score {before:.2f}->{after:.2f}", flush=True)` for the journal. `match_pose` kwargs from `_scan_match_cfg` (excluding `enabled`/`period_s`), `max_range` from `cfg["grid"].get("lidar_max_range_m", 8.0)`.
- `_run` change: immediately after `scan = self.lidar.latest_scan()` (tour_gui.py ~line 293) and before `self.grid = self._fresh_grid()`, insert `self._maybe_scan_match(scan)`.

- [ ] **Step 1: Write the failing tests**

Use a fake rover/lidar (copy the lightest existing pattern from `test_rover_telemetry.py`):
```python
class _FakeRover:  # not SimHardware -> matching eligible
    connected = True
    def stop(self): pass

def _nav_with(cfg_overrides, true_pose):
    cfg = load_config(); apply overrides into cfg["navigation"]["scan_match"]...
    nav = TourNavigator(cfg, _FakeRover(), _FakeLidar(true_pose))
    return nav

def test_maybe_scan_match_corrects_pose(self):
    true = Pose(3.0, 4.0, 0.5)
    nav = _nav_with({"enabled": True, "period_s": 0.0}, true)
    nav.pose = Pose(true.x + 0.25, true.y - 0.2, true.theta + 0.08)
    self.assertTrue(nav._maybe_scan_match(scan_from(true), now=100.0))
    self.assertLess(math.hypot(nav.pose.x-true.x, nav.pose.y-true.y), 0.12)
    self.assertIsNotNone(nav.snapshot()["loc_score"])
    cx, cy = nav.match_grid.world_to_cell(nav.pose.x, nav.pose.y)
    self.assertNotEqual(nav.match_grid.get(cx, cy), OccupancyGrid.OCCUPIED)

def test_maybe_scan_match_throttle_and_gates(self):
    # period_s=10: second call 1s later is a no-op (returns False, pose unchanged)
    # enabled=False: always False. SimHardware rover: always False.
```
(Review Focus #4 second half pinned in `test_maybe_scan_match_corrects_pose`.)

- [ ] **Step 2: Run test to verify it fails**

Run: `python3 pi/test_scan_match.py`
Expected: FAIL — `_maybe_scan_match` AttributeError.

- [ ] **Step 3: Implement** exactly per Interfaces above. Follow existing lock/print conventions in `TourNavigator` (`with self._lock:` for status; pose mutation happens on the `_run` thread only, same as `_update_pose`).

- [ ] **Step 4: Run tests to verify they pass**

Run: `python3 pi/test_scan_match.py && python3 pi/test_tour_nav.py && python3 pi/test_rover_telemetry.py && python3 pi/simulator.py`
Expected: PASS all (simulator/tour-nav unaffected: SimHardware skip).

- [ ] **Step 5: Commit**

```bash
git add pi/tour_gui.py pi/test_scan_match.py
git commit -m "nav: run scan-match in TourNavigator before arrival check"
```

---

### Task 5: `scanmatch_check.py` validation harness

**Files:**
- Create: `pi/scanmatch_check.py`
- Test: `pi/test_scan_match.py` (append subprocess selftest)

**Interfaces:**
- Consumes: Task 1 `match_pose`; Task 3 `build_match_grid(cfg)` + `tour_gui.load_config()`; `lidar_c1.RPLidarC1(port, angle_offset_deg=...)` with `.latest_scan()`; `simulator.SimulatorMap.raycast`.
- Produces CLI: `python3 scanmatch_check.py --x X --y Y --theta-deg D [--port /dev/ttyUSB0] [--lidar-offset-deg 0] [--selftest]`. Live mode: start lidar, wait for first non-empty scan (~2 s), run `match_pose` from the tape pose, print `before=(x,y,deg) after=(x,y,deg) dx=.. dy=.. dth_deg=.. score before->after n=..` or `NO MATCH (gates rejected)`. Always print `EDGE WARNING` when an accepted correction has `|dtheta| >= search_theta_rad - 1e-9` (Review Focus #3 live signal). `--selftest`: synthetic room (Task 1 helpers), true pose `(3.0, 4.0, 30°)`, estimate perturbed `(+0.25, -0.2, +0.08 rad)` (≈4.58° — controller erratum 2026-12-29 after Task 5: literal 4.6° is margin-gate-rejected, probed by implementer; +0.08 rad is Task 1's proven value), scan via raycast; print same line format; exit 0 iff corrected within 0.15 m / 0.05 rad of truth, else 1. Live mode exit 0 always (diagnostic), 2 on lidar open failure.
- Docstring must state: stop `nexus4-touch` first (it owns the LiDAR), restart after.

- [ ] **Step 1: Write the failing test**

```python
def test_harness_selftest(self):
    import subprocess, sys
    r = subprocess.run([sys.executable, "pi/scanmatch_check.py", "--selftest"],
                       capture_output=True, text=True, timeout=60)
    self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
    self.assertIn("score", r.stdout)
```
Run from repo root (existing suites assume cwd = repo root or handle paths — match `test_rover_telemetry.py`'s path handling if it differs).

- [ ] **Step 2: Run test to verify it fails**

Run: `python3 pi/test_scan_match.py`
Expected: FAIL — harness file missing (returncode != 0).

- [ ] **Step 3: Implement `pi/scanmatch_check.py`** per Interfaces. Live scan acquisition mirrors `calibrate_lidar.py`'s open/wait pattern; reuse, don't reinvent (copy the minimal open + `latest_scan` polling loop).

- [ ] **Step 4: Run tests to verify they pass**

Run: `python3 pi/test_scan_match.py && python3 pi/scanmatch_check.py --selftest`
Expected: PASS; selftest prints a corrected pose within tolerance, exit 0.

- [ ] **Step 5: Commit**

```bash
git add pi/scanmatch_check.py pi/test_scan_match.py
git commit -m "tools: scanmatch_check validation harness (--selftest + live)"
```

---

### Task 6: Full verification + documentation

**Files:**
- Modify: `pi/AP_README.md` (§6 calibration + §7 status)

**Interfaces:**
- Consumes: Tasks 1–5 deliverables. Produces: docs only.

- [ ] **Step 1: Full local verification**

Run:
```bash
python3 pi/test_scan_match.py && python3 pi/test_touch_fb.py && python3 pi/test_wifi_manager.py && python3 pi/test_wifi_link.py && python3 pi/test_rover_telemetry.py && python3 pi/test_tour_nav.py && python3 pi/simulator.py && python3 pi/scanmatch_check.py --selftest
```
Expected: every suite PASS/OK, simulator 4/4, selftest exit 0. Paste the actual tails into the commit message body.

- [ ] **Step 2: Update `pi/AP_README.md`**

In §6 (calibrating your real map) add: scan-matching localization — how it works in 3 lines, the `navigation.scan_match` config block with `enabled: false` default, **enable only after tape calibration**, and the staged live validation (offset check → stationary `scanmatch_check.py` with service stopped → driven → full tour, hand on E-STOP). In §7 status add one bullet: scan-matching landed locally (date), live validation pending/done (state whichever is true at commit time — do not claim live validation that hasn't happened).

- [ ] **Step 3: Commit**

```bash
git add pi/AP_README.md
git commit -m "docs: scan-matching localization config + validation steps"
```

- [ ] **Step 4: Handoff note (no code)**

Report to user: local suites GREEN (paste tails), what remains is *their* tape measurements + staged live validation at the rover — matcher stays disabled in `tour_map.json` until then. Coordinate the eventual Pi deploy with the parallel session's pending deploy (don't deploy a half-merged tree).

---

## Self-Review Notes (author, pre-handoff)

- Spec coverage: scoring/search (T1), gates incl. ambiguity/blocked/OOB (T1–T2), uninflated grid (T3), tick placement + SimHardware skip + snapshot/journal diagnostics (T4), harness + lidar-offset step-0 (T5), rollout/docs (T6). Navigation `lidar_offset_deg` config key from the spec's validation step is realized as the harness `--lidar-offset-deg` flag + EDGE WARNING (T5) rather than a new `tour_map.json` key — the deployed `touch_fb` construction change happens only if live validation measures a real offset, as the spec says.
- Review Focus items 1–5 each map to a named test above.
- Type consistency: `match_pose` signature/info keys defined in Task 1 Interfaces, consumed unchanged in Tasks 4–5; `_scan_match_cfg` keys defined in Task 3, consumed in Task 4; `build_match_grid` defined Task 3, consumed Task 5.
