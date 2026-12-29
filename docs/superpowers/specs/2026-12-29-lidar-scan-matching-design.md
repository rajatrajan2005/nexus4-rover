# LiDAR Scan-Matching Localization — Design

Date: 2026-12-29
Approach chosen by user: **B (LiDAR scan-matching)**, over A (wheel
encoders) and C (QR/AprilTag + camera). No new hardware.

## Intent and why

"Arrived" today is a maths check on a dead-reckoned estimate:
`TourNavigator` integrates commanded wheel speeds into a pose
(`tour_gui.py` `_update_pose`), and arrival fires when that estimate is
within `goal_tolerance_m` (0.35 m) of the goal in `tour_map.json`.
Open-loop integration drifts (wheel slip, battery-dependent speed,
turning error), so the rover can declare "Arrived at Library" while
physically standing elsewhere.

Goal: bound that drift using sensors already fitted — correct the pose
periodically by matching the live RPLidar scan against the known static
wall map, so arrival is judged against a pose anchored to the real room.

## Goals / non-goals / anti-goals

Goals:
- Pose error stays bounded to roughly one grid cell (0.1 m) plus map
  error while walls are visible, instead of growing with distance driven.
- Zero new hardware; runs on the Pi 5 alongside the existing 20 Hz
  control loop (matching at ~1 Hz, trivial compute).
- Safe failure: when the match is weak or ambiguous, keep the
  dead-reckoned pose unchanged (today's behaviour), never jump.

Non-goals:
- Building the map itself (SLAM). The wall map comes from tape-measure
  calibration of the real room into `known_obstacles` (already the
  plan). Scan-matching against the current placeholder map must NOT be
  enabled for real drives.
- Replacing dead reckoning between corrections; it remains the
  high-rate pose source.
- Encoder closed-loop (Approach A) — deferred, may still be adopted
  later; this design must not preclude it (matcher corrects whatever
  pose the navigator holds).

Anti-goal: a correction that teleports the pose into a wall or onto a
wrong-but-similar corridor segment. Gating (below) exists to prevent
exactly this.

## Constraints from the existing code

- `OccupancyGrid` (`pi/nav_core.py`): 0.1 m cells; `OCCUPIED=-1`,
  `FREE=1`, `UNKNOWN=0`. The static base grid (`build_grid` in
  `tour_gui.py`) contains `known_obstacles` rectangles as OCCUPIED and
  is then **inflated by `inflation_m`** — so it is not directly usable
  for scoring. The matcher therefore uses a dedicated **uninflated
  scoring grid** built from the same rects (no `inflate()` call), kept
  alongside `base_grid`. Walls must be drawn ~0.2–0.3 m thick so scan
  endpoints can land inside them; perimeter walls are rects inside the
  grid, not the grid boundary (`get()` returns OCCUPIED out-of-bounds,
  which the matcher must treat as a miss, never a hit).
- `LidarScan.readings`: `(angle_rel_rad, distance_m, valid)`, angle
  relative to robot heading (lidar mounting offset already applied
  upstream by the hardware wrapper, same frame `from_scan` uses).
- Per tick the navigator rebuilds a fresh grid from the base grid and
  integrates the scan at the current pose estimate
  (`tour_gui.py` ~line 295). Matching must score against the **base**
  grid, never the per-tick inflated/dynamic grid.
- Endpoint transform is the same as `from_scan` (`nav_core.py` 233–235):
  `hit = pose + dist * (cos(theta+angle), sin(theta+angle))`.
- Arrival tolerance is 0.35 m — corrections smaller than ~0.05 m are
  noise-level but still harmless/useful for smoothing.

## Design

### New pure function in `pi/nav_core.py`

```python
def match_pose(grid, pose, scan, *, max_range=8.0, search_xy_m=0.3,
               search_theta_rad=0.12, xy_step_m=0.1, theta_step_rad=0.04,
               min_hit_frac=0.35, min_improve=0.10, min_margin=0.05):
    -> (corrected_pose, info) or (original_pose, None)
```

`grid` here is the dedicated uninflated scoring grid. The search window
itself is the step clamp: the winning offset (per-axis ≤0.3 m, ≤0.12 rad;
corner ≤0.42 m) is applied in full in one call — no separate
rescale/reject step. (Reviewer clarification: an earlier draft had a
separate 0.2 m clamp contradicting the ±0.3 m lattice and Test 1.)

`info` carries `score_before`, `score_after`, `dx`, `dy`, `dtheta`,
`n_points` for logging/tests. Being pure (grid+pose+scan in, pose out)
keeps it headless-testable like the rest of `nav_core`.

### Scoring

- Points: valid readings with `0.15 <= dist < max_range`, downsampled
  to at most ~120 points (stride), endpoints computed per candidate.
- Score(candidate) = fraction of points whose endpoint cell is
  `OCCUPIED` in the **uninflated scoring grid**. Denominator is all
  usable points; endpoints landing UNKNOWN, FREE, or out-of-bounds
  score 0 (`get()` returning OCCUPIED out-of-bounds must not count as
  a hit). Dynamic people/furniture not in the map then hurt all
  candidates roughly equally.
- Candidates: current pose plus offsets on the search lattice
  (dx, dy ∈ ±search_xy_m step xy_step_m; dtheta ∈ ±search_theta_rad
  step theta_step_rad). Default ≈ 7×7×7 = 343 candidates × ~120 points
  ≈ 41k cell lookups per match — a few ms in CPython, run at 1 Hz.
- Reject candidates whose robot cell is blocked in the base grid.

### Acceptance gates (all must pass, else keep dead-reckoned pose)

1. At least ~40 usable points.
2. Best score ≥ the current-pose score + `min_improve` (0.10), so we
   only move on real evidence.
3. Best score ≥ `min_hit_frac` (0.35) absolute — in open space with few
   mapped walls visible, no correction is attempted.
4. Ambiguity margin: best score beats the best *distinct* candidate
   (outside 0.15 m / 0.06 rad of the winner) by ≥ `min_margin` (0.05).
   This is the single-straight-wall corridor case: sliding along the
   corridor scores equally everywhere, so no correction fires.
5. The applied correction is the winning lattice offset itself,
   bounded per-axis by the search window (no separate clamp).

### Integration (`pi/tour_gui.py`, `TourNavigator`)

Scope is `TourNavigator` only (the deployed `touch_fb.py` path).
`nav_core.Navigator` and `simulator.py` are unchanged in v1;
`match_pose` is a pure function they can adopt later.

- `TourNavigator.__init__` additionally builds the uninflated scoring
  grid from `known_obstacles` (same rects as `build_grid`, no inflate).
- Placement in `_run` matters: today the tick order is scan → grid
  rebuild → arrival check → A* → control → pose update (tracking branch
  only). Matching runs **immediately after the scan is fetched, before
  grid rebuild and the arrival check**, whenever `period_s` has elapsed
  — in every branch (tracking/blocked/no-path), not only after
  `_update_pose`. Otherwise arrival could fire on a stale pose, which
  is the bug this design exists to fix. Replace `self.pose` only on
  acceptance. Skip matching when the rover is `SimHardware` (its pose
  is ground truth, overwritten each tick; matching is meaningless).
- Config under `navigation.scan_match` in `tour_map.json` with the
  defaults above; **shipped default `enabled: false`** until the tape
  calibration map replaces the placeholders (see Rollout).
- Diagnostics: snapshot keys (`loc_score`, last correction) plus a
  journal log line on each accepted correction (the touch service's
  stdout reaches `journalctl`). No `touch_fb` UI change in v1.

### Failure modes

- Open area / few mapped walls in range → gate 3 blocks correction;
  behaviour = today.
- Repetitive corridor → gate 4 blocks ambiguous corrections.
- People moving through scan → matched fraction drops for all
  candidates; best wall alignment still wins if walls dominate.
- Wrong/outdated map → matcher confidently wrong. Mitigation is
  process, not code: enable only on the calibrated map, and keep
  `min_improve` gating so a systematically wrong map that never matches
  well simply never corrects (gate 3).
- LiDAR mounting offset ≠ 0: every entry point constructs
  `RPLidarC1(port)` with the default `angle_offset_deg=0.0`, unverified
  on this rover. An offset beyond the ±0.12 rad search window would make
  the matcher silently never fire. Mitigation: live-validation step 0
  (below) measures it; if the winning `dtheta` systematically piles at a
  search edge, that measured offset is set as `angle_offset_deg` at the
  `touch_fb.py` construction site (deployed path) before proceeding.

## Testing (TDD, headless)

New `pi/test_scan_match.py`, following the existing suite style:

1. Synthetic room grid (rect walls); generate a scan from a known true
   pose (raycast or sample wall points, reuse `simulator.py` raycast
   ideas); perturb the estimate by (0.25 m, −0.2 m, 0.1 rad); assert
   `match_pose` recovers within 0.1 m / 0.03 rad.
2. Single straight wall only (1-D ambiguity): assert **no** correction
   (pose returned unchanged, info None).
3. Too few points / random points: assert no correction.
4. Already-correct pose: assert no correction (improvement gate).
5. Candidate inside a wall rect: never selected.

Existing suites (`test_touch_fb`, `test_wifi_manager`, `test-tour_nav`,
`simulator.py`) must stay GREEN; matcher disabled by default means no
behaviour change until enabled.

## Live validation (staged, user at the rover, hand on E-STOP)

Harness: standalone `pi/scanmatch_check.py` (same pattern as
`calibrate_lidar.py`). The touch service owns `/dev/ttyUSB0`, so the
stationary steps run with `nexus4-touch` stopped (restarted after);
the script takes a manually entered tape pose and prints the matcher's
correction/score. Driven steps run in-service (matcher on, journal log
lines + snapshot keys as the diagnostics; no touch UI change in v1).

0. LiDAR offset check: stationary at a tape-known heading facing a long
   flat wall; if winning `dtheta` piles at either search edge,
   measure/set `angle_offset_deg` (see Failure modes) and repeat.
1. Stationary: rover at three tape-known spots/headings in the mapped
   room; printed corrections must match tape truth within ~0.15 m.
2. Driven: short manual drive (low speed, clear floor); pose estimate
   at a known tape mark within ~0.2 m.
3. Full tour: enable in config, tap `1. Library` at low cruise speed;
   physical stop point within tolerance of the Library tape mark.

## Rollout

1. Tape-calibrate `tour_map.json` (start pose, 4 destinations, wall
   rects, real grid size) — prerequisite, separate task already agreed.
2. Land matcher + tests locally, suites GREEN.
3. Enable `scan_match` for the staged live validation above; flip the
   shipped default only after step 3 passes.
4. Deploy to Pi with the normal deploy flow (coordinate with the
   parallel session's pending Tasks 2–4 deploy to avoid build mixups).
