# NEXUS-4 LiDAR calibration & run recording

## Final calibration (2026-12-30 redo, offline)

`pi/tour_map.json` now holds:

| Parameter | Value |
|---|---:|
| `wheel_base_m` (inherited, unverified) | 0.42 |
| `wheel_diameter_m` (user measured 72 mm) | 0.072 |
| `motor_to_front_body_m` (user measured 40 mm) | 0.040 |
| deadband L/R (inherited; not identifiable from duty-135-heavy data) | 60 / 60 |
| `left_k_mps_per_duty` | **0.003873** |
| `right_k_mps_per_duty` | **0.003838** |
| `left_reverse_k_mps_per_duty` | **0.004260** |
| `right_reverse_k_mps_per_duty` | **0.003977** |
| `calibration_version` | 3 |

Derived at duty 135: forward v(135) = 0.2892 m/s (left/right ratio 1.0092),
reverse v(135) = 0.3089 m/s (ratio 1.0712, reverse/fwd 1.068).

### Evidence (all six credible LiDAR-scanned straight legs)

Pure-Python ICP scan matching with the **actual post-ESP-parity commands**:
forward 5 m pairs `(144,145)` collapsed by old `WifiRover` rounding to
`(144,144)` plus `(128,128)`; reverse 5 m `(137,142)` collapsed to
`(138,142)` plus `(129,133)`.

| Leg | Duration | Path | Heading (physical CCW +) | ICP inliers / residual |
|---|---:|---:|---:|---:|
| fwd 3 m (135/135) | 10.99 s | 3.306 m | −4.62° (right) | 82, 0.023 m |
| fwd 7 ft (135/135) | 7.11 s | 2.015 m | −2.48° (right) | 196, 0.016 m |
| fwd 5 m dithered | 16.01 s | 4.823 m | −5.49° (right) | 45, 0.037 m |
| rev 3.3 m (−135/−135) | 11.00 s | 3.491 m | +27.08° (left while reversing) | 138, 0.026 m |
| rev 7 ft (−135/−135) | 7.11 s | 2.261 m | +19.39° (left while reversing) | 264, 0.019 m |
| rev 5 m dithered | 16.04 s | 4.662 m | +17.68° (left while reversing) | 73, 0.052 m |

Fit method: each leg gives two linear equations (path length from both wheel
duty integrals, heading from their difference); rows are normalised by path
length so every verified leg has equal weight; least squares per direction.
Forward rms relative residual 0.019, reverse 0.027. Deadband 60 kept fixed
because all credible legs sit near duty 128–145 (not enough duty diversity).
Uncertainty caveats: run-to-run speed scatter ~4–6 % (battery/surface),
right-side weak/intermittent drag dominates reverse ratio variation, and
`wheel_base_m=0.42` scales the per-side split if it is later measured.

### Why the earlier runs biased

- **ESP `/drive?t=&r=` parity limitation:** firmware computes
  `mixL=t+r, mixR=t-r`, so only same-parity L/R duties are exact.
  Old rounding turned `(144,145)` into `(144,144)`, completely erasing the
  ±1 PWM dither and reproducing the raw 0.9 % left-faster right arc.
- `wifi_link.encode_drive_pair()` now encodes same-parity pairs exactly and
  never silently collapses odd-parity pairs (nearest same-parity, sign-preserving).
- `nav_core.choose_straight_pairs()` selects only ESP-representable same-parity
  dither pairs whose weighted velocity difference cancels exactly.

## Upcoming straight run recommendation

For target 0.30 m/s forward with current calibration, use same-parity pairs:

- Pair A `L142/R144` for **35.3 %** of chunks (`/drive?t=143&r=-1`)
- Pair B `L135/R135` for **64.7 %** of chunks (`/drive?t=135&r=0`)
- Weighted avg speed 0.30005 m/s; 5 m duration 16.66 s.

Schedule per 0.15 s chunk with cumulative B share:
`acc_b += 0.64675; if acc_b >= 0.5: use B, acc_b -= 1 else use A`.
Do not use `(136,137)/(137,136)`-style odd-difference pairs on un-updated Pi code.

## Permanent run recorder (`pi/ride_recorder.py`)

- `RideRecorder(rides_dir="~/nexus4/rides", config=cfg)` writes append-only
  per-run JSONL (`run-...-partNNN.jsonl`), rotating when `max_file_bytes` is hit.
- Records run start/config digest/model version, timed scans (downsampled valid
  `{angle,range}` points), requested L/R duties plus encoded `t/r` and actual
  decoded duties, pose, health/RSSI, scan-match corrections, optional leg
  markers and run end.
- Non-blocking: lock-protected deque + daemon writer thread, batched writes;
  under backpressure oldest queued records are dropped (`stats["dropped"]`),
  and write errors are swallowed/counted so driving is never affected.
- `TourNavigator` auto-creates a recorder for real Wi-Fi hardware (`WifiRover`
  has `.host`) and uses `NullRideRecorder` for `SimHardware`/no-hardware tests.
  Configure via `tour_map.json -> logging` or env `NEXUS4_RIDES_DIR`.

Direct-drive script API:

```python
from ride_recorder import RideRecorder
rec = RideRecorder("~/nexus4/rides", config=cfg)
rec.start_run(name="straight_5m", source="direct")
rec.begin_leg("forward", direction="forward", scan=scan0, pose=pose0)
rec.log_command(left, right, pose=pose)
rec.end_leg("ok", scan=scan1, pose=pose1)
rec.finish_run("ok"); rec.close()
```

## Recalibration tool (`pi/recalibrate.py`)

Run on the Pi when it returns (offline/synthetic tests included):

```bash
# Report only (no writes); reads ~/nexus4/rides plus any legacy manifests
python3 pi/recalibrate.py report --rides-dir ~/nexus4/rides --json

# Plan without writing
python3 pi/recalibrate.py apply --rides-dir ~/nexus4/rides --dry-run

# Apply (backup in .calibration_backups/, increments calibration_version)
python3 pi/recalibrate.py apply --rides-dir ~/nexus4/rides

# Backup / rollback
python3 pi/recalibrate.py backup
python3 pi/recalibrate.py rollback            # latest backup
python3 pi/recalibrate.py rollback --backup-file <file>
```

- Every leg must have start/end LiDAR sweeps and an accepted ICP match
  (inliers, overlap fraction, residual gates). Dead-reckoning/current model is
  only an ICP seed; insufficient/rejected legs are reported and `apply`
  refuses to change the map unless both forward and reverse have accepted legs.
- Slopes are clamped: 0.0005..0.02, ≤25 % change per apply (configurable
  `--max-change`), L/R ratio 0.85..1.18; warnings are reported.
- Applies atomically (`tmp` + `os.replace`), backs up old map, increments
  `calibration_version`; rollback restores exact JSON from backup.
- Legacy manifests can point at saved scan JSON (`path`, `key`, optional
  `angle_min_rad`) plus `duration_s` and actual post-parity `pairs`
  (`[{"share":..., "left":..., "right":...}]`).

### Archived calibration data (previous rides)

The six LiDAR scan-matched rides used for calibration version 3 are preserved
in `calibration_data/` with `calibration_data/manifest.json` (paths resolve
relative to the repo root / `~/nexus4` when the directory is copied there).

```bash
# From repo root (or ~/nexus4 on the Pi)
python3 pi/recalibrate.py report --manifest calibration_data/manifest.json
python3 pi/recalibrate.py apply  --manifest calibration_data/manifest.json --dry-run
```

New runs recorded by `RideRecorder` live in `~/nexus4/rides/*.jsonl`; pass
both sources to combine historical and new data:
`python3 pi/recalibrate.py report --rides-dir ~/nexus4/rides --manifest calibration_data/manifest.json`.
