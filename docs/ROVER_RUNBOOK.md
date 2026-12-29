# NEXUS-4 Runbook — charge → push to Pi → map → autonomous run

Status at writing (2026-12-30): rover battery dead, Pi unreachable.
Nothing runs until Phase 0 passes. Local `main` is the source to push.

## Phase 0 — Charge & power audit (physical, user)

- [ ] Charge rover battery fully. Measure: pack voltage, ESP32 5V pin,
      Pi 5V rail — idle and while ESP32 tries to join the AP.
      Pass: ESP 5V steady ≥4.9V (ESP32 needs ~4.6–5.5V), no dips <4.6V.
- [ ] Decision (recommended): **keep ESP32 powered from Pi USB**
      permanently (proven stable 2026-12-29 night; removes the suspect
      battery→ESP buck/wiring from the equation). Pi supply must hold
      5.1V under motor load; confirm `vcgencmd get_throttled` = 0x0.
- [ ] Motors on a separate robust supply if shared-rail sags appear
      (weak wheels at low speed on Dec 29 = deadband + low battery).

## Phase 1 — Push everything to the Pi (from Mac, ~10 min)

- [ ] Pi backup on Pi first (tar ~/nexus4/pi).
- [ ] Push whole `pi/` from local main (deploy.exp whole-dir):
      minimap touch_fb (already there), scan-match tour_gui/nav_core
      (new to Pi), patched setup_ap.sh, scanmatch_check, proxy tools.
- [ ] Verify /etc/nexus4-ap.pass still present (root 0600, hash) —
      it survives reboots; recreate only if missing (content = ESP32's
      compiled password; never commit it).
- [ ] Rerun install_sudoers.sh on Pi (root copies + sudoers), restart
      nexus4-touch.
- [ ] Verify: md5s match main, py_compile OK, service active/0 restarts,
      fb0 capture shows minimap + LIDAR >0 pts, footer = client mode.
- [ ] LiDAR port check after ESP replug: confirm touch service fd is
      the LiDAR (by-id CP2102N …f8), not the ESP (CP2102 …0001).
      `find_lidar_port` first-match is a known trap — pin by-id if wrong.

## Phase 2 — Wi-Fi/ESP regression (~5 min)

- [ ] Watcher join check: expect health_ok=1, RSSI reported.
- [ ] If fail: generated hostapd.conf passphrase hash must equal
      sha256("/etc/nexus4-ap.pass" line) — mismatch = fix Phase 1.
- [ ] NEVER flash ESP32 from current tree (passwords are scrubbed
      placeholders). Flash only the preserved Dec-28 hybrid bin workflow.

## Phase 3 — Speed calibration (the +50% ask)

- [ ] Proxy runner at speed 135 (prepared, not yet run): tape a 1 m line,
      timed drive → measured m/s at 135 and at 90, and the minimum duty
      where ALL wheels reliably move under load (charged battery).
- [ ] Update tour_map robot.max_linear_speed_mps to measured value;
      raise nav deadband floor (nav_core min_pwm, currently 45) to just
      above measured threshold so slow nav speeds don't stall a side.
- [ ] Re-run 1.5 m explore-and-return at 135; record physical return
      offset vs tape X (true drift number).

## Phase 4 — Real place map + stairs safety

- [ ] Rover at taped start X with facing-direction mark.
- [ ] Stationary LiDAR scan → plot; USER confirms physically which
      side the stairs are (the 210–260° no-return wedge followed the
      rover between two spots — likely mount shadow, do NOT trust it
      as the stairs location).
- [ ] Tape-measure: start→stairs edge (closest distance + direction),
      room walls, Library door. Build THIS place's tour_map:
      start_pose at tape X, real grid size, known_obstacles = walls +
      STAIRS VIRTUAL WALL rect along the edge (0.3 m thick, inner face
      at the edge; grid inflation 0.35 m makes the keep-out zone).
- [ ] Simulator: new map PASS + A* start→beyond-stairs goal must route
      around or no-path (never cross the rect).
- [ ] Deploy tour_map only; verify load on Pi.
- [ ] Enable scan_match ONLY after stationary validation passes:
      scanmatch_check step-0 lidar-offset vs flat wall, then 3 tape-known
      spots corrected ≤0.15 m. Until then it stays disabled and runs
      stay short from tape X (dead reckoning only).

## Phase 5 — First real autonomous run

- [ ] Clear corridor, hand on E-STOP/power, low cruise (calibrated floor).
- [ ] Tap Library; watch minimap rotation + pose vs tape checkpoints.
- [ ] Success: stops within 0.35 m tolerance of tape Library mark,
      no virtual-wall crossing, clean stop. Correct goal coords by the
      measured stop offset vector and repeat if needed.

## Phase 6 — Wrap-up

- [ ] Commit proxy tools into pi/ if kept; update memory + AP_README
      status truthfully (deployed/validated vs local-only).
- [ ] Push main to origin when ready.
