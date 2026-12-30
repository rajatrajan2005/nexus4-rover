# NEXUS-4 Rover — Persistent Chat Memory

> Purpose: durable memory of the entire design/build conversation for the
> autonomous college tour-guide rover, so a future session can resume from
> graphify (`graphify query`, `graphify explain`) instead of re-deriving it.
> Credentials are redacted as `[REDACTED]`; local helper scripts on disk hold
> the real values. IPs below are the project's own LAN addresses, also in code.

## 1. Objective

- Build an autonomous tour-guide rover for a college tour.
- Raspberry Pi 5 running Pi OS Lite (headless, no X/desktop/browser):
  direct `/dev/fb0` framebuffer touchscreen UI plus evdev touch input,
  RPLidar C1 lidar, controlling an ESP32 motor controller.
- Pi creates its own Wi-Fi AP named `NEXUS-4-PI`; the ESP32 joins it as a
  station at static IP `192.168.50.2`; Pi AP gateway is `192.168.50.1/24`
  (hostapd + dnsmasq).
- Touchscreen UI: 1024x600 WaveShare WS170120, 4 destination buttons,
  E-STOP, Wi-Fi screen, password keyboard, and a DEBUG terminal console.
- User approved a multi-phase plan ("go for it"): Phase 0 baseline verify,
  Phase 1 terminal hardening, Phase 2 P0/P1 UI fixes, Phase 3 network-list
  polish, Phase 4 DEBUG depth, Phase 5 ESP32 AP switch + verification +
  real drive test, Phase 6 docs/redeploy.

## 2. Hardware and network facts (verified)

- Pi LAN (client mode): `wlan0 192.168.22.62/24` on the home SSID, SSH and
  sudo work via the local `pi_ssh.exp` / `pi_scp.exp` helpers; `sudo` via
  those helpers needs `sudo -S -k` with the password on stdin.
- AP mode: Pi `192.168.50.1`, ESP32 static `192.168.50.2`. Switching the AP
  on drops LAN SSH, so Phase 5 needs a detached watcher on the Pi first.
- Fallback: ESP32 recovery AP (name in firmware, password `[REDACTED]`)
  at `192.168.4.1` when the Pi AP is off.
- hostapd/dnsmasq are inactive by default, so a reboot returns the Pi to
  normal client (LAN) mode — that is the rollback path.
- Touchscreen: USB `0eef:0005` D-WAV WS170120 on `/dev/input/event1`,
  ABS X 0..1024, Y 0..600, no BTN_TOUCH; framebuffer `/dev/fb0`
  1024x600 RGB565 stride 2048. Journal logs `TAP (x,y) -> action`.
- ESP32 is USB-serial on the Mac (`/dev/cu.usbserial-0001`). Reading its
  serial requires opening the port then releasing DTR/RTS
  (`setDTR(False); setRTS(False)`), otherwise 0 bytes are received.
  Verified boot log: `[NEXUS-RC] booting`, `open-loop mode: encoders
  disabled`, `AP: NEXUS-RC`, `IP: http://192.168.4.1` — the flashed image
  already matches `esp32/nexus_wifi/nexus_wifi.ino`.
- LiDAR: RPLidar C1 on `/dev/ttyUSB0` at 460800 baud — **currently
  unplugged from the Pi** (only the touchscreen is on Pi USB). It must be
  replugged before any real driving; the UI tolerates `NullLidar`.
- ESP32 test setup used in the chat: ESP32 connected to the Mac by USB,
  **no pins connected to the Pi, wheels lifted**.

## 3. Core requirements (user decisions)

- Main UI stays uppercase by design, but the DEBUG terminal must display
  and submit true lowercase/uppercase exactly as typed. Commands run
  verbatim via `bash -c`; the logged echo is `> <cmd>` in true case.
- Wi-Fi network list: SSID left-aligned; right side shows signal percent
  plus a Wi-Fi-strength (fan/bars) icon.
- Act as UI/UX developer: fix "every minimal mistake" and add sensible
  UI/functionality upgrades, not just the headline features.
- Approved approach A: verify the local file, deploy the baseline, then
  targeted P0/P1 fixes — no full rewrite.
- Block the DEBUG console while the rover is DRIVING (added in Phase 4).
- Drop the green override on a weak in-use Wi-Fi icon (icon keeps its
  signal-tier colour; in-use is shown by pill + fill instead).
- Network pager: 6 cards per page + a `MORE` button (Phase 3).
- Deferred Phase-2 items: manual SSID entry, hold-to-repeat DEL key,
  dirty-redraw flicker fix, LiDAR mini-map inside DEBUG.

## 4. Architecture and key entities

- `pi/touch_fb.py` — the touchscreen app. `TouchMenu` owns screens
  (`main`, `network`, `password`, `debug`), layouts
  (`_layout_main`, `_layout_network`, `_layout_password`, `_layout_debug`),
  `draw()`, `tap()`, `activate()`, `_draw_net_card()`, `_draw_debug()`,
  `_run_debug_cmd()`. `Framebuffer` provides `text()` (upper-casing UI
  text) and `text_raw()` (true-case terminal text) over a 5x7 `FONT`.
  `FakeFramebuffer` enables headless previews/tests.
- `pi/tour_gui.py` — `TourNavigator` (states `READY`, `IDLE`, `DRIVING`,
  `BLOCKED`, `AVOID`; `_finish()` uses lowercase `arrived`/`error`/
  `timeout`, which the UI must uppercase for display), `SimHardware`,
  `load_config()`, snapshot fields state/destination/detail/progress.
  `cancel()` sets `IDLE` and clears destination/dist/progress.
- `pi/wifi_manager.py` — AP/STA management: `is_ap_mode()` and
  `mode_summary()` (cached 2s; strings like `ESP AP ACTIVE NEXUS-4-PI
  (SSH: 192.168.50.1)` / `CLIENT MODE <ssid> (SSH ON LAN)`),
  `enable_esp_ap()` via detached `systemd-run` running `setup_ap.sh`
  (survives the SSH drop, ~25s), `disconnect_esp()` running `stop_ap.sh`,
  `scan_networks()`, `connect()`, `signal_bars()` (≥75→4, ≥50→3, ≥25→2,
  >0→1), `normalize_security()`.
- `pi/wifi_link.py` — `WifiRover` link object (link shown as `OK`/`LOST`),
  `probe_health()`, `DEFAULT_ESP_IP` (`192.168.50.2`), CLI self-test.
- `esp32/nexus_wifi/nexus_wifi.ino` — ESP32 firmware. Pi polls
  `GET /drive?t=&r=` every 0.15s; ESP32 has watchdog/ramp. Endpoints:
  `/drive`, `/estop`, `/clear`, `/health`, `/odom`.
  `/health` returns JSON with `ok`, `s` (`ESTOP|FAILSAFE|RUN`), `hz`,
  `age` (ms since last command), `faults`, `rssi`, `wifi` (`STA|AP`),
  `ip`, `heap`, `up`, `l`, `r`, `ltps`, `rtps`. `/odom` stays zero until
  encoders are wired and `CLOSED_LOOP_ENABLED` is true.
- `pi/nav_core.py` — `Pose`, `LidarScan`, `OccupancyGrid`, `PurePursuit`.
- `pi/lidar_c1.py` — `RPLidarC1` driver (with `NullLidar` fallback).
- Helper scripts: `pi/setup_ap.sh`, `pi/stop_ap.sh`, `pi/hide_console.sh`,
  `pi/install_sudoers.sh`, `pi/nexus4-touch.service`, `pi/AP_README.md`.
- `pi/tour_map.json` — waypoint config; destinations "1".."4" are still
  placeholders. No battery-voltage sensor and no wheel encoders yet.

## 5. Work state

### Completed before the partial edits (Phase 0)

- Baseline verified: local `pi/touch_fb.py` was 2018 lines, md5
  `73ae889e5df96f9171966411a9fb1455`, already deployed identically to the
  Pi at `~/nexus4/pi/touch_fb.py` and running under `nexus4-touch`
  (NRestarts=0); live `/dev/fb0` capture had 0 black pixels.
- Pre-existing suites passed then and still pass now:
  `pi/test_wifi_link.py` PASS, `pi/test_wifi_manager.py` 25 tests OK,
  `pi/test_rover_telemetry.py` PASS, `pi/simulator.py` 4/4 PASS.
- Headless previews rendered (main/network/password/debug) confirming
  lowercase terminal output, SSIDs left with icon+% right, green in-use
  card, and a 7-row matrix (88/100/64/51/18/25/0%, long SSID, open,
  saved, in-use).
- ESP32 serial verified (see §2): already flashed, in recovery AP mode
  because the Pi AP is off. `esptool` was installed to `/tmp/esp_tools`
  and the flash package unpacked at `/tmp/espflash/espflash_wifi/`;
  `arduino-cli` is absent.

### TDD setup for Phases 1-4

- Skills loaded: `executing-plans` and `test-driven-development`
  (write failing test first, watch RED, implement, GREEN).
- New test file `pi/test_touch_fb.py` (854 lines, 40 tests) uses a
  `RecordingFB` (subclass of `FakeFramebuffer` recording glyph/raw/plain
  text calls), `SimHardware` navigation, and patched `wifi_manager`
  functions — no hardware needed.
- Workspace is **not** a git repo, so no branches/commits; execution
  ledger at `/private/var/folders/6m/53dtfrdn4csfd67ffnm3ns040000gn/T/opencode/ledger.md`.
- First RED run: 29 failures + 10 errors out of 40.

### Completed 2026-12-28 (Phases 1–4 GREEN + deployed)

All 20F+1E fixed in `pi/touch_fb.py` (now md5
`677f0f89a92b820bc124275c21dd283d` locally and on the Pi):

- Phase 1: backtick/▲▼/‹› glyphs; verbatim-case terminal (`bash -c`);
  `upper`/`dbg_sym` reset on BACK/EXIT; tap resets blink timer; SHIFT is
  momentary in DEBUG (one capital, then auto-lowercase + relayout).
- Phase 2: `fit_text()`/`dim_color()`/`RED_LATCH`; ellipsis truncation;
  uniform header scale, E-STOP widest + latched STOPPED style/rim;
  DEBUG header E-STOP; status dot = GREEN only with ESP health, CYAN in
  AP mode, GREY in client mode; `_go_work` sets uppercase `ERROR` with
  AP-off ("ESP AP OFF") vs AP-on ("NOT FOUND … NEXUS-4-PI") detail;
  DEBUG blocked while DRIVING (notice in yellow footer) + auto-close on
  draw if driving starts; debug footer ellipsis; ESP footer shows
  `ESP RUN STA FAULTS n AGE x.xs RSSI ..dBm` (FAULTS/AGE omitted when
  0/<1s); network footer scale 2; password: empty-CONNECT blocked,
  cursor clamped inside the box when overflowing, no stars duplicate
  in footer; SYM key highlighted BLUE when active.
- Phase 3: % right-aligned in its fixed field (stable icon column);
  6-card pager + `net_page` strip (`MORE/TOP start-end OF total`,
  always present, blank ≤6 rows, cycles offset→0 past the last page);
  slot→absolute row mapping everywhere; scanned rows kept in full
  (no `[:7]` truncation); RESCAN/ESP-AP-ON dimmed while `_net_busy`.
- Phase 4: dense DEBUG console (≥9 lines, `7*scale+2` leading);
  ▲▼ scroll keys (`debug_scroll`, clamped, reset on ENT, `SCROLL n`
  footer suffix); `_debug_running` counter with yellow `RUNNING`
  footer suffix; debug footer via `fit_text`.
- Preview pass (all 4 screens rendered headless + PNG-inspected):
  `draw_button` auto-fits text (shrink-to-fit, no clip/truncate), and
  the DEBUG header E-STOP rect bug fixed (was `back_w` wide, now
  `estop_w`). Known cosmetic: main footer truncates with `...` when
  the full `WIFI … LIDAR … ESP …` string exceeds the bar.
- Deployed via `pi/deploy.exp 192.168.22.62`; Pi md5 matches local,
  `py_compile` OK on Pi, `nexus4-touch` restarted clean
  (`active/running`, `NRestarts=0`), `/dev/fb0` capture verified
  on-glass (main screen, grey dot in client mode, `LIDAR 0` — sensor
  still unplugged). On-glass tap test still needs a physical tap.

### Current test status (verified 2026-12-28, local Mac + Pi)

- `pi/test_touch_fb.py`: **40/40 OK** (was 20F+1E).
- `pi/test_wifi_manager.py`: 25 OK. `pi/test_wifi_link.py` PASS.
  `pi/test_rover_telemetry.py` PASS. `pi/simulator.py` 4/4 PASS.
- One test expectation made platform-correct: `CD /tmp` asserts
  `Path("/tmp").resolve()` (macOS `/tmp` → `/private/tmp`).

### Phase 5 completed 2026-12-28 (live AP/ESP verification)

- **Flashed firmware was stale**: the ESP32 carried an older build
  (serial boot lacked the `MODE:` prints; no STA retry logic). Reflashed
  from `~/Downloads/espflash_wifi` (its `.ino` is byte-identical to
  `esp32/nexus_wifi/nexus_wifi.ino`; old 4 MB image backed up to
  `esp32/nexus_wifi/firmware_old_backup_2026-12-28.bin`).
- **Join failures diagnosed**: with ch7/HT/WMM the ESP associated at L2
  then dropped before IP (`health_ok=0`, neighbour INCOMPLETE, zero
  associations some cycles). Two fixes applied:
  1. Firmware rebuilt as persistent `WIFI_AP_STA` hybrid (recovery AP
     always up; library-managed background STA reconnect; no mode-flip
     3 s windows). Compiled with arduino-cli + cached esp32 core 2.0.17;
     bin preserved at `esp32/nexus_wifi/firmware_hybrid_apsta.bin`.
  2. Pi AP now **channel 1, 802.11g only** (`ieee80211n=0`,
     `wmm_enabled=0` in `setup_ap.sh`; hostapd logger level temporarily
     3 for diagnosis, now back to 2).
- **Verified live** (detached `pi/esp_phase5_watch.sh` on the Pi: polls
  `/health`, optional `DRIVE_TEST=1` runs `wifi_link.py`, captures
  `/dev/fb0`, restores client Wi-Fi itself):
  - Boot-window join: `MODE: WIFI STA`, RSSI -10 dBm.
  - Recovery-retry join (ESP already powered, uptime 96 s): `HEALTH_OK`
    ~10 s after AP-up, RSSI -17 dBm.
  - Lifted-wheel drive test: forward 1 s + turn 0.5 s → health `RUN`,
    age 12 ms, `l=0.231 r=-0.231`; then `/estop` latched (`ESTOP`,
    faults 2) and `/clear` restored.
  - Touchscreen during AP+STA: `ESP AP ACTIVE`, LIDAR ~435 pts (sensor
    replugged; touch service restarted to pick it up).
- **Not yet done**: wheels-down real drive (needs user present, hand on
  E-STOP); on-glass physical tap test.

## 6. Blocked / risks

- LiDAR replugged 2026-12-28 (`/dev/ttyUSB0`, ~435 pts on screen).
- `tour_map.json` waypoints are placeholders; no encoders, no battery
  sensor. `/odom` reads zero in open-loop mode.
- AP-on drops LAN SSH by design; `esp_phase5_watch.sh` (detached)
  restores client Wi-Fi itself after polling `/health` — verified
  across 7 cycles on 2026-12-28. STA joins can still take one or more
  retry rounds (~10–60 s); the watcher polls for ~3.5 min.
- `touch_fb.py` Phases 1–4 are deployed and running on the Pi (see §5).
  On-glass tap test DONE 2026-12-29 by user observation (journal is
  volatile; a reboot before log capture wiped the TAP lines).

## 7. Next moves (in order)

1. ~~Finish Phase 1–4 edits until GREEN~~ — DONE 2026-12-28 (see §5).
2. ~~Re-run suites, previews, deploy, restart, `/dev/fb0` capture~~ —
   DONE 2026-12-28. Still open: on-glass physical tap test via journal.
3. ~~Phase 5 live verification~~ — DONE 2026-12-28 (see §5): STA join
   (boot + retry paths), `/health`, lifted-wheel drive + e-stop/clear.
   Remaining: wheels-down low-speed real drive with hand on E-STOP.
4. Phase 6 (2026-12-29): `pi/AP_README.md` refreshed for final behaviour
   (hybrid firmware + backup bin, ch1/g-only AP, watcher script, Phase 1–4
   UI; deferred items in README §7). Then, after the old saved Wi-Fi died
   and adding a new network failed with NM "Not authorized", a 3-agent
   audit (UI/Wi-Fi/terminal) + TDD fixes landed locally and on GitHub
   **public repo `rajatrajan2005/nexus4-rover`** (secrets scrubbed to
   env/placeholders, `*.bin` gitignored): root-owned `wifi_connect.sh`
   wrapper + sudoers rule (`connect()` via `sudo -n`, password on stdin
   only, "Not authorized" mapped to a reinstall hint); DEBUG allow-list
   (`wifi-status`, `ap-on`, `ap-off`, `journal`), honest any-token `sudo`
   refusal, 30 s/40 s timeouts retaining partial output with process-group
   kill; password-screen momentary SHIFT + SYM/SPACE keys, `_net_busy`
   guards, late-switch suppression, 2-line wrapped errors, saved-fail
   reason preserved. Suites GREEN 2026-12-29: touch_fb 53, wifi_manager
   29, wifi_link/telemetry PASS, simulator 4/4. Pi joined the new LAN at
   `10.95.239.62` (same host key as `192.168.50.1`); SSH/sudo password is
   in `pi/deploy.exp` history — repo copy now reads `$NEXUS4_PI_PASSWORD`.
   Correction: `pi_ssh.exp`/`pi_scp.exp` cited in §2/§8 do **not** exist;
   `deploy.exp` is the only SSH helper. Remaining: deploy Tasks 2–4 to Pi
   + rerun `install_sudoers.sh` + on-device smoke test (add new network
   via touchscreen, DEBUG allow-list), wheels-down drive + physical tap
   test (user present).
   Addendum 2026-12-29 ~13:57 IST (parallel resumed session): tap test +
   wheels-down DONE on hardware (Pi still on old deployed md5 `677f0f89…`
   at that time; local tree already had the audit code, md5 `d05f7081…`,
   53+29 GREEN re-verified). Wheels-down via SSH detached runner: 35/255
   RUN but no visible motion (deadband); 90/255 fwd 1s + turn 0.5s moved
   visibly (RUN `l=r=0.293`, RSSI −12…−17, clean stop + Wi-Fi restore).
   Deploy of Tasks 2–4 above still pending — do not confuse the two.

## 8. Relevant files

- `pi/touch_fb.py` (Phases 1–4 complete, deployed to Pi 2026-12-28)
- `pi/test_touch_fb.py` (40 tests, GREEN)
- `pi/wifi_manager.py`, `pi/wifi_link.py`, `pi/tour_gui.py`, `pi/nav_core.py`, `pi/lidar_c1.py`
- `esp32/nexus_wifi/nexus_wifi.ino` (hybrid AP_STA build; flashed
  2026-12-28, bin at `esp32/nexus_wifi/firmware_hybrid_apsta.bin`,
  pre-flash backup `firmware_old_backup_2026-12-28.bin`)
- `pi/esp_phase5_watch.sh` (detached AP-window watcher/drive test)
- `pi/AP_README.md`, `pi/tour_map.json`, `pi/nexus4-touch.service`
- Existing suites: `pi/test_wifi_link.py`, `pi/test_wifi_manager.py`,
  `pi/test_rover_telemetry.py`, `pi/simulator.py`
- SSH/SCP helper in `pi/`: `deploy.exp` (password from `$NEXUS4_PI_PASSWORD`;
  `pi_ssh.exp`/`pi_scp.exp` mentioned earlier do not exist)
- Public GitHub repo: `rajatrajan2005/nexus4-rover` (scrubbed baseline
  2026-12-29; firmware `.bin` files intentionally not tracked)
- `memory/nexus4-chat-memory.md` — this file, the graphify memory source.

## 9. Standing instruction (user, 2026-12-30): record every ride, learn onboard

> "Pi have to record every ride and learn from it onboard."

Acceptance criteria for the (future) implementation:
- Every autonomous/manual ride is recorded onboard the Pi: timestamped
  pose estimates, commanded duties, scans (downsampled), health/RSSI,
  trims + config version, and scan-match corrections when active.
  Append-only per-ride files (e.g. `~/nexus4/rides/*.jsonl`), size-capped
  rotation, batched writes — recording must stay a negligible load and
  must never delay the 20 Hz control loop (queue + writer thread,
  drop-oldest under backpressure).
- Learning = bounded onboard system identification, not open-ended ML:
  periodically refit per-side gain/deadband (and suggest/report trim)
  from recorded segments anchored by scan-match pose or taped
  checkpoints; clamp parameter changes, version each update, keep
  rollback to previous parameters. No self-confirming drift: updates
  require an external anchor (scan-match against the calibrated map or
  user-tape measurements), never dead-reckoning alone.
- Power: recording/learning load is negligible (<1–2% CPU, rare small
  SD writes) and must not cause voltage sag — provided the Pi supply is
  a proper 5.1 V/≥3 A source (check `vcgencmd get_throttled` in logs).
  The Dec-29 ESP32 brownouts were ESP-side supply (weak battery/Mac USB
  under Wi-Fi TX), not Pi compute load. Log throttled/undervoltage flags
  per ride so sag events are attributable.
- Implementation is a separate planned task (logger in TourNavigator +
  ride-end fitter); do not bolt it onto navigation changes without tests.
