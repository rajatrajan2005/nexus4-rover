# NEXUS-4 Autonomous Tour Guide — Wi-Fi Architecture (Raspberry Pi OS Lite)

Built for **Raspberry Pi OS Lite (headless, no desktop/X11)**. The primary
touchscreen UI draws **directly to `/dev/fb0`** and reads the Pi's touchscreen
via `/dev/input/event*` (`touch_fb.py`) — no X server, browser, Tkinter, or
third-party packages. A browser-based web UI on port 8080 and an SSH terminal
menu are also included; the optional Tkinter GUI works only if X + `python3-tk`
are installed later.

The UART cable link is retired. Instead, the **Pi 5 creates a Wi-Fi access point**
and the **ESP32 connects to it as a client**, so there are no shared/flaky UART
pins and the motor control runs over HTTP on the local AP network.

```
  ┌─────────────────────────┐        Wi-Fi AP "NEXUS-4-PI"        ┌──────────────────────┐
  │ Raspberry Pi 5          │  ────────────────────────────────▶  │ ESP32-WROOM          │
  │ 192.168.50.1            │   HTTP /drive?t=&r=  (0.15 s)       │ 192.168.50.2 (STA)   │
  │  • web touchscreen UI   │ ◀──────────────────────────────────  │  • BTS7960 x2        │
  │  • RPLidar C1 (USB)     │   HTTP /health, /odom               │  • WebServer UI      │
  │  • nav_core + A*        │                                     │  • 500 ms watchdog   │
  └─────────────────────────┘                                     └──────────────────────┘
```

## 1. Network setup (once, on the Pi)

```bash
cd ~/nexus4/pi
bash setup_ap_over_ssh.sh     # detach-safe when SSH is over wlan0 (recommended)
# or, if you are on a wired/Ethernet SSH session or local console:
sudo bash setup_ap.sh
```

If you are on the Pi's console you can instead call `bash setup_ap_over_ssh.sh`
or `sudo bash setup_ap.sh`. `setup_ap.sh` uses an ERR trap that rolls back to
client mode on failure; the AP password is written to `hostapd.conf` (mode
0600), not echoed to the log. Note that `install_sudoers.sh` installs
root-owned copies in `/usr/local/sbin/nexus4-*.sh` — the touchscreen and
`wifi_manager.py` always execute those copies, not the files in `~/nexus4/pi`.
After installing the AP setup, the Pi reboots into client mode (LAN SSH stays
up) until you enable the AP from the touchscreen or `wifi_manager.py ap`.

This configures `wlan0` as AP `NEXUS-4-PI` / `$NEXUS4_AP_PASSWORD` at `192.168.50.1/24`
with DHCP for `.10–.100`. After the AP comes up, the Pi's old LAN Wi-Fi is
replaced by the AP — SSH then works from any device joined to `NEXUS-4-PI`:

```bash
ssh nexuspi@192.168.50.1      # password: the nexuspi account password (not committed; see deploy.exp)
```

If the Pi has an Ethernet cable on the college LAN, SSH also keeps working over
`eth0`. To restore normal Wi-Fi client mode later: `sudo bash stop_ap.sh`.

## 2. ESP32 firmware

Flash `esp32/nexus_wifi/nexus_wifi.ino` (Arduino IDE: Board "ESP32 Dev Module",
core 2.x or 3.x; hybrid binary preserved at
`esp32/nexus_wifi/firmware_hybrid_apsta.bin`, pre-flash backup at
`firmware_old_backup_2026-12-28.bin`). It:
- runs in persistent **`WIFI_AP_STA` hybrid mode** (recovery AP `NEXUS-RC` / `RECOVERY_AP_PASS` in the sketch
  at `192.168.4.1` is always active alongside background STA reconnect to `NEXUS-4-PI` static `192.168.50.2`)
- requires no mode-flip timing window; background reconnection automatically recovers if the Pi AP reboots
- keeps the full phone web UI and `/drive`, `/cmd`, `/motor`, `/health`, etc.
- stops the motors if commands stop arriving (500 ms watchdog + 400 ms ramp)

**Pi AP Channel & Protocol Note**: For optimal ESP32 association stability, `setup_ap.sh` configures `NEXUS-4-PI` on **channel 1, 802.11g mode** (`ieee80211n=0`, `wmm_enabled=0`).

**Unplug the Pi's TX/RX wires from the ESP32** while flashing (UART0 is shared
with USB). After flashing you only need ESP32 power + Wi-Fi — no signal wires
to the Pi, just a common ground with the motor battery.

STA joins can still take one or more background retry rounds (~10–60 s)
after the Pi AP comes up; that is normal for the hybrid firmware.

Verify from the Pi (or via the detached watcher `pi/esp_phase5_watch.sh`
during AP transitions — it survives the SSH drop, polls `/health` for
~3.5 min, optionally runs the drive/e-stop/clear test with
`DRIVE_TEST=1`, captures `/dev/fb0`, logs to `~/nexus4/esp_phase5.log`, and
restores client Wi-Fi itself):

```bash
python3 ~/nexus4/pi/wifi_link.py
```

Expected: `/health` JSON, wheels forward 1 s, turn right 0.5 s, stop.

## 3. RPLidar C1

Connect the C1 USB adapter to the Pi. It appears as `/dev/ttyUSB0` at
**460800 baud**. `lidar_c1.py` is a pure-pyserial driver (no ROS/SDK):

```bash
python3 ~/nexus4/pi/lidar_c1.py --seconds 5
```

Expected: continuous `scan: ~xxx pts, min=... m, max=... m` lines. If the
LiDAR is rotated relative to the robot's forward direction, set
`--offset <degrees>` and put the same value in the GUI config.

Full hardware check / calibration (device info, health, scan modes, raw node
parse stats, RPM, PMIC power rails):

```bash
python3 ~/nexus4/pi/calibrate_lidar.py --seconds 8
```

Results on this rover (C1M1, fw 1.2, hw 18): health OK, modes Standard (16 m)
and DenseBoost (40 m), 460800 8N1. Raw capture: ~30k nodes in 8 s, ~85% valid,
zero bad check-bits / C-fields, ~61 revolutions (actual ~446 RPM vs 600
requested / 480 min; 3772.8 samples/s), distance p95 ~1.9 m. Driver
cross-check matches raw parse (13 clean revolutions). Power: SoC rails
~2.0–2.5 W, VDD_CORE ~0.6 W, EXT5V 5.22–5.42 V, CPU 50–54 °C, fan ~3200–3300
rpm; stopped vs scanning difference is negligible, no 5 V sag seen. The PMIC
does not expose USB 5 V current (C1 draws ~1.15–1.3 W typical, startup surge
to 800 mA; touchscreen ~64 mA; CP2102N ~100 mA).

## 4. Simulator (no hardware needed)

```bash
cd ~/nexus4/pi
python3 simulator.py            # must print PASS for all 4 destinations
python3 simulator.py --verbose
```

The simulator raycasts a synthetic 2D LiDAR against the map in `tour_map.json`
and runs the exact `Navigator` used by the real GUI.

## 5. Run the 4-option touchscreen menu (Pi OS Lite)

**On the Pi's own HDMI touchscreen** (direct framebuffer, no desktop/X):

```bash
cd ~/nexus4/pi
python3 touch_fb.py
```

Four large touch buttons: **1. Library**, **2. Reception**,
**3. Management Office**, **4. Exit Door**, plus header buttons **WIFI**
(or **ESP WIFI OFF** in AP mode), **DEBUG** and a persistent red **E-STOP**
(lathed as **STOPPED** on `RED_LATCH` while the emergency stop is latched).
The status bar shows coloured dots for Wi-Fi mode (ESP health dot GREEN
only when ESP `/health` answers, CYAN in AP mode, GREY in client mode),
LiDAR scans and E-STOP, state-coloured status text, and a thin
route-progress bar while driving (`dist_remaining`/`progress` from
`TourNavigator`, also shown as `1.8 m left` in the footer); the reached
destination button tints green on arrival. The footer shows link state,
live LiDAR point count, pose, drive time and idle ESP32 health
(`ESP RUN STA RSSI -52dBm`, with `FAULTS n` / `AGE x.xs` appended only when
non-zero / ≥1 s, probed in the background at most every 2 s and only when
idle — never while driving; long footers are ellipsis-truncated). E-STOP
always sends `/estop` in a background thread, even if the link looks down.
Destination taps probe the ESP32 asynchronously (`Checking ESP32...`);
buttons have rounded corners and a 2 px border, with press feedback.
Headings/buttons stay uppercase brand style, but SSIDs, status messages and
terminal text preserve real case (lowercase font glyphs + `text_raw`).

A corner LiDAR minimap sits in the left rail of the main screen (width
≥700 px; narrower screens keep the full-width buttons as before): live
scan points plotted robot-centred with forward up, rotating as the rover
turns (≤200 stride-downsampled points, colour-banded by distance), with
range rings, a centre rover marker, and `LIVE` / range / `HDG` labels; an
empty or absent scan shows `NO LIDAR`. Range is
`navigation.minimap_range_m` in `tour_map.json` (default 5.0 m, clamped
2–12 m). Main screen only — nothing is drawn on the
network/password/DEBUG screens.

If taps land mirrored or rotated, use `--invert-x`, `--invert-y`, `--swap-xy`.
Tap events are logged to the journal (`TAP (x,y) -> action [label]`):
`journalctl -u nexus4-touch -f`.

### On-device DEBUG console (no SSH or second computer needed)
Tap **DEBUG** in the header to open a local terminal with an on-screen
keyboard (blocked while the rover is DRIVING, and auto-closed if a drive
starts). Type a shell command and tap **ENT**; output appears in the dense
panel above the input line (≥9 lines, **▲▼** scroll keys with a `SCROLL n`
footer suffix, a yellow `RUNNING` suffix while a command is in flight,
30 s command timeout, 40 s for `nmcli`/`journalctl`-class commands, with
partial output retained on timeout and the process group killed). The keyboard
starts **lowercase** (commands are stored/executed in real case, e.g.
`ip addr`, not `IP ADDR`); **SHIFT** is momentary in DEBUG (one capital
letter, then auto-lowercase + relayout; highlighted while active), **SYM** toggles the punctuation/symbol
layer (`|`, `/`, `-`, `:`, `~`, quotes, brackets, `$`, …), **DEL**
backspaces, **SPC** inserts a space, **TAB** inserts spaces, **CLR** clears
the line, and **EXIT** / **BACK** return to the menu. Output preserves case
**and** spaces/indentation (`wrap_terminal`); the buffer is capped at 300
lines. Commands run via `/bin/bash -c` as the `nexuspi` user with a
persistent working directory (`cd`, `cd ~`, `pwd` work; the footer shows
`cwd: ... | bash | 30s timeout`), stdout+stderr merged, `[exit N]` on
failure. `sudo` is not available in the touch console (any `sudo` token in
the line is refused with a message) — use the allow-listed admin commands
`wifi-status`, `ap-on`, `ap-off`, `journal` (these delegate to
`wifi_manager`'s root-owned wrappers), or SSH for full admin. Useful ones: `ip addr`, `pwd`, `cd ~`,
`ls`, `systemctl status nexus4-touch`, `ps`, `vcgencmd measure_temp`,
`cat /proc/loadavg`, `ping -c 3 8.8.8.8`. `help` lists these, `clear`
wipes the buffer.

Preview the UI without hardware:
`python3 touch_fb.py --simulate --once --preview /tmp/menu.ppm`.

**From a phone/tablet/laptop** joined to `NEXUS-4-PI` (browser UI, no X needed):

```bash
./run_tour.sh                 # web UI on port 8080
# open http://192.168.50.1:8080/
```

Other modes:
```bash
./run_tour.sh --terminal      # SSH text menu (python3 tour_lite.py)
./run_tour.sh --kiosk         # also opens a local browser if one is installed
./run_tour.sh --desktop       # Tkinter GUI (only with X + python3-tk)
python3 touch_fb.py --simulate --preview /tmp/menu.ppm  # test without hardware
```
To auto-start the Pi touchscreen menu on boot (installed on the Pi):
`sudo cp nexus4-touch.service /etc/systemd/system/ && sudo systemctl enable --now nexus4-touch`.

### Switching between ESP AP mode and LAN Wi-Fi from the touchscreen
- **`ESP WIFI OFF`** (header button, shown while `NEXUS-4-PI` AP is active):
  stops the AP, disconnects the ESP32, and restores normal Wi-Fi client mode so
  the Pi is SSH-able on your regular network. It then scans and displays nearby
  Wi-Fi networks as cards (6 per page, all scanned rows kept, with a
  `MORE start-end OF total` pager strip that cycles back to the top):
  **SSID left-aligned in real case**, subline
  (`CONNECTED · SAVED · WPA2 · CH 6`, `OPEN · TAP TO CONNECT`,
  `WPA2 · TAP FOR PASSWORD`, …), and on the **right a Wi-Fi fan icon**
  (dot + 3 arcs lit by signal tier, coloured by tier only — a weak in-use
  icon does not turn green; in-use is shown by pill + fill instead) plus a
  numeric `%` in a fixed-width field so the icon column stays stable;
  the connected network sorts first with a green `CONNECTED` pill. Header
  buttons are **BACK | RESCAN | ESP AP ON** (RESCAN/ESP AP ON dimmed while a
  scan is busy); scanning shows an animated status and an empty/error
  state. Tap a saved/open network to connect, or
  enter a WPA password with the on-screen keyboard — dedicated masked input
  field, **CLEAR / DEL / SHIFT / SYM / SPACE / CONNECT** keys (lowercase
  default; SHIFT is momentary — one capital then auto-lowercase, same as
  DEBUG; SYM for punctuation). **`ESP AP ON`** switches back to rover/AP mode.
  (`wifi_manager.scan_networks()` returns `ssid/signal/security/saved/
  in_use/chan/security_raw`, security normalized via `normalize_security()`,
  tiers via `signal_bars()`.)
- One-time permission setup so the buttons work without a sudo prompt:
  `sudo bash ~/nexus4/pi/install_sudoers.sh`. It copies `setup_ap.sh`,
  `stop_ap.sh`, `hide_console.sh` and `wifi_connect.sh` (adds *new* Wi-Fi
  networks as root — NetworkManager otherwise denies the unprivileged
  touchscreen service with "Not authorized"; the password travels on
  stdin and is written only into a root-only 0600 NM keyfile, never argv)
  to root-owned
  `/usr/local/sbin/nexus4-*.sh` and writes `/etc/sudoers.d/nexus4-wifi`
  with NOPASSWD scoped to those exact scripts plus
  `systemctl is-active hostapd.service` and
  `systemd-run --unit=nexus4-ap-setup --collect /usr/bin/bash
  /usr/local/sbin/nexus4-setup-ap.sh` (never user-writable `~/nexus4`
  scripts). `hide_console.sh` unbinds `fbcon` so no terminal cursor or kernel
  text overlays the menu; restore with
  `echo 1 | sudo tee /sys/class/vtconsole/vtcon1/bind`.
- `hostapd`, `dnsmasq` and `nexus-ap-ip` are **disabled at boot** by
  `setup_ap.sh`: after a reboot `wlan0` returns to normal Wi-Fi client mode
  so LAN SSH keeps working, and `NEXUS-4-PI` is started on demand from the
  touchscreen (**ESP AP ON**) or `wifi_manager.py ap`.
- `setup_ap.sh` sets `country_code=IN`; `setup_ap_over_ssh.sh` runs it
  detached via `systemd-run` so the SSH connection dropping as `wlan0`
  switches to AP does not kill setup. Logs: `~/nexus4_ap_setup.log`.
- Same operations from SSH: `python3 wifi_manager.py status|off|ap|scan|connect --ssid NAME [--password PW]`.

Headless verification tests (no display needed):
```bash
python3 test_wifi_link.py          # motor command mapping + keepalive + stop
python3 test_wifi_manager.py       # nmcli scan parsing, security/signal helpers, connect wrapper (31 tests)
python3 test_rover_telemetry.py    # probe_health, always-send E-STOP, nav progress
python3 test_tour_nav.py           # all 4 destinations via the GUI's navigation stack
python3 test_touch_fb.py           # touchscreen UI: DEBUG/True-case, network pager, E-STOP latch, minimap (65 tests)
python3 simulator.py               # independent 2D raycast simulator
```

## 6. Calibrating your real college map

`tour_map.json` contains placeholder coordinates for a 16 m × 12 m floor plan.
Before running autonomously in the hallway:
1. Measure the robot's start pose and the 4 destination waypoints in metres
   (x right, y forward, theta radians from +x) and edit `destinations`.
2. Set `robot.wheel_base_m`, `robot.wheel_diameter_m`,
   `robot.max_linear_speed_mps`, `robot.cruise_speed_mps`, and
   `grid.inflation_m` in `tour_map.json` to match your build (and
   `--offset <deg>` on `lidar_c1.py` if the LiDAR is rotated).
3. Run `python3 simulator.py` with your coordinates to sanity-check reachability.
4. Test at low speed (`robot.cruise_speed_mps: 0.2`) with a hand near the E-STOP first.
5. Use `python3 calibrate.py` to drive manually with WASD and record the 4 waypoints
   (`--record 1`..`4`), or measure with a tape and edit `tour_map.json` directly.

**Localization note:** without wheel encoders the Pi estimates its pose by dead
reckoning from commanded motor speeds, so small drift can accumulate over a long
tour. `nexus_wifi.ino` already contains encoder ISR and `/odom` support (set
`CLOSED_LOOP_ENABLED true` after wiring encoders) for higher accuracy later.

### Scan-matching localization (`navigation.scan_match`)

About once per second, right after the LiDAR scan is fetched and before the
grid rebuild / arrival check, `TourNavigator` scores small pose offsets
(±0.3 m in x/y, ±0.12 rad in heading) by the fraction of scan endpoints
landing on OCCUPIED cells of a dedicated uninflated grid built from
`known_obstacles`, and applies the winner only if the hit-fraction,
improvement, and ambiguity-margin gates all pass — so "arrived" is judged
against a room-anchored pose instead of pure dead reckoning. TourNavigator
only; skipped for `SimHardware`.

```json
"navigation": {
  ...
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
}
```

**Enable only after tape calibration** — the shipped default is
`enabled: false` (and an older `tour_map.json` with no `scan_match` section
behaves as disabled), because matching against the placeholder map would
confidently pull poses to imaginary walls. `max_range` precedence is
explicit and authoritative: `navigation.scan_match.max_range` →
`grid.lidar_max_range_m` → `8.0` (omit `scan_match.max_range` to fall back
to `grid.lidar_max_range_m`).

Staged live validation, in order (hand on the E-STOP throughout):

1. **Offset check:** run `python3 pi/scanmatch_check.py --selftest`
   (synthetic, no hardware) to sanity-check the matcher, and confirm the
   LiDAR mounting/`angle_offset_deg` alignment — an `EDGE WARNING` at the
   ±0.12 rad search edge (surfaced live at the stationary tape-measured
   pose in step 2) is the signal to measure and set the real offset.
2. **Stationary live:** stop the touch service (`sudo systemctl stop
   nexus4-touch`, it owns `/dev/ttyUSB0`), run
   `python3 pi/scanmatch_check.py --x X --y Y --theta-deg D` at the
   tape-measured pose, then restart it (`sudo systemctl start nexus4-touch`).
   Expect a match (or gate rejection) from the measured pose, not a large
   correction.
3. **Driven:** tape-calibrate the map, set `enabled: true`, and drive short
   legs at low speed with a hand near the E-STOP, confirming corrections are
   small and scores healthy.
4. **Full tour:** only then run a full destination tour.

Status: scan-matching shipped **disabled**, pending tape calibration +
staged live validation (see §7) — do not enable it on the placeholder map.

## 7. Status (updated 2026-12-29) and deferred items

Verified live: touchscreen UI Phases 1–4 deployed and running on the Pi;
ESP32 hybrid `WIFI_AP_STA` firmware flashed (STA join on both boot and
recovery-retry paths, RSSI ≈ −10…−17 dBm); lifted-wheel drive test
(forward 1 s + turn 0.5 s → `RUN`, then `/estop` latched and `/clear`
restored). Completed 2026-12-29: on-glass physical tap test (DEBUG/WIFI/
ESP AP ON taps all respond; ERROR with AP off is the expected path) and a
wheels-down drive test run remotely over SSH with a detached runner
(AP on → `/health` poll → pulse → client Wi-Fi auto-restore): `35/255`
produced **no visible motion** under load (motor deadband; health still
`RUN`, `l=r≈0.077`), while `90/255` forward 1 s + turn 0.5 s moved the
rover visibly (`RUN`, `l=r=0.293`, RSSI −12…−17 dBm, clean stop). Note for
calibration: keep commanded duty comfortably above the ~35–90/255 deadband
(or add a deadband offset in the speed→PWM mapping) before tuning nav
speeds. Post-reboot behaviour also re-verified: touch service active
(0 restarts), hostapd/dnsmasq inactive, client-mode SSH on LAN, LiDAR
~424 pts. `tour_map.json` waypoints are still placeholders and there is
no battery-voltage sensor or wheel encoders yet (`/odom` reads zero).

- Scan-matching localization landed locally 2026-12-29 (`nav_core.match_pose`,
  `TourNavigator` hook, `scanmatch_check.py` harness; local suites GREEN) —
  **live validation pending**: it ships disabled (`navigation.scan_match.enabled:
  false` in `tour_map.json`) pending tape calibration of the real map and the
  staged live validation in §6. Do not claim it live-validated until that
  has happened at the rover.

- Corner LiDAR minimap landed locally 2026-12-29 (main-screen left rail,
  robot-centred rotating points, `navigation.minimap_range_m` 5.0 default;
  preview-rendered and local suites GREEN) — **live on-glass check pending
  at next Pi deploy**; not yet deployed to the Pi.

Deferred, not yet implemented: manual SSID entry on the network screen,
hold-to-repeat on the DEL key, dirty-redraw flicker fix, and a LiDAR
mini-map inside DEBUG.
