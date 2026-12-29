# Wi-Fi + Terminal Auth Fix Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Touchscreen can add a new Wi-Fi network and DEBUG can run safe admin commands via root-owned wrappers; project pushed to public GitHub (secrets scrubbed) before fixes.

**Architecture:** Scrub-then-push baseline commit; extend the existing root-owned-wrapper sudoers pattern with a `wifi_connect.sh` wrapper fed SSID+password over stdin; `wifi_manager.connect()` calls it via `sudo -n` argv list; DEBUG intercepts an exact allow-list of admin commands before `bash -c` and gets realistic per-class timeouts; password-screen UX fixes (momentary SHIFT, SYM/space, busy guards, wrapped errors).

**Tech Stack:** Python 3 stdlib (touchscreen framebuffer UI, NetworkManager via nmcli), bash wrapper scripts, sudoers, ESP32 Arduino firmware (untouched), GitHub via `gh`.

**Spec:** `docs/superpowers/specs/2026-12-29-wifi-terminal-auth-design.md`

## Global Constraints
- Root-owned wrappers only (`/usr/local/sbin/nexus4-*.sh`), exact NOPASSWD lines, no wildcards, no blanket sudo.
- Passwords never in argv, logs, git history, or DEBUG echo.
- Public repo: scrub secrets to env/placeholder refs before first commit; `.bin` firmware files gitignored.
- Existing suites stay green: `test_touch_fb.py` 40, `test_wifi_manager.py` 25, `test_wifi_link.py`, `test_rover_telemetry.py`, `simulator.py` 4/4.
- TDD: write failing test, watch RED, implement, GREEN, per task.

## Review Focus
- SSID/password containing spaces, quotes, or shell metacharacters must round-trip through the wrapper (stdin, no shell interpolation) — a user on a café/hotel network must still connect.
- A second tap during a 35–90 s connect/AP-off must not start a concurrent nmcli racing `wlan0`.
- A failed saved-network tap must land on the password screen showing the *reason*, not a generic line, within the connect timeout.
- DEBUG command that runs long (`journalctl`, scan) must retain partial output on timeout and leave no orphan grandchildren.
- First public commit must contain zero occurrences of the known secret strings in tracked files (verify by grep before push).

---

### Task 1: Scrub secrets, git init, public push (baseline)

**Files:**
- Modify: `pi/deploy.exp`, `pi/setup_ap.sh`, `pi/setup_ap_over_ssh.sh`, `pi/AP_README.md`, `esp32/nexus_wifi/nexus_wifi.ino`, `esp32/espcode/espcode.ino`, `README.md` (only if it contains a secret)
- Create: `.gitignore`
- Test: grep verification step below (no code test)

**Interfaces:**
- Consumes: nothing.
- Produces: public GitHub repo with scrubbed baseline; `deploy.exp` reads `$NEXUS4_PI_PASSWORD` (fallback: prompt); `setup_ap.sh` reads `$NEXUS4_AP_PASSWORD` defaulting to a documented placeholder constant the user overrides on the Pi.

- [ ] **Step 1: Replace secret literals with env/placeholder refs** in the files above; firmware AP passwords become named constants with a comment "change before flashing; not committed values".
- [ ] **Step 2: Write `.gitignore`** excluding `*.bin`, `graphify-out/`, `*.log`, `.superpowers/`.
- [ ] **Step 3: Verify scrub** — Run: `grep -rlE '<old-secret-patterns>' --exclude-dir=.git .` Expected: no matches in tracked-to-be files (`.bin` excluded by gitignore).
- [ ] **Step 4: Init + first commit** — `git init`, `git add -A`, inspect `git status` list by eye, commit `initial scrubbed baseline`.
- [ ] **Step 5: User action gate** — user runs `gh auth login` on this Mac (agent cannot approve it). Then: `gh repo create nexus4-rover --public --source=. --push`.
- [ ] **Step 6: Verify push** — `gh repo view --json url,visibility` shows `PUBLIC`; `git log --oneline` shows baseline. Report URL to user.

### Task 2: Wi-Fi connect wrapper + sudoers + `connect()` stdin

**Files:**
- Create: `pi/wifi_connect.sh`
- Modify: `pi/install_sudoers.sh`, `pi/wifi_manager.py` (`connect()`), `pi/test_wifi_manager.py`
- Test: `pi/test_wifi_manager.py`

**Interfaces:**
- Consumes: Task 1 baseline.
- Produces: `wifi_connect.sh` — stdin line 1 = SSID (validate: non-empty, ≤32 bytes, no control chars), remaining stdin = password; runs `nmcli dev wifi connect "$ssid" password "$pw"` (open networks: no password line). Exit code = nmcli's.
- Produces: `connect(ssid, password=None) -> tuple[bool, str]` unchanged signature; internally `subprocess.run(["sudo","-n","/usr/bin/bash", WRAPPER], input=ssid+"\n"+(password or ""), text=True, capture_output=True, timeout=35)`. WRAPPER = `/usr/local/sbin/nexus4-wifi-connect.sh`.
- Produces: sudoers line `nexuspi ALL=(root) NOPASSWD: $BASH /usr/local/sbin/nexus4-wifi-connect.sh` and install of the wrapper like the other three (`install_sudoers.sh:15-17` pattern).

- [ ] **Step 1: Write failing tests** in `test_wifi_manager.py`: (a) `connect()` invokes argv list starting `["sudo","-n",...]` with password in stdin input, NOT in any argv element; (b) open-network `connect(ssid)` sends empty password line; (c) shell-metachar SSID/password (`a b";rm -rf`) passed verbatim in stdin. Patch `subprocess.run` capture.
- [ ] **Step 2: Run** `python3 pi/test_wifi_manager.py` — Expected: FAIL (current shell-string nmcli).
- [ ] **Step 3: Implement** `pi/wifi_connect.sh`, sudoers install line, `connect()` rewrite. Keep `_run` for other callers.
- [ ] **Step 4: Run** full `test_wifi_manager.py` + `test_wifi_link.py` — Expected: PASS.
- [ ] **Step 5: Commit** `wifi: connect new networks via root-owned wrapper (stdin password)`.

### Task 3: DEBUG terminal allow-list + timeouts

**Files:**
- Modify: `pi/touch_fb.py` (`_run_debug_cmd`, help text), `pi/test_touch_fb.py`
- Test: `pi/test_touch_fb.py`

**Interfaces:**
- Consumes: Task 2 `wifi_manager` wrappers (allow-list delegates to existing functions, no new sudo surface).
- Produces: exact-command interception before `bash -c`: `restart-touch` → `sudo -n systemctl restart nexus4-touch` is NOT allowed (no sudoers rule) — instead allow-list is read/manager-level only: `wifi-status` (prints `mode_summary()`), `ap-on`, `ap-off` (call `wifi_manager.enable_esp_ap()`/`disconnect_esp()` in the existing bg-thread style), `journal` (last 40 lines `nexus4-touch` via `journalctl --no-pager -n 40`, user-readable). Any remaining occurrence of the token `sudo` anywhere in the typed line → clear log message "sudo is not available in DEBUG — use the allow-listed commands or SSH" (closes the first-token bypass honestly).
- Produces: timeout budget map: default 30 s; commands starting `nmcli`/`journalctl` 40 s; on `TimeoutExpired`, retain partial stdout + append `[timeout]`; kill process group (`start_new_session=True`, `os.killpg`).

- [ ] **Step 1: Write failing tests:** allow-list routing with faked `wifi_manager`; `x;sudo id` and `/usr/bin/sudo id` produce the clear message and never reach `subprocess.run`; timeout fake raising `TimeoutExpired` with partial output retains it; updated help text.
- [ ] **Step 2: Run** `python3 pi/test_touch_fb.py` — Expected: FAIL.
- [ ] **Step 3: Implement** in `_run_debug_cmd` + help/banner strings; update `AP_README.md` DEBUG section in Task 5.
- [ ] **Step 4: Run** full `test_touch_fb.py` — Expected: PASS (40 prior + new).
- [ ] **Step 5: Commit** `debug: allow-listed admin commands, real timeouts, honest sudo message`.

### Task 4: Password-screen + network UX P0/P1

**Files:**
- Modify: `pi/touch_fb.py` (password keyboard rows, SHIFT handling, `net:`/connect/wifi-off busy guards, status wrapping, `_normalise`, clear-on-success/BACK, post-connect rescan), `pi/test_touch_fb.py`
- Test: `pi/test_touch_fb.py`

**Interfaces:**
- Consumes: Task 2 `connect()` signature (unchanged).
- Produces: password SHIFT momentary (mirror DEBUG `:1959-1962`: one capital then auto-lowercase + relayout); password keyboard gains SYM layer + SPACE reusing debug rows (`:955-962` pattern); `_net_busy` set in wifi-off/connect/password-connect workers, cleared in `finally`; screen-switch token captured at tap time, late worker switches suppressed if user left the screen; saved-fail path sets status to the failure `msg`; `draw_info_panel` wraps error text to 2 lines via `wrap_text`; `_normalise` replaces `\n` with space; success clears `password`/`pending_ssid` and triggers `_start_scan()` refresh (or patches row `saved/in_use`).

- [ ] **Step 1: Write failing tests:** password SHIFT momentary (type `a`, SHIFT, `b`, `c` → `aBc`); SYM key appends symbol and SPACE appends space on password screen; connect sets `_net_busy` during fake connect and clears after; saved-fail tap lands on password screen with failure msg in `net_status`; BACK during connect suppresses late switch; long multiline error renders wrapped (assert no `?`-box char, text split across ≤2 lines via the draw fake).
- [ ] **Step 2: Run** `python3 pi/test_touch_fb.py` — Expected: FAIL.
- [ ] **Step 3: Implement** minimal changes in `touch_fb.py`.
- [ ] **Step 4: Run** full `test_touch_fb.py` — Expected: PASS.
- [ ] **Step 5: Commit** `ui: password keyboard case/symbols, busy guards, wrapped errors, honest fail reasons`.

### Task 5: Docs + memory sync

**Files:**
- Modify: `pi/AP_README.md`, `memory/nexus4-chat-memory.md`
- Test: none (docs), verified by grep in Step 2.

**Interfaces:**
- Consumes: Tasks 2–4 behaviour.
- Produces: README DEBUG section documents allow-list + timeouts; Wi-Fi section documents wrapper/sudoers install step; zero secret literals; memory file records Phase 6 completion, that `pi_ssh.exp`/`pi_scp.exp` do not exist, and deploy env var.

- [ ] **Step 1: Edit** README sections (DEBUG, Wi-Fi switching, tests list incl. new wrapper tests) and memory §5/§7.
- [ ] **Step 2: Verify** `grep -rnE '<old-secret-patterns>' pi/AP_README.md memory/` — Expected: no matches.
- [ ] **Step 3: Commit** `docs: wrapper auth, DEBUG allow-list, scrubbed credentials`.

### Task 6: Deploy to Pi + on-device smoke test + push

**Files:**
- Deploy (no repo file changes expected): `pi/*` via `NEXUS4_PI_PASSWORD=… pi/deploy.exp <pi-ip>`
- Test: on-Pi smoke steps below

**Interfaces:**
- Consumes: Tasks 2–5 commits.
- Produces: Pi running new code with wrapper installed; verified add-new-network path.

- [ ] **Step 1: Deploy** to the Pi's current IP; on Pi run `sudo bash install_sudoers.sh` (installs wrapper + sudoers), restart `nexus4-touch`, confirm `sudo -l -U nexuspi` lists the wrapper rule.
- [ ] **Step 2: Smoke test** — from touchscreen: join a *new* unsaved network end-to-end (password screen → CONNECT → card shows CONNECTED); DEBUG: `wifi-status`, `ap-off`/`ap-on`, `journal`; confirm no "Not authorized" in `journalctl -u NetworkManager`.
- [ ] **Step 3: Run all suites** locally + `py_compile` on Pi.
- [ ] **Step 4: Commit + push** fixes; report repo URL and smoke results to user.
