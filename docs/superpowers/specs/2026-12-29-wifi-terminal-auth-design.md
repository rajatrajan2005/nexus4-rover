# Wi-Fi + Terminal Auth Fix — Design (2026-12-29)

## Intent
The touchscreen Wi-Fi screen cannot add a new network ("Failed to add or
activate new connection … Not authorized…"), and the on-device DEBUG
terminal cannot run any admin command (`sudo` blocked at the first token,
8 s hard timeout discards output). The user got terminal access only via
AP-mode SSH. Fix both so the device on its own can join a new network and
run safe admin actions, without weakening the existing security pattern.
Also push the project to a public GitHub repo first (secrets scrubbed),
then land fixes.

## Confirmed root causes (3-agent audit, 2026-12-29)
- `pi/wifi_manager.py:240-244` `connect()` runs plain `nmcli` as `nexuspi`
  from a systemd service with no polkit agent; creating a *new* system
  connection needs `settings.modify.system` (`auth_admin`) → denied.
  Activating saved connections works, which masked the bug. Password is
  interpolated into a `shell=True` string → visible in `ps` for ~35 s.
- `pi/install_sudoers.sh:21-24` NOPASSWD grants no `nmcli` rule.
- DEBUG `sudo` block (`pi/touch_fb.py:1813-1820`) checks only the first
  token (`; sudo …` bypasses it, then hangs on non-TTY stdin); 8 s timeout
  (`:1836-1839`) discards partial output; no process-group kill.
- Password screen: SHIFT is a persistent toggle (DEBUG is momentary);
  no space/most symbols on the keyboard; no `_net_busy` on connect/wifi-off
  paths (races, late screen-switch hijack); failure text single-line
  ellipsis-truncated and nmcli newlines render as `?`; saved-tap failure
  reason discarded; stale cards/password after connect.
- Credentials: SSH password plaintext in `pi/deploy.exp:12,18` and
  `pi/AP_README.md:47`; AP passphrase in `pi/setup_ap.sh:15`,
  `pi/setup_ap_over_ssh.sh`, firmware source + both `.bin` files;
  memory cites `pi_ssh.exp`/`pi_scp.exp` which do not exist.

## Decisions (user-approved 2026-12-29)
- GitHub: **public** repo, **secrets scrubbed before first commit**
  (placeholders/env vars; firmware `.bin` files excluded via `.gitignore`
  — they embed the recovery-AP password). Push happens *before* fixes.
  Blocker: folder is not a git repo and `gh` is not logged in; user runs
  `gh auth login` for the repo-create step.
- Auth approach **A — root-owned wrappers** (existing pattern extended):
  new `pi/wifi_connect.sh` installed root-owned as
  `/usr/local/sbin/nexus4-wifi-connect.sh`; reads SSID on stdin line 1 and
  password on stdin rest (never argv); validates SSID; runs `nmcli dev
  wifi connect` itself. Exactly one new NOPASSWD sudoers line, no wildcards.
  Rejected: B on-screen sudo password (typed on a public touchscreen),
  C blanket `NOPASSWD: ALL` (defeats the project's deliberate pattern).

## Scope
1. Scrub secrets → env/placeholder refs; `.gitignore` for `.bin`,
   `graphify-out/`, local secrets; `git init`, first commit, public push.
2. Wi-Fi wrapper + sudoers + `connect()` argv/stdin rewrite; `_net_busy`
   in connect/wifi-off threads; map "Not authorized" to an actionable
   message; keep last-600-chars but surface the tail reason.
3. DEBUG terminal: allow-listed admin commands routed through
   `wifi_manager`/wrappers (e.g. `wifi-status`, `wifi-connect <ssid>` is
   interactive-password so instead: `restart-touch`, `ap-on`, `ap-off`,
   `journal`, `ip` already works) — exact-command interception before
   `bash -c`; any remaining `sudo` token anywhere gets a clear message
   (fixes the first-token bypass honestly); per-class timeouts mirroring
   `wifi_manager` budgets (default ≥30 s, connect-class up to 35 s) with
   partial output retained and process-group kill; fix stale `help` text.
4. UI/UX P0/P1 from audit: password screen momentary SHIFT (mirror DEBUG)
   + SYM layer/space key reusing debug rows; busy guards + late-switch
   suppression token; preserve failure `msg` on password screen; wrap
   status/error to 2 lines and strip newlines in `_normalise`; clear
   `password`/`pending_ssid` on success/BACK; patch row or rescan after
   successful connect.
5. Docs/memory: `deploy.exp` reads password from env
   (`NEXUS4_PI_PASSWORD`, prompt fallback); README scrub + corrected
   DEBUG/password/Wi-Fi behaviour; memory updated (helpers do not exist).
6. Deploy to Pi (`10.95.239.62` at time of writing): run
   `install_sudoers.sh`, restart `nexus4-touch`, smoke-test wrapper
   connect + DEBUG allow-list on-device; push fixes.

## Non-goals
No on-screen sudo password entry; no blanket sudo; no polkit rule changes;
no ESP32 firmware behaviour change (bins stay local, source passwords
become documented placeholders the builder replaces before flashing);
no manual hidden-SSID entry or DEL hold-to-repeat (still deferred).

## Constraints
- Keep the root-owned-wrapper security pattern (`install_sudoers.sh:15-17`).
- Passwords must never appear in argv, logs, or git.
- All existing suites stay green; new behaviour gets RED-first tests.
- Workspace was not a git repo; first commit is the scrubbed baseline.
