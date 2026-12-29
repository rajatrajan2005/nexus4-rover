#!/usr/bin/env bash
# Run setup_ap.sh safely when your ONLY SSH path is over wlan0.
# Converting wlan0 into an AP drops the current SSH connection, so we launch
# setup_ap.sh in a detached session that finishes even after SSH dies.
#
# Usage:  bash setup_ap_over_ssh.sh
# Then join Wi-Fi "NEXUS-4-PI" (pass: $NEXUS4_AP_PASSWORD) and SSH nexuspi@192.168.50.1
set -euo pipefail
cd "$(dirname "$0")"

umask 077  # log contains the AP password; keep it private to nexuspi
LOG="$HOME/nexus4_ap_setup.log"
read -r -s -p "Pi sudo password: " SUDO_PASS
echo
[[ -n "$SUDO_PASS" ]] || { echo "Empty password" >&2; exit 1; }

rm -f "$LOG"
echo "Launching detached AP setup; log: $LOG"
echo "Your current SSH session may drop in a few seconds."
echo "Afterwards: join NEXUS-4-PI (AP password from setup_ap.sh), then ssh nexuspi@192.168.50.1"

# nohup + setsid + closed stdin detaches from the SSH session/pty.
SUDO_PASS="$SUDO_PASS" SCRIPT="$PWD/setup_ap.sh" \
  setsid nohup bash -c 'printf "%s\n" "$SUDO_PASS" | sudo -S -p "" bash "$SCRIPT"' \
  >"$LOG" 2>&1 </dev/null &
disown || true
sleep 2
echo "--- log so far ---"
cat "$LOG" || true
