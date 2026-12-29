#!/usr/bin/env bash
# NEXUS-4: add/activate a Wi-Fi network as root (NetworkManager polkit
# denies this to the unprivileged touchscreen service).
#
# stdin protocol (from wifi_manager.connect via sudo -n):
#   line 1        : SSID
#   remaining     : password (may be empty for open/saved networks)
# The password is read from stdin, never argv, so it never appears in ps.
set -euo pipefail

IFS= read -r ssid || { echo "missing SSID" >&2; exit 2; }
password=""
IFS= read -r password || true

# Validate SSID: non-empty, <=32 bytes (802.11 limit), no control chars.
if [[ -z "$ssid" || ${#ssid} -gt 32 || "$ssid" == *[[:cntrl:]]* ]]; then
  echo "invalid SSID" >&2
  exit 2
fi

if [[ -n "$password" ]]; then
  exec nmcli dev wifi connect "$ssid" password "$password"
else
  exec nmcli dev wifi connect "$ssid"
fi
