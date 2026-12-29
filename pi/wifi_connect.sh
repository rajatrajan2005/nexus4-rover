#!/usr/bin/env bash
# NEXUS-4: add/activate a Wi-Fi network as root (NetworkManager polkit
# denies this to the unprivileged touchscreen service).
#
# stdin protocol (from wifi_manager.connect via sudo -n):
#   line 1        : SSID
#   line 2        : password (empty for open/saved networks)
# The password is written ONLY into a root-only (0600) NetworkManager
# keyfile — it never appears in nmcli argv (ps) at either hop.
set -euo pipefail
export LC_ALL=C

IFS= read -r ssid || { echo "missing SSID" >&2; exit 2; }
password=""
IFS= read -r password || true

# Validate SSID: non-empty, <=32 bytes (802.11 limit; LC_ALL=C => bytes), no control chars.
if [[ -z "$ssid" || ${#ssid} -gt 32 || "$ssid" == *[[:cntrl:]]* ]]; then
  echo "invalid SSID" >&2
  exit 2
fi

# Existing profile + no password supplied = plain activation (saved path).
if nmcli -t -f NAME connection show 2>/dev/null | grep -Fxq -- "$ssid"; then
  if [[ -z "$password" ]]; then
    exec nmcli connection up "$ssid"
  fi
  nmcli connection delete "$ssid" >/dev/null 2>&1 || true
fi

# Escape GLib keyfile value metacharacters.
esc() { printf '%s' "$1" | sed -e 's/\\/\\\\/g' -e 's/;/\\;/g' -e 's/#/\\#/g'; }

conn_dir="${NM_CONN_DIR:-/etc/NetworkManager/system-connections}"
mkdir -p "$conn_dir"
uuid="$(uuidgen 2>/dev/null || cat /proc/sys/kernel/random/uuid)"
file="$conn_dir/$uuid.nmconnection"

umask 077
{
  printf '[connection]\n'
  printf 'id=%s\n' "$(esc "$ssid")"
  printf 'type=wifi\nuuid=%s\nautoconnect=true\n\n' "$uuid"
  printf '[wifi]\nmode=infrastructure\nssid=%s\n\n' "$(esc "$ssid")"
  if [[ -n "$password" ]]; then
    printf '[wifi-security]\nkey-mgmt=wpa-psk\npsk=%s\n\n' "$(esc "$password")"
  fi
  printf '[ipv4]\nmethod=auto\n\n[ipv6]\nmethod=auto\naddr-gen-mode=stable-privacy\n'
} > "$file"
chmod 600 "$file"

nmcli connection load "$file" >/dev/null
exec nmcli connection up "$file"
