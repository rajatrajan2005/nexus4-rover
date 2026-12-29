#!/usr/bin/env bash
# Roll back the NEXUS-4 Pi AP and restore normal Wi-Fi client mode.
# Run with sudo:  sudo bash stop_ap.sh
set -euo pipefail

echo "==> Stopping AP services"
systemctl disable --now nexus-ap-ip.service hostapd.service dnsmasq.service 2>/dev/null || true
systemctl reset-failed nexus4-ap-setup.service 2>/dev/null || true
rm -f /etc/systemd/system/nexus-ap-ip.service /etc/dnsmasq.d/nexus-ap.conf /etc/hostapd/hostapd.conf
systemctl daemon-reload

if systemctl is-active --quiet dhcpcd; then
  sed -i '/^denyinterfaces wlan0/d' /etc/dhcpcd.conf
fi
if systemctl is-active --quiet NetworkManager; then
  nmcli dev set wlan0 managed yes || true
fi

echo "==> Restarting normal Wi-Fi"
ip addr flush dev wlan0 || true
systemctl restart NetworkManager 2>/dev/null || systemctl restart dhcpcd 2>/dev/null || true
nmcli radio wifi on 2>/dev/null || true

# Restore association with a previously saved Wi-Fi network so SSH comes back.
sleep 2
SAVED="$(python3 - <<'PY' 2>/dev/null || true
import subprocess
try:
    out = subprocess.check_output(["nmcli", "-t", "-f", "NAME,TYPE", "con", "show"], text=True)
except Exception:
    out = ""
def split(line):
    fields, cur, esc = [], [], False
    for ch in line:
        if esc:
            cur.append(ch); esc = False
        elif ch == "\\":
            esc = True
        elif ch == ":":
            fields.append("".join(cur)); cur = []
        else:
            cur.append(ch)
    fields.append("".join(cur))
    return fields
for line in out.splitlines():
    f = split(line)
    if len(f) >= 2 and f[1] == "802-11-wireless":
        print(f[0])
        break
PY
)"
if [[ -n "$SAVED" ]]; then
  echo "==> Reconnecting saved Wi-Fi: $SAVED"
  nmcli con up "$SAVED" 2>/dev/null || true
fi
echo "Done. Pi should now be reachable on your normal Wi-Fi (SSH: nexuspi@<LAN-IP>)."
