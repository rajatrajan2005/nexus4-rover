#!/usr/bin/env bash
# NEXUS-4: turn the Raspberry Pi 5's wlan0 into a Wi-Fi access point
# for the ESP32 motor controller (and optionally a laptop/phone for the web UI).
#
# Network plan:
#   Pi AP      : NEXUS-4-PI / $NEXUS4_AP_PASSWORD (192.168.50.1/24)
#   ESP32 STA  : static 192.168.50.2          (nexus_wifi.ino)
#   DHCP       : 192.168.50.10 - .100
#
# Run with sudo:  sudo bash setup_ap.sh
# Roll back with: sudo bash stop_ap.sh
set -euo pipefail

SSID="NEXUS-4-PI"
# Passphrase source, in order: root-owned file installed once on the Pi
# (/etc/nexus4-ap.pass, mode 0600 — never committed to git), then the
# $NEXUS4_AP_PASSWORD environment variable. No default: generating an AP
# with a placeholder passphrase silently breaks the ESP32's WPA handshake
# (assoc/disassoc loop), so abort instead — script has not touched wlan0
# yet at this point, so client mode/LAN SSH stay intact.
AP_PASS_FILE="/etc/nexus4-ap.pass"
if [[ -r "$AP_PASS_FILE" ]]; then
  PASS="$(head -n 1 "$AP_PASS_FILE")"
elif [[ -n "${NEXUS4_AP_PASSWORD:-}" ]]; then
  PASS="$NEXUS4_AP_PASSWORD"
else
  echo "ERROR: no AP passphrase source: $AP_PASS_FILE missing and \$NEXUS4_AP_PASSWORD unset" >&2
  exit 1
fi
if [[ ${#PASS} -lt 8 ]]; then
  echo "ERROR: AP passphrase too short (<8 chars)" >&2
  exit 1
fi
GATEWAY="192.168.50.1"
NETMASK="255.255.255.0"

echo "==> Checking packages"
if ! command -v hostapd >/dev/null || ! command -v dnsmasq >/dev/null \
   || ! python3 -c 'import serial' 2>/dev/null; then
  apt-get update
  DEBIAN_FRONTEND=noninteractive apt-get install -y hostapd dnsmasq python3-serial
fi

# If anything fails after taking wlan0 away from NetworkManager, restore client
# mode so SSH is never stranded (detached systemd-run survives the Wi-Fi switch).
RELEASED_NM=0
rollback() {
  echo "==> AP setup failed - rolling back to client Wi-Fi" >&2
  # Reuse the single tested rollback path (root-owned copy installed by install_sudoers.sh)
  if [[ -f /usr/local/sbin/nexus4-stop-ap.sh ]]; then
    /usr/bin/bash /usr/local/sbin/nexus4-stop-ap.sh 2>/dev/null || true
  else
    systemctl disable --now nexus-ap-ip.service hostapd.service dnsmasq.service 2>/dev/null || true
    rm -f /etc/systemd/system/nexus-ap-ip.service /etc/dnsmasq.d/nexus-ap.conf /etc/hostapd/hostapd.conf
    systemctl daemon-reload 2>/dev/null || true
    if (( RELEASED_NM )); then
      nmcli dev set wlan0 managed yes 2>/dev/null || true
      ip addr flush dev wlan0 2>/dev/null || true
      systemctl restart NetworkManager 2>/dev/null || true
    fi
  fi
  return 0
}
trap rollback ERR

echo "==> Releasing wlan0 from NetworkManager / dhcpcd"
if systemctl is-active --quiet NetworkManager; then
  nmcli dev set wlan0 managed no || true
  RELEASED_NM=1
fi
if systemctl is-active --quiet dhcpcd; then
  grep -q '^denyinterfaces wlan0' /etc/dhcpcd.conf || echo 'denyinterfaces wlan0' >> /etc/dhcpcd.conf
fi

echo "==> Stopping conflicting services"
systemctl stop hostapd.service dnsmasq.service 2>/dev/null || true

echo "==> Writing hostapd config"
cat > /etc/hostapd/hostapd.conf <<EOF
interface=wlan0
driver=nl80211
country_code=IN
ssid=${SSID}
hw_mode=g
channel=1
ieee80211n=0
wmm_enabled=0
auth_algs=1
wpa=2
wpa_key_mgmt=WPA-PSK
wpa_passphrase=${PASS}
rsn_pairwise=CCMP
macaddr_acl=0
ignore_broadcast_ssid=0
logger_syslog=-1
logger_syslog_level=2
logger_stdout=-1
logger_stdout_level=2
EOF
chmod 600 /etc/hostapd/hostapd.conf
mkdir -p /etc/default
grep -q '^DAEMON_CONF=' /etc/default/hostapd \
  && sed -i "s|^DAEMON_CONF=.*|DAEMON_CONF=\"/etc/hostapd/hostapd.conf\"|" /etc/default/hostapd \
  || echo 'DAEMON_CONF="/etc/hostapd/hostapd.conf"' >> /etc/default/hostapd

echo "==> Writing dnsmasq config"
mkdir -p /etc/dnsmasq.d
cat > /etc/dnsmasq.d/nexus-ap.conf <<EOF
interface=wlan0
bind-interfaces
dhcp-range=192.168.50.10,192.168.50.100,${NETMASK},24h
address=/nexuspi.local/${GATEWAY}
address=/esp32.local/192.168.50.2
EOF

echo "==> Writing static-IP setup unit"
cat > /etc/systemd/system/nexus-ap-ip.service <<EOF
[Unit]
Description=NEXUS-4 AP static IP for wlan0
Before=hostapd.service dnsmasq.service
After=network-pre.target
Wants=network-pre.target

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/bin/sh -c 'ip link set wlan0 up; ip addr flush dev wlan0; ip addr add ${GATEWAY}/24 dev wlan0'

[Install]
WantedBy=multi-user.target
EOF

systemctl daemon-reload
systemctl unmask hostapd.service 2>/dev/null || true
# Start the AP services in this session only; deliberately do NOT enable any of
# them at boot. If the Pi reboots while the AP is active, wlan0 returns to
# NetworkManager client mode and LAN SSH is preserved. Re-enter AP mode from the
# touchscreen ("ESP AP ON") or setup_ap.sh when needed.
systemctl disable nexus-ap-ip.service hostapd.service dnsmasq.service 2>/dev/null || true
systemctl restart nexus-ap-ip.service
systemctl restart hostapd.service
systemctl restart dnsmasq.service

echo
echo "==> AP is up"
echo "    SSID     : ${SSID}"
echo "    Password : (stored in /etc/hostapd/hostapd.conf, mode 0600)"
echo "    Pi IP    : ${GATEWAY}   (SSH: ssh nexuspi@${GATEWAY})"
echo "    ESP32 IP : 192.168.50.2 (static in nexus_wifi.ino)"
echo
echo "Connect the ESP32 to this network, then run on the Pi:"
echo "    python3 ~/nexus4/pi/wifi_link.py"
