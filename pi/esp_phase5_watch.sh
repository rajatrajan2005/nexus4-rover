#!/usr/bin/env bash
# NEXUS-4 Phase 5 detached watcher (run on the Pi, survives the AP switch).
#
# The Pi's wlan0 leaves the LAN when the ESP AP comes up, so SSH drops.
# This script runs detached (setsid/nohup), polls the ESP32 at
# 192.168.50.2/health, captures /dev/fb0 while the AP is up, then restores
# client Wi-Fi itself so the Mac can SSH back in and read the log:
#   ~/nexus4/esp_phase5.log
set -u

LOG="$HOME/nexus4/esp_phase5.log"
exec >>"$LOG" 2>&1

echo "=== watcher start $(date -Is) ==="
ls -l /dev/ttyUSB0 2>&1 || true
ip -br -4 addr show wlan0 || true

ok=0
for i in $(seq 1 50); do
    echo "--- poll $i $(date -Is)"
    ip neigh show dev wlan0 2>/dev/null || true
    if curl -sf -m 2 http://192.168.50.2/health; then
        echo
        echo "HEALTH_OK on poll $i"
        ok=1
        break
    fi
    sleep 3
done

echo "=== final state $(date -Is) (health_ok=$ok) ==="
curl -s -m 2 http://192.168.50.2/health || echo "health curl failed"
echo
sleep 2
curl -s -m 2 http://192.168.50.2/health || echo "health curl2 failed"
echo
if [ "$ok" = 1 ] && [ "${DRIVE_TEST:-0}" = 1 ]; then
    echo "=== DRIVE TEST (lifted wheels) $(date -Is) ==="
    timeout 30 python3 "$HOME/nexus4/pi/wifi_link.py" || echo "wifi_link rc=$?"
    echo "--- health after drive ---"
    curl -s -m 2 http://192.168.50.2/health || echo "health curl failed"
    echo
    echo "--- e-stop safety ---"
    curl -s -m 2 http://192.168.50.2/estop || echo "estop curl failed"
    echo
    sleep 1
    curl -s -m 2 http://192.168.50.2/health || echo "health curl failed"
    echo
    curl -s -m 2 http://192.168.50.2/clear || echo "clear curl failed"
    echo
fi
ip neigh show dev wlan0 2>/dev/null || true
sudo -n iw dev wlan0 station dump 2>/dev/null | head -20 || true
echo "--- hostapd journal (association attempts) ---"
journalctl -u hostapd --no-pager --since "-10 min" 2>/dev/null \
    | grep -E "STA |WPA|EAPOL|deauth|assoc|handshake|MIC" | tail -60 || true
dd if=/dev/fb0 of=/tmp/fb_ap.raw bs=2048 count=600 status=none 2>/dev/null \
    && echo "fb capture: /tmp/fb_ap.raw $(stat -c%s /tmp/fb_ap.raw) bytes" \
    || echo "fb capture FAILED"

echo "=== restoring client Wi-Fi $(date -Is) ==="
sudo -n /usr/bin/bash /usr/local/sbin/nexus4-stop-ap.sh || echo "stop_ap FAILED"
sleep 5
ip -br -4 addr show wlan0 || true
echo "=== watcher DONE $(date -Is) (health_ok=$ok) ==="
