#!/usr/bin/env bash
# One-time setup: allow the 'nexuspi' user to switch Wi-Fi modes from the
# touchscreen button without typing a sudo password.
# Usage:  sudo bash install_sudoers.sh
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
UNIT=/etc/sudoers.d/nexus4-wifi
SYSTEMCTL="$(command -v systemctl)"
SYSTEMDRUN="$(command -v systemd-run)"
BASH="$(command -v bash)"

# SECURITY: sudo must only execute root-owned, non-user-writable scripts.
# If the NOPASSWD rules pointed into ~/nexus4/pi (owned by nexuspi), editing
# those scripts would give nexuspi arbitrary root code execution.
install -m 0755 -o root -g root "$HERE/setup_ap.sh"     /usr/local/sbin/nexus4-setup-ap.sh
install -m 0755 -o root -g root "$HERE/stop_ap.sh"      /usr/local/sbin/nexus4-stop-ap.sh
install -m 0755 -o root -g root "$HERE/hide_console.sh" /usr/local/sbin/nexus4-hide-console.sh
install -m 0755 -o root -g root "$HERE/wifi_connect.sh" /usr/local/sbin/nexus4-wifi-connect.sh

cat > "$UNIT" <<EOF
# NEXUS-4 touchscreen network switch + console hide (scoped to exact commands)
nexuspi ALL=(root) NOPASSWD: $SYSTEMCTL is-active hostapd.service
nexuspi ALL=(root) NOPASSWD: $SYSTEMCTL poweroff
nexuspi ALL=(root) NOPASSWD: $SYSTEMDRUN --unit=nexus4-ap-setup --collect $BASH /usr/local/sbin/nexus4-setup-ap.sh
nexuspi ALL=(root) NOPASSWD: $BASH /usr/local/sbin/nexus4-stop-ap.sh
nexuspi ALL=(root) NOPASSWD: $BASH /usr/local/sbin/nexus4-hide-console.sh
nexuspi ALL=(root) NOPASSWD: $BASH /usr/local/sbin/nexus4-wifi-connect.sh
EOF
chmod 440 "$UNIT"
visudo -cf "$UNIT"
echo "Installed $UNIT and root-owned scripts in /usr/local/sbin"
