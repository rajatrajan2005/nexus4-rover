#!/usr/bin/env bash
# Launch NEXUS-4 on Raspberry Pi OS Lite (or desktop).
# Default: direct framebuffer touchscreen menu on the Pi's own display (touch_fb.py)
# Options: --web (browser UI at http://192.168.50.1:8080),
#          --terminal (SSH menu), --desktop (Tkinter, needs X + python3-tk),
#          --kiosk (web UI + local browser), --simulate (no hardware)
set -euo pipefail
cd "$(dirname "$0")"

python3 -c "import serial" 2>/dev/null || {
  echo "Missing pyserial. Run: sudo apt install python3-serial" >&2
  exit 1
}

if [[ "$*" == *"--simulate"* ]]; then
  : # no hardware checks
elif ! python3 -c "
import sys
from wifi_link import WifiRover
try:
    print('ESP32 health:', WifiRover().health())
except ConnectionError as e:
    print('ESP32 unreachable:', e, file=sys.stderr); sys.exit(1)
"; then
  echo "Make sure setup_ap.sh ran and the ESP32 is powered (nexus_wifi.ino)." >&2
  exit 1
fi

args=()
[[ "$*" == *"--simulate"* ]] && args+=(--simulate)

if [[ "$*" == *"--terminal"* ]]; then
  exec python3 tour_lite.py "${args[@]}"
elif [[ "$*" == *"--desktop"* ]]; then
  exec python3 tour_gui.py "${args[@]}"
elif [[ "$*" == *"--web"* || "$*" == *"--kiosk"* ]]; then
  [[ "$*" == *"--kiosk"* ]] && args+=(--kiosk)
  exec python3 tour_web.py "${args[@]}"
else
  exec python3 touch_fb.py "${args[@]}"
fi
