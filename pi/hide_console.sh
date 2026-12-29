#!/usr/bin/env bash
# Stop the Linux framebuffer console (fbcon) from drawing its blinking cursor
# or kernel messages on top of /dev/fb0 while touch_fb.py owns the display.
# Run with sudo (called via ExecStartPre of nexus4-touch.service).
# To restore normal console output: echo 1 | sudo tee /sys/class/vtconsole/vtcon1/bind
set -euo pipefail

if [ -f /sys/class/vtconsole/vtcon1/bind ]; then
    echo 0 > /sys/class/vtconsole/vtcon1/bind
fi
if [ -w /dev/tty1 ] && command -v setterm >/dev/null; then
    setterm -cursor off -blank 0 -powersave off > /dev/tty1 2>/dev/null || true
fi
