#!/usr/bin/env python3
"""NEXUS-4 direct framebuffer touchscreen menu for Raspberry Pi OS Lite.

Draws the 4 destination buttons + E-STOP straight to /dev/fb0 and reads touch
taps from /dev/input/event* (evdev protocol) — no X server, Tkinter, browser,
or third-party Python packages required.

Four buttons: 1. Library  2. Reception  3. Management Office  4. Exit Door

UI features:
  * Rounded, border-styled buttons with press feedback (smooth edges).
  * Status indicator dots (Wi-Fi, LiDAR, E-STOP).
  * DEBUG screen: local shell console + on-screen keyboard so basic debugging
    can be done on the device without SSH or another computer.

    python3 touch_fb.py                 # real framebuffer + touchscreen
    python3 touch_fb.py --simulate      # test nav logic, save a PPM preview
    python3 touch_fb.py --invert-y      # if taps land mirrored vertically
    python3 touch_fb.py --invert-x --swap-xy   # eGalax axis calibration
"""

from __future__ import annotations

import argparse
import fcntl
import math
import mmap
import os
import queue
import select
import signal
import struct
import subprocess
import threading
import time
from pathlib import Path
from typing import Any

from lidar_c1 import RPLidarC1, find_lidar_port, open_lidar
from nav_core import LidarScan
from tour_gui import SimHardware, TourNavigator, load_config
from wifi_link import DEFAULT_ESP_IP, WifiRover, probe_health
import wifi_manager

# ---------------------------------------------------------------------------
# Linux ioctl / evdev constants
# ---------------------------------------------------------------------------

FBIOGET_VSCREENINFO = 0x4600
FBIOGET_FSCREENINFO = 0x4602
EVIOCGABS = lambda axis: 0x80184540 + axis  # _IOR('E', 0x40+axis, input_absinfo)
EV_SYN, EV_KEY, EV_ABS = 0, 1, 3
BTN_LEFT, BTN_TOUCH = 0x110, 0x14A
ABS_X, ABS_Y = 0, 1
ABS_MT_SLOT = 0x2F
ABS_MT_POSITION_X, ABS_MT_POSITION_Y = 0x35, 0x36
ABS_MT_TRACKING_ID = 0x39
INPUT_EVENT_FMT = "<qqHHi"  # struct input_event on 64-bit Linux
INPUT_EVENT_SIZE = struct.calcsize(INPUT_EVENT_FMT)  # 24

# ---------------------------------------------------------------------------
# Tiny 5x7 bitmap font (upper/lowercase / digits / punctuation)
# ---------------------------------------------------------------------------

FONT: dict[str, list[str]] = {
    "A": ["01110", "10001", "10001", "11111", "10001", "10001", "10001"],
    "B": ["11110", "10001", "10001", "11110", "10001", "10001", "11110"],
    "C": ["01110", "10001", "10000", "10000", "10000", "10001", "01110"],
    "D": ["11110", "10001", "10001", "10001", "10001", "10001", "11110"],
    "E": ["11111", "10000", "10000", "11110", "10000", "10000", "11111"],
    "F": ["11111", "10000", "10000", "11110", "10000", "10000", "10000"],
    "G": ["01110", "10001", "10000", "10111", "10001", "10001", "01110"],
    "H": ["10001", "10001", "10001", "11111", "10001", "10001", "10001"],
    "I": ["11111", "00100", "00100", "00100", "00100", "00100", "11111"],
    "J": ["00111", "00010", "00010", "00010", "10010", "10010", "01100"],
    "K": ["10001", "10010", "10100", "11000", "10100", "10010", "10001"],
    "L": ["10000", "10000", "10000", "10000", "10000", "10000", "11111"],
    "M": ["10001", "11011", "10101", "10101", "10001", "10001", "10001"],
    "N": ["10001", "11001", "10101", "10011", "10001", "10001", "10001"],
    "O": ["01110", "10001", "10001", "10001", "10001", "10001", "01110"],
    "P": ["11110", "10001", "10001", "11110", "10000", "10000", "10000"],
    "Q": ["01110", "10001", "10001", "10001", "10101", "10010", "01101"],
    "R": ["11110", "10001", "10001", "11110", "10100", "10010", "10001"],
    "S": ["01111", "10000", "10000", "01110", "00001", "00001", "11110"],
    "T": ["11111", "00100", "00100", "00100", "00100", "00100", "00100"],
    "U": ["10001", "10001", "10001", "10001", "10001", "10001", "01110"],
    "V": ["10001", "10001", "10001", "10001", "10001", "01010", "00100"],
    "W": ["10001", "10001", "10001", "10101", "10101", "11011", "10001"],
    "X": ["10001", "10001", "01010", "00100", "01010", "10001", "10001"],
    "Y": ["10001", "10001", "01010", "00100", "00100", "00100", "00100"],
    "Z": ["11111", "00001", "00010", "00100", "01000", "10000", "11111"],
    # Lowercase (x-height glyphs start on row 2; descenders use row 6)
    "a": ["00000", "00000", "01110", "00001", "01111", "10001", "01111"],
    "b": ["10000", "10000", "11110", "10001", "10001", "10001", "11110"],
    "c": ["00000", "00000", "01110", "10001", "10000", "10001", "01110"],
    "d": ["00001", "00001", "01111", "10001", "10001", "10001", "01111"],
    "e": ["00000", "00000", "01110", "10001", "11111", "10000", "01110"],
    "f": ["00110", "01001", "01000", "11100", "01000", "01000", "01000"],
    "g": ["00000", "00000", "01111", "10001", "01111", "00001", "01110"],
    "h": ["10000", "10000", "11110", "10001", "10001", "10001", "10001"],
    "i": ["00100", "00000", "01100", "00100", "00100", "00100", "01110"],
    "j": ["00010", "00000", "00110", "00010", "00010", "10010", "01100"],
    "k": ["10000", "10000", "10010", "10100", "11000", "10100", "10010"],
    "l": ["01100", "00100", "00100", "00100", "00100", "00100", "01110"],
    "m": ["00000", "00000", "11010", "10101", "10101", "10101", "10101"],
    "n": ["00000", "00000", "11110", "10001", "10001", "10001", "10001"],
    "o": ["00000", "00000", "01110", "10001", "10001", "10001", "01110"],
    "p": ["00000", "00000", "11110", "10001", "11110", "10000", "10000"],
    "q": ["00000", "00000", "01111", "10001", "01111", "00001", "00001"],
    "r": ["00000", "00000", "10110", "11001", "10000", "10000", "10000"],
    "s": ["00000", "00000", "01111", "10000", "01110", "00001", "11110"],
    "t": ["01000", "01000", "11100", "01000", "01000", "01001", "00110"],
    "u": ["00000", "00000", "10001", "10001", "10001", "10011", "01101"],
    "v": ["00000", "00000", "10001", "10001", "10001", "01010", "00100"],
    "w": ["00000", "00000", "10001", "10001", "10101", "10101", "01010"],
    "x": ["00000", "00000", "10001", "01010", "00100", "01010", "10001"],
    "y": ["00000", "00000", "10001", "10001", "01111", "00001", "01110"],
    "z": ["00000", "00000", "11111", "00010", "00100", "01000", "11111"],
    "0": ["01110", "10001", "10011", "10101", "11001", "10001", "01110"],
    "1": ["00100", "01100", "00100", "00100", "00100", "00100", "01110"],
    "2": ["01110", "10001", "00001", "00010", "00100", "01000", "11111"],
    "3": ["11110", "00001", "00001", "01110", "00001", "00001", "11110"],
    "4": ["00010", "00110", "01010", "10010", "11111", "00010", "00010"],
    "5": ["11111", "10000", "10000", "11110", "00001", "00001", "11110"],
    "6": ["01110", "10000", "10000", "11110", "10001", "10001", "01110"],
    "7": ["11111", "00001", "00010", "00100", "01000", "01000", "01000"],
    "8": ["01110", "10001", "10001", "01110", "10001", "10001", "01110"],
    "9": ["01110", "10001", "10001", "01111", "00001", "00001", "01110"],
    " ": ["00000"] * 7,
    ".": ["00000", "00000", "00000", "00000", "00000", "01100", "01100"],
    ",": ["00000", "00000", "00000", "00000", "00110", "00100", "01000"],
    ":": ["00000", "01100", "01100", "00000", "01100", "01100", "00000"],
    "-": ["00000", "00000", "00000", "11111", "00000", "00000", "00000"],
    "/": ["00001", "00010", "00010", "00100", "01000", "01000", "10000"],
    "?": ["01110", "10001", "00001", "00010", "00100", "00000", "00100"],
    "!": ["00100", "00100", "00100", "00100", "00100", "00000", "00100"],
    "(": ["00010", "00100", "01000", "01000", "01000", "00100", "00010"],
    ")": ["01000", "00100", "00010", "00010", "00010", "00100", "01000"],
    "%": ["11001", "11010", "00010", "00100", "01000", "01011", "10011"],
    "+": ["00000", "00100", "00100", "11111", "00100", "00100", "00000"],
    "=": ["00000", "00000", "11111", "00000", "11111", "00000", "00000"],
    "@": ["01110", "10001", "10101", "10101", "11111", "10001", "01110"],
    "_": ["00000", "00000", "00000", "00000", "00000", "00000", "11111"],
    "°": ["01100", "10010", "01100", "00000", "00000", "00000", "00000"],
    # Extra punctuation used by shell output / debug console
    "'": ["00100", "00100", "00000", "00000", "00000", "00000", "00000"],
    '"': ["01010", "01010", "00000", "00000", "00000", "00000", "00000"],
    "|": ["00100", "00100", "00100", "00100", "00100", "00100", "00100"],
    ";": ["00000", "00100", "00000", "00000", "00100", "00100", "01000"],
    "&": ["01100", "10010", "10100", "01000", "10101", "10010", "01101"],
    "#": ["01010", "01010", "11111", "01010", "11111", "01010", "01010"],
    "*": ["00000", "10101", "01110", "11111", "01110", "10101", "00000"],
    "<": ["00010", "00100", "01000", "10000", "01000", "00100", "00010"],
    ">": ["01000", "00100", "00010", "00001", "00010", "00100", "01000"],
    "$": ["00100", "01111", "10100", "01110", "00101", "11110", "00100"],
    "\\": ["10000", "01000", "01000", "00100", "00010", "00010", "00001"],
    "[": ["01110", "01000", "01000", "01000", "01000", "01000", "01110"],
    "]": ["01110", "00010", "00010", "00010", "00010", "00010", "01110"],
    "~": ["00000", "00000", "01000", "10101", "00010", "00000", "00000"],
    "^": ["00100", "01010", "10001", "00000", "00000", "00000", "00000"],
    "{": ["00110", "01000", "01000", "10000", "01000", "01000", "00110"],
    "}": ["01100", "00010", "00010", "00001", "00010", "00010", "01100"],
    "·": ["00000", "00000", "00000", "00100", "00000", "00000", "00000"],
    # Punctuation / symbols used by shell output and the scroll keys
    "`": ["00000", "00100", "01000", "00000", "00000", "00000", "00000"],
    "▲": ["00100", "01110", "10101", "00100", "00100", "00100", "00100"],
    "▼": ["00100", "00100", "00100", "00100", "10101", "01110", "00100"],
    "‹": ["00010", "00100", "01000", "11111", "01000", "00100", "00010"],
    "›": ["01000", "00100", "00010", "11111", "00010", "00100", "01000"],
}


def text_width(text: str, scale: int) -> int:
    return max(0, len(text) * 6 - 1) * scale


def wrap_text(text: str, scale: int, max_width: int) -> list[str]:
    """Wrap text to fit max_width (in pixels), honouring explicit newlines."""
    lines: list[str] = []
    for hard in text.split("\n"):
        words = hard.split()
        if not words:
            lines.append("")
            continue
        cur = ""
        for w in words:
            trial = (cur + " " + w).strip()
            if cur and text_width(trial, scale) > max_width:
                lines.append(cur)
                cur = w
            else:
                cur = trial
        lines.append(cur)
    return lines


def wrap_terminal(text: str, scale: int, max_width: int) -> list[str]:
    """Wrap terminal output to max_width pixels by character count only.

    Unlike wrap_text() (which collapses whitespace for button labels), this
    preserves every space and tab so indentation and column alignment survive.
    Tabs expand to 4 spaces and one trailing newline is ignored.
    """
    text = text.replace("\r\n", "\n").replace("\r", "\n").replace("\t", "    ")
    if text.endswith("\n"):
        text = text[:-1]
    if not text:
        return [""]
    cols = max(1, (max_width + scale) // (6 * scale)) if scale > 0 else 1
    lines: list[str] = []
    for hard in text.split("\n"):
        if not hard:
            lines.append("")
            continue
        for i in range(0, len(hard), cols):
            lines.append(hard[i:i + cols])
    return lines


def truncate_ellipsis(text: str, scale: int, max_width: int) -> str:
    """Shorten text to fit max_width pixels, ending in '...' when cut."""
    if scale <= 0 or max_width <= 0:
        return ""
    norm = Framebuffer._normalise(str(text))
    if text_width(norm, scale) <= max_width:
        return norm
    max_chars = (max_width + scale) // (6 * scale)
    if max_chars <= 3:
        return "." * max(0, max_chars)
    return norm[:max_chars - 3] + "..."


def fit_text(text: str, scale: int, max_width: int) -> str:
    """Shorten text to fit max_width pixels, ending in '...' when cut.

    Unlike truncate_ellipsis() this keeps case intact and returns '' when
    nothing fits at all, so status/info/footer lines never render a bare
    '.' from the 5x7 font.
    """
    if scale <= 0 or max_width <= 0:
        return ""
    norm = Framebuffer._normalise(str(text))
    if text_width(norm, scale) <= max_width:
        return norm
    max_chars = (max_width + scale) // (6 * scale)
    if max_chars <= 3:
        return ""
    return norm[:max_chars - 3] + "..."


def dim_color(color: tuple[int, int, int], amount: int = 45) -> tuple[int, int, int]:
    """Return a darker shade of `color` for busy/dimmed states."""
    return tuple(max(0, c - amount) for c in color)


def _is_true(value: Any) -> bool:
    return value is True or str(value).strip().lower() in ("true", "1", "yes")


def _signal_int(value: Any) -> int:
    try:
        return max(0, min(100, int(float(value))))
    except (TypeError, ValueError):
        return 0


def _bars_for_signal(signal: Any) -> int:
    try:
        return max(0, min(4, int(wifi_manager.signal_bars(_signal_int(signal)))))
    except Exception:
        sig = _signal_int(signal)
        if sig >= 75:
            return 4
        if sig >= 50:
            return 3
        if sig >= 25:
            return 2
        if sig > 0:
            return 1
        return 0


def _tier_color(bars: int) -> tuple[int, int, int]:
    if bars >= 3:
        return (110, 231, 183)
    if bars == 2:
        return (255, 209, 102)
    if bars == 1:
        return (255, 107, 107)
    return (90, 105, 125)


def draw_wifi_icon(fb: Any, cx: int, cy: int, bars: int,
                   color: tuple[int, int, int]) -> None:
    """Wi-Fi fan: a dot (cy is the dot centre) plus three arcs of small blocks.

    bars 0..4 lights dot + arcs progressively (4 = dot + all three arcs);
    unlit elements are drawn dim grey so the fan shape stays visible.
    """
    bars = max(0, min(4, int(bars)))
    dim = (74, 88, 110)
    lit = (bars >= 1, bars >= 2, bars >= 3, bars >= 4)
    fb.dot(cx, cy, 3, color if lit[0] else dim)
    for arc_idx, radius in enumerate((8, 12, 16)):
        arc_color = color if lit[arc_idx + 1] else dim
        for deg in range(-55, 56, 8):
            ang = -math.pi / 2 + math.radians(deg)
            px = cx + int(round(math.cos(ang) * radius))
            py = cy + int(round(math.sin(ang) * radius))
            fb.fill(px - 2, py - 2, px + 3, py + 3, arc_color)


DEBUG_MAX_LINES = 300
DEBUG_TIMEOUT_DEFAULT = 30   # seconds for ordinary DEBUG commands
DEBUG_TIMEOUT_LONG = 40      # nmcli/journal-class commands


# ---------------------------------------------------------------------------
# Colours
# ---------------------------------------------------------------------------

BG = (16, 24, 39)          # canvas background
PANEL = (27, 38, 59)       # status panel / input box
PANEL_RIM = (40, 55, 75)   # subtle inner rim
BORDER = (52, 68, 92)      # button border
BLUE = (43, 127, 255)      # primary
BLUE_ACTIVE = (30, 100, 216)
BLUE_DIM = (18, 55, 115)   # pressed primary
RED = (211, 47, 47)        # E-STOP
RED_LATCH = (200, 20, 20)  # E-STOP latched (latched emergency stop)
RED_DIM = (140, 30, 30)
WHITE = (240, 245, 255)
MUTED = (159, 179, 200)
CYAN = (138, 212, 255)
YELLOW = (255, 209, 102)
GREEN = (110, 231, 183)
ERR = (255, 107, 107)
GREY = (90, 105, 125)


# ---------------------------------------------------------------------------
# Framebuffer
# ---------------------------------------------------------------------------

class Framebuffer:
    """Minimal RGB framebuffer writer supporting 16/24/32 bpp."""

    def __init__(self, path: str = "/dev/fb0",
                 width: int | None = None, height: int | None = None):
        # The panel may enumerate a few seconds after boot (or after a
        # replug): wait briefly instead of dying instantly, which turns
        # a slow display into a systemd crash-restart loop.
        for _ in range(40):
            if os.path.exists(path):
                break
            time.sleep(0.5)
        self.fd = os.open(path, os.O_RDWR)
        vbuf = bytearray(128)
        fbuf = bytearray(128)
        fcntl.ioctl(self.fd, FBIOGET_VSCREENINFO, vbuf)
        fcntl.ioctl(self.fd, FBIOGET_FSCREENINFO, fbuf)
        v = struct.unpack_from("<24I", vbuf)
        self.width, self.height, self.vwidth, self.vheight = v[0], v[1], v[2], v[3]
        self.bpp = v[6]
        self.ro, self.rl = v[8], v[9]
        self.go, self.gl = v[11], v[12]
        self.bo, self.bl = v[14], v[15]
        self.smem_len = struct.unpack_from("<I", fbuf, 24)[0]
        self.line_length = struct.unpack_from("<I", fbuf, 48)[0]
        if width and height:
            self.width, self.height = width, height
        self.stride = self.line_length
        map_len = max(self.smem_len, self.stride * self.height)
        self.mm = mmap.mmap(self.fd, map_len, offset=0)
        self.buf = bytearray(self.stride * self.height)
        print(f"Framebuffer {self.width}x{self.height} {self.bpp}bpp "
              f"(R@{self.ro}/{self.rl} G@{self.go}/{self.gl} B@{self.bo}/{self.bl})")

    def _pack(self, r: int, g: int, b: int) -> bytes:
        if self.bpp == 16:
            return struct.pack("<H", ((r >> 3) << self.ro) | ((g >> 2) << self.go) | ((b >> 3) << self.bo))
        if self.bpp == 24:
            return bytes((b, g, r))
        val = ((r & 0xFF) << self.ro) | ((g & 0xFF) << self.go) | ((b & 0xFF) << self.bo)
        return struct.pack("<I", val)

    def fill(self, x1: int, y1: int, x2: int, y2: int, color: tuple[int, int, int]) -> None:
        x1, y1 = max(0, x1), max(0, y1)
        x2, y2 = min(self.width, x2), min(self.height, y2)
        if x2 <= x1 or y2 <= y1:
            return
        px = self._pack(*color)
        nbytes = len(px)
        row = px * (x2 - x1)
        for y in range(y1, y2):
            off = y * self.stride + x1 * nbytes
            self.buf[off:off + len(row)] = row

    def fill_rounded(self, x1: int, y1: int, x2: int, y2: int,
                     color: tuple[int, int, int], radius: int = 8) -> None:
        """Filled rectangle with properly rounded corners.

        Rows are clamped to the rounded silhouette; pixels outside the shape
        are left untouched (so an outer rounded rect can be masked to the
        background, and an inner rounded rect drawn on top leaves the outer
        rim intact as a concentric border).
        """
        x1, y1 = max(0, x1), max(0, y1)
        x2, y2 = min(self.width, x2), min(self.height, y2)
        if x2 <= x1 or y2 <= y1:
            return
        r = min(radius, (x2 - x1) // 2, (y2 - y1) // 2)
        px = self._pack(*color)
        nbytes = len(px)
        for y in range(y1, y2):
            off_row = min(y - y1, y2 - 1 - y)
            if off_row >= r or r <= 0:
                inset = 0
            else:
                # Pixel-centre distance from the corner-arc centre, then how
                # far the arc cuts in horizontally on this row.
                dy = r - off_row - 0.5
                reach = math.sqrt(max(0.0, r * r - dy * dy))
                inset = max(0, int(math.ceil(r - 0.5 - reach)))
            xa, xb = x1 + inset, x2 - inset
            if xb <= xa:
                continue
            row = px * (xb - xa)
            off = y * self.stride + xa * nbytes
            self.buf[off:off + len(row)] = row

    def dot(self, x: int, y: int, r: int, color: tuple[int, int, int]) -> None:
        """Small filled circle (status indicator)."""
        self.fill_rounded(x - r, y - r, x + r + 1, y + r + 1, color, radius=r)

    @staticmethod
    def _normalise(text: str) -> str:
        # Normalise punctuation coming from nav/network status strings so the
        # 5x7 font never renders "?" boxes mid-sentence.  Tabs become 4 spaces.
        return (text.replace("—", "-").replace("–", "-")
                    .replace("…", "...").replace("’", "'")
                    .replace("‘", "'").replace("“", '"').replace("”", '"')
                    .replace("\t", "    ").replace("\r", "").replace("\n", " "))

    def _draw_glyphs(self, cx: int, y: int, text: str, scale: int,
                     color: tuple[int, int, int]) -> None:
        for ch in text:
            glyph = FONT.get(ch, FONT["?"])
            for gy, row in enumerate(glyph):
                for gx, bit in enumerate(row):
                    if bit == "1":
                        self.fill(cx + gx * scale, y + gy * scale,
                                  cx + (gx + 1) * scale, y + (gy + 1) * scale, color)
            cx += 6 * scale

    def text(self, x: int, y: int, text: str, scale: int,
             color: tuple[int, int, int], max_width: int | None = None) -> None:
        """UI text: punctuation-normalised and upper-cased (headings/buttons)."""
        text = self._normalise(text).upper()
        text = truncate_ellipsis(text, scale, max_width or self.width)
        self._draw_glyphs(x, y, text, scale, color)

    def text_raw(self, x: int, y: int, text: str, scale: int,
                 color: tuple[int, int, int], max_width: int | None = None) -> None:
        """Case- and space-preserving text for terminals, SSIDs, status lines.

        Each character (including spaces) advances 6*scale pixels; tabs are
        drawn as 4 spaces.  Text is clipped cleanly at max_width (default: the
        right edge of the framebuffer) without an ellipsis or bogus glyph.
        """
        text = self._normalise(text)
        limit = max(0, (self.width - x) if max_width is None else min(max_width, self.width - x))
        if scale <= 0:
            return
        max_chars = (limit + scale) // (6 * scale)
        if len(text) > max_chars:
            text = text[:max_chars]
        self._draw_glyphs(x, y, text, scale, color)

    def text_centered(self, x1: int, x2: int, y: int, text: str, scale: int,
                      color: tuple[int, int, int]) -> None:
        w = text_width(text, scale)
        self.text(max(x1, (x1 + x2 - w) // 2), y, text, scale, color,
                  max_width=x2 - x1)

    def text_raw_centered(self, x1: int, x2: int, y: int, text: str, scale: int,
                          color: tuple[int, int, int]) -> None:
        """Case-preserving centred text (clipped to the x1..x2 span)."""
        norm = self._normalise(text)
        w = text_width(norm, scale)
        self.text_raw(max(x1, (x1 + x2 - w) // 2), y, norm, scale, color,
                      max_width=x2 - x1)

    def flush(self) -> None:
        self.mm[:len(self.buf)] = self.buf

    def save_ppm(self, path: str) -> None:
        w, h = self.width, self.height
        nbytes = self.bpp // 8
        with open(path, "wb") as f:
            f.write(f"P6\n{w} {h}\n255\n".encode())
            for y in range(h):
                for x in range(w):
                    off = y * self.stride + x * nbytes
                    raw = self.buf[off:off + nbytes]
                    if self.bpp == 16:
                        v = struct.unpack("<H", raw)[0]
                        r = ((v >> self.ro) & ((1 << self.rl) - 1)) * 255 // ((1 << self.rl) - 1)
                        g = ((v >> self.go) & ((1 << self.gl) - 1)) * 255 // ((1 << self.gl) - 1)
                        b = ((v >> self.bo) & ((1 << self.bl) - 1)) * 255 // ((1 << self.bl) - 1)
                        f.write(bytes((r, g, b)))
                    elif self.bpp == 24:
                        f.write(bytes((raw[2], raw[1], raw[0])))
                    else:
                        v = struct.unpack("<I", raw)[0]
                        r = (v >> self.ro) & 0xFF
                        g = (v >> self.go) & 0xFF
                        b = (v >> self.bo) & 0xFF
                        f.write(bytes((r, g, b)))

    def close(self) -> None:
        self.mm.close()
        os.close(self.fd)


class FakeFramebuffer(Framebuffer):
    """In-memory framebuffer for --simulate / layout testing without /dev/fb0."""

    def __init__(self, width: int = 1024, height: int = 600):
        self.width, self.height = width, height
        self.bpp, self.stride = 32, width * 4
        self.ro, self.rl, self.go, self.gl, self.bo, self.bl = 16, 8, 8, 8, 0, 8
        self.buf = bytearray(self.stride * height)

    def flush(self) -> None:
        pass

    def close(self) -> None:
        pass


# ---------------------------------------------------------------------------
# evdev touchscreen reader
# ---------------------------------------------------------------------------

def find_touchscreen() -> str | None:
    """Find the eventN device with absolute axes (touchscreen, not a keyboard)."""
    try:
        devices = Path("/proc/bus/input/devices").read_text()
    except OSError:
        return None
    for block in devices.split("\n\n"):
        if "B: ABS=" not in block:
            continue
        try:
            abs_bits = int(block.split("B: ABS=")[1].split()[0], 16)
        except (ValueError, IndexError):
            continue
        if not (abs_bits & 0b11):
            continue
        for line in block.splitlines():
            if line.startswith("H: Handlers="):
                for tok in line.split():
                    if tok.startswith("event"):
                        return "/dev/input/" + tok
    return None


def abs_range(fd: int, axis: int, fallback: int) -> tuple[int, int]:
    try:
        data = bytearray(24)
        fcntl.ioctl(fd, EVIOCGABS(axis), data)
        _, lo, hi = struct.unpack_from("<iii", data)
        if hi > lo:
            return lo, hi
    except OSError:
        pass
    return 0, fallback


class NullLidar:
    """Placeholder when the C1 is not plugged in yet: menu still displays."""

    def latest_scan(self) -> LidarScan:
        return LidarScan([])

    def stop(self) -> None:
        pass


class TouchReader:
    """evdev reader for single-touch (ABS_X/Y) and Type-B multitouch panels."""

    def __init__(self, path: str, width: int, height: int,
                 invert_x: bool = False, invert_y: bool = False,
                 swap_xy: bool = False):
        self.path = path
        self.width, self.height = width, height
        self.invert_x, self.invert_y, self.swap_xy = invert_x, invert_y, swap_xy
        self.fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
        # Prefer multitouch axes when present (e.g. WaveShare WS170120 reports
        # ABS_MT_POSITION_X/Y), else fall back to single-touch ABS_X/ABS_Y.
        self.xmin, self.xmax = abs_range(self.fd, ABS_MT_POSITION_X, 0)
        self.ymin, self.ymax = abs_range(self.fd, ABS_MT_POSITION_Y, 0)
        if self.xmax == 0:
            self.xmin, self.xmax = abs_range(self.fd, ABS_X, 4096)
        if self.ymax == 0:
            self.ymin, self.ymax = abs_range(self.fd, ABS_Y, 4096)
        self.x, self.y = 0, 0
        self.pressed = False
        self._touched = False
        self._release = False
        self._slot = 0
        self.events: queue.Queue[tuple[int, int]] = queue.Queue()
        self._stop = threading.Event()
        print(f"Touchscreen {path}: X=[{self.xmin},{self.xmax}] Y=[{self.ymin},{self.ymax}]")

    def _map(self, ax: int, ay: int) -> tuple[int, int]:
        nx = (ax - self.xmin) / max(1, self.xmax - self.xmin)
        ny = (ay - self.ymin) / max(1, self.ymax - self.ymin)
        if self.invert_x:
            nx = 1.0 - nx
        if self.invert_y:
            ny = 1.0 - ny
        if self.swap_xy:
            nx, ny = ny, nx
        return int(nx * self.width), int(ny * self.height)

    def run(self) -> None:
        leftover = b""
        while not self._stop.is_set():
            r, _, _ = select.select([self.fd], [], [], 0.2)
            if not r:
                continue
            try:
                chunk = os.read(self.fd, INPUT_EVENT_SIZE * 64)
            except BlockingIOError:
                continue
            if not chunk:
                continue
            data = leftover + chunk
            n_full = len(data) // INPUT_EVENT_SIZE
            leftover = data[n_full * INPUT_EVENT_SIZE:]
            for i in range(0, n_full * INPUT_EVENT_SIZE, INPUT_EVENT_SIZE):
                _, _, etype, code, value = struct.unpack_from(INPUT_EVENT_FMT, data, i)
                if etype == EV_ABS:
                    if code == ABS_MT_SLOT:
                        self._slot = value
                    elif self._slot == 0 and code == ABS_MT_TRACKING_ID:
                        # Type B multitouch: >=0 = finger down, -1 = finger up
                        if value >= 0:
                            self.pressed = True
                            self._touched = True
                            self._release = False
                        elif self._touched:
                            self._release = True
                    elif code in (ABS_X, ABS_MT_POSITION_X) and (code == ABS_X or self._slot == 0):
                        self.x = value
                    elif code in (ABS_Y, ABS_MT_POSITION_Y) and (code == ABS_Y or self._slot == 0):
                        self.y = value
                elif etype == EV_KEY and code in (BTN_TOUCH, BTN_LEFT):
                    self.pressed = bool(value)
                    if value:
                        self._touched = True
                        self._release = False
                    elif self._touched:
                        self._release = True
                elif etype == EV_SYN and code == 0 and self._release:
                    # Emit at SYN_REPORT so all coordinates in the packet are applied
                    self._release = False
                    self._touched = False
                    self.pressed = False
                    self.events.put(self._map(self.x, self.y))

    def start(self) -> None:
        threading.Thread(target=self.run, name="touch-reader", daemon=True).start()

    def close(self) -> None:
        self._stop.set()
        os.close(self.fd)


# ---------------------------------------------------------------------------
# Touchscreen menu app
# ---------------------------------------------------------------------------

class TouchMenu:
    def __init__(self, fb: Framebuffer, cfg: dict[str, Any], nav: TourNavigator,
                 preview: str | None = None):
        self.fb = fb
        self.cfg = cfg
        self.nav = nav
        self.preview = preview
        self.screen = "main"            # main | network | password | debug
        self.buttons: list[tuple[int, int, int, int, str, str]] = []
        self.net_rows: list[dict[str, str]] = []
        self.net_status = ""
        self.net_scanning = False
        self.pending_ssid: str | None = None
        self.password = ""
        self.upper = False
        self._ap_mode_at_layout = wifi_manager.is_ap_mode()
        # Debug console state
        self.debug_lines: list[str] = []
        self.debug_input = ""
        self.debug_scroll = 0
        self.debug_cwd: Path = Path.home()   # persistent between commands
        self._debug_running = 0            # background debug commands in flight
        self._notice = ""                  # transient footer notice (e.g. DEBUG blocked)
        self._power_confirm_until = 0.0     # POWER button armed-until timestamp (two-tap confirm)
        self._debug_lock = threading.Lock()
        self.dbg_sym = False
        self.pwd_sym = False     # password-screen SYM layer state
        self.pressed: str | None = None
        self._cursor_t = 0.0
        self._draw_lock = threading.RLock()
        self._go_pending = False
        self._go_lock = threading.RLock()  # serializes go completion vs estop/switch
        self._go_epoch = 0  # bumped by estop/wifi/ap/power/debug to cancel pending go
        self._go_seq = 0
        self._esp_health: dict[str, Any] | None = None
        self._esp_probe_t = 0.0
        self._esp_probe_inflight = False
        self._layout_screen: str | None = None
        self.sub_scale = 1
        self.pwd_box = (0, 0, 0, 0)
        # Minimap geometry (set by _layout_main; None/empty until then,
        # and when the rail is disabled on narrow screens).
        self.minimap_box: tuple[int, int, int, int] | None = None
        self.minimap_center: tuple[int, int] = (0, 0)
        self.minimap_px_per_m: float = 0.0
        self.minimap_range_m: float = 5.0
        self._minimap_ring_offsets: list[tuple[int, int]] = []
        self._rail_w: int = 0
        # Network-screen pager / busy state
        self.net_offset = 0
        self._net_busy = False
        self._layout()
        self.draw()

    # ------------------------------------------------------------------
    # Layouts
    # ------------------------------------------------------------------

    def _layout(self) -> None:
        with self._draw_lock:
            if self.screen == "network":
                self._layout_network()
            elif self.screen == "password":
                self._layout_password()
            elif self.screen == "debug":
                self._layout_debug()
            else:
                self._layout_main()
            self._layout_screen = self.screen

    def _layout_main(self) -> None:
        self._ap_mode_at_layout = wifi_manager.is_ap_mode()
        w, h = self.fb.width, self.fb.height
        header_h = max(56, h // 10)
        status_h = max(46, h // 11)
        footer_h = max(36, h // 15)
        pad = max(8, w // 64)
        gap = max(8, w // 80)

        self.header = (pad, pad, w - pad, pad + header_h)
        self.status_box = (pad, pad + header_h + gap, w - pad,
                           pad + header_h + gap + status_h)
        self.footer = (pad, h - pad - footer_h, w - pad, h - pad)

        top = self.status_box[3] + gap
        bottom = self.footer[1] - gap

        # Left rail for the corner minimap: destination grid shifts right
        # and narrows by rail_w. No rail below 700 px wide.
        rail_w = min(240, max(180, w // 5)) if w >= 700 else 0
        self._rail_w = rail_w
        nav_cfg = self.cfg.get("navigation", {})
        if not isinstance(nav_cfg, dict):
            nav_cfg = {}
        raw = nav_cfg.get("minimap_range_m", 5.0)
        try:
            range_m = float(raw) if isinstance(raw, (int, float)) and not isinstance(raw, bool) else 5.0
        except Exception:
            range_m = 5.0
        if not math.isfinite(range_m):
            range_m = 5.0
        range_m = min(12.0, max(2.0, range_m))
        self.minimap_range_m = range_m
        if rail_w:
            side = rail_w
            mx1, my1 = pad, top
            mx2, my2 = mx1 + side, my1 + side
            self.minimap_box = (mx1, my1, mx2, my2)
            self.minimap_center = ((mx1 + mx2) // 2, (my1 + my2) // 2)
            self.minimap_px_per_m = ((mx2 - mx1) / 2 - 4) / range_m
            clip_r = side / 2 - 3
            offsets: list[tuple[int, int]] = []
            for count, frac in ((36, 0.5), (48, 1.0)):
                r = clip_r * frac
                for i in range(count):
                    ang = 2 * math.pi * i / count
                    offsets.append((round(r * math.cos(ang)), round(r * math.sin(ang))))
            self._minimap_ring_offsets = offsets
            content_x1 = pad + rail_w + gap
        else:
            self.minimap_box = None
            self.minimap_center = (0, 0)
            self.minimap_px_per_m = 0.0
            self._minimap_ring_offsets = []
            content_x1 = pad

        gw = (w - pad - content_x1 - gap) // 2
        gh = (bottom - top - gap) // 2
        self.font_scale = max(2, min(6, gw // 22))
        self.small_scale = max(1, self.font_scale // 2)
        self.sub_scale = max(1, self.small_scale - 1)
        self.header_scale = max(2, min(4, w // 220))

        self.buttons = []
        for idx, key in enumerate(sorted(self.cfg["destinations"])):
            row, col = divmod(idx, 2)
            x1 = content_x1 + col * (gw + gap)
            y1 = top + row * (gh + gap)
            x2, y2 = x1 + gw, y1 + gh
            label = f"{key}. {self.cfg['destinations'][key]['name']}"
            self.buttons.append((x1, y1, x2, y2, "go:" + key, label))

        # Header row: E-STOP | DEBUG | WIFI (right aligned). E-STOP is the
        # widest and loudest; all three share one uniform text scale.
        estop_w = max(170, w // 5)
        debug_w = max(110, w // 9)
        wifi_w = max(130, w // 7)
        hdr_btn_scale = min(self.font_scale, max(2, self.header_scale))
        self.hdr_btn_scale = hdr_btn_scale
        self.buttons.append((w - pad - estop_w, pad, w - pad, pad + header_h,
                             "estop", "E-STOP"))
        self.buttons.append((w - pad - estop_w - gap - debug_w, pad,
                             w - pad - estop_w - gap, pad + header_h,
                             "debug", "DEBUG"))
        self.buttons.append((w - pad - estop_w - gap - debug_w - gap - wifi_w, pad,
                             w - pad - estop_w - gap - debug_w - gap, pad + header_h,
                             "wifi", "ESP WIFI OFF" if wifi_manager.is_ap_mode() else "WIFI"))
        if w >= 700:  # POWER left of WIFI (two-tap confirm -> clean OS poweroff)
            _wifi_x1 = w - pad - estop_w - gap - debug_w - gap - wifi_w
            _power_w = max(96, w // 11)
            self.buttons.append((_wifi_x1 - gap - _power_w, pad, _wifi_x1 - gap,
                                 pad + header_h, "power", "POWER"))

    def _layout_network(self) -> None:
        w, h = self.fb.width, self.fb.height
        pad, gap = max(8, w // 64), max(6, w // 96)
        header_h = max(50, h // 11)
        status_h = max(38, h // 14)
        footer_h = max(32, h // 18)
        self.header = (pad, pad, w - pad, pad + header_h)
        self.status_box = (pad, self.header[3] + gap, w - pad,
                           self.header[3] + gap + status_h)
        self.footer = (pad, h - pad - footer_h, w - pad, h - pad)
        self.font_scale = max(2, min(4, w // 180))
        self.small_scale = max(1, self.font_scale // 2)
        # SSID scale 2 + subline scale 2: two 14px lines + gap fit a ~50px
        # card with padding (scale 3 SSID clipped at the card borders).
        self.ssid_scale = 2
        self.sub_scale = 2 if self.font_scale >= 3 else 1
        self.header_scale = self.font_scale

        self.buttons = []
        ap_w = max(120, w // 6)
        rescan_w = max(100, w // 8)
        back_w = max(80, w // 11)
        x_ap = w - pad - ap_w
        x_rescan = x_ap - gap - rescan_w
        x_back = x_rescan - gap - back_w
        self.buttons.append((x_back, pad, x_rescan, pad + header_h, "back", "BACK"))
        self.buttons.append((x_rescan, pad, x_ap, pad + header_h, "rescan", "RESCAN"))
        self.buttons.append((x_ap, pad, w - pad, pad + header_h, "ap_on", "ESP AP ON"))

        top = self.status_box[3] + gap
        bottom = self.footer[1] - gap
        # 6 two-line cards per page + a pager strip below them, so SSID +
        # subline don't overlap and every scanned row stays reachable.
        pager_h = max(28, h // 18)
        cards_bottom = bottom - pager_h - gap
        row_h = max(34, (cards_bottom - top - 5 * gap) // 6)
        for i in range(6):
            y1 = top + i * (row_h + gap)
            y2 = min(y1 + row_h, cards_bottom)
            if y2 - y1 < 24:
                break
            self.buttons.append((pad, y1, w - pad, y2, f"net:{i}", f"NETWORK {i + 1}"))
        self.buttons.append((pad, cards_bottom + gap, w - pad, bottom,
                             "net_page", ""))

    def _tablet_keys(self, rows: list, top: int, bottom: int, gap: int,
                     x_left: int, x_right: int,
                     bottom_weights: list[float] | None = None) -> None:
        """Append tablet-style keyboard keys filling (top,bottom) x (x_left,x_right).

        Every row stretches the full width (no centred short rows leaving
        dead side margins); the last row may use `bottom_weights` so keys
        like SPACE / CONNECT are tablet-wide. Row heights fill the given
        vertical band exactly, so toggling SHIFT/SYM (same row shapes)
        never makes the keyboard jump. Items are labels ("A"), or
        (action, label) tuples for special keys. Action = "key:" + label
        for plain items.
        """
        n = len(rows)
        if n == 0 or bottom <= top:
            return
        row_h = max(24, (bottom - top - (n - 1) * gap) // n)
        usable_w = x_right - x_left
        for r, row in enumerate(rows):
            y1 = top + r * (row_h + gap)
            y2 = y1 + row_h
            weighted = (r == n - 1 and bottom_weights
                        and len(bottom_weights) == len(row))
            if weighted:
                total_w = float(sum(bottom_weights)) or 1.0
                inner_w = usable_w - (len(row) - 1) * gap
                x = x_left
                for i, item in enumerate(row):
                    action, label = item if isinstance(item, tuple) else ("key:" + str(item), str(item))
                    if i == len(row) - 1:
                        kw = x_right - x
                    else:
                        kw = max(24, int(round(inner_w * float(bottom_weights[i]) / total_w)))
                    self.buttons.append((x, y1, x + kw, y2, action, label))
                    x += kw + gap
            else:
                cw = max(20, (usable_w - (len(row) - 1) * gap) // len(row))
                for c, item in enumerate(row):
                    action, label = item if isinstance(item, tuple) else ("key:" + str(item), str(item))
                    x1 = x_left + c * (cw + gap)
                    x2 = x_right if c == len(row) - 1 else x1 + cw
                    self.buttons.append((x1, y1, x2, y2, action, label))

    def _layout_password(self) -> None:
        w, h = self.fb.width, self.fb.height
        pad, gap = max(8, w // 64), max(5, w // 110)
        header_h = max(46, h // 12)
        self.header = (pad, pad, w - pad, pad + header_h)
        self.status_box = (pad, self.header[3] + gap, w - pad,
                           self.header[3] + gap + 46)
        self.font_scale = max(2, min(4, w // 190))
        self.small_scale = max(1, self.font_scale // 2)
        self.sub_scale = max(1, self.small_scale - 1)
        self.header_scale = max(2, self.font_scale - 1)
        self.footer = (pad, h - pad - 30, w - pad, h - pad)
        # Dedicated masked-input field between the status panel and keyboard.
        field_h = max(34, min(48, h // 12))
        self.pwd_box = (pad, self.status_box[3] + gap, w - pad,
                        self.status_box[3] + gap + field_h)

        self.buttons = []
        back_w = max(80, w // 9)
        self.buttons.append((w - pad - back_w, pad, w - pad, pad + header_h, "back", "BACK"))

        # Tablet keyboard: numbers row + 3 letter/symbol rows + weighted
        # action row. SHIFT is momentary (one capital, like DEBUG); SYM
        # swaps the letter rows for punctuation.
        kb_gap = max(6, gap)
        bottom_row = [("key:SHIFT", "SHIFT"), ("key:SYM", "SYM"),
                      ("key:SPACE", "SPACE"), ("key:CLEAR", "CLEAR"),
                      ("key:DEL", "DEL"), ("key:OK", "CONNECT")]
        if getattr(self, "pwd_sym", False):
            rows = [
                list("!@#$%^&*()"),
                list("~/;'\"<>|?\\"),
                list("[]{}=+-_.:"),
                list("0123456789"),
                bottom_row,
            ]
        else:
            rows = [
                list("1234567890"),
                list("QWERTYUIOP"),
                list("ASDFGHJKL"),
                list("ZXCVBNM-_.@#"),
                bottom_row,
            ]
        self._tablet_keys(rows, self.pwd_box[3] + kb_gap,
                          self.footer[1] - kb_gap, kb_gap, pad, w - pad,
                          bottom_weights=[1.2, 0.9, 1.6, 1.0, 1.0, 2.2])

    def _layout_debug(self) -> None:
        """Local shell console + on-screen keyboard for on-device debugging."""
        w, h = self.fb.width, self.fb.height
        pad = max(8, w // 64)          # 16 @1024
        gap = max(6, w // 96)          # 10 @1024
        header_h = max(44, h // 13)    # 46 @600 (was 54; text scale 4 = 28px)
        footer_h = max(28, h // 20)    # 30 @600 (was 37; text 14px)

        self.header = (pad, pad, w - pad, pad + header_h)
        self.footer = (pad, h - pad - footer_h, w - pad, h - pad)
        self.font_scale = max(2, min(4, w // 220))     # 4
        self.small_scale = max(1, self.font_scale - 2)  # 2 (compact console text)
        self.sub_scale = max(1, self.small_scale - 1)
        self.header_scale = self.font_scale

        # Tablet keyboard: 5 full-width rows (~50px keys @1024x600) filling
        # the space above the footer. Output panel gets whatever height is
        # left (no dead band, no capped short keyboard). All rows are
        # 10 keys wide (bottom row weighted) in both ABC and SYM modes, so
        # SHIFT/SYM toggles never shift the grid.
        kb_gap = max(6, gap - 2)
        kb_rows_n = 5
        kb_row_h = max(40, min(48, h // 13))   # 46 @600
        kb_bottom = self.footer[1] - kb_gap
        kb_top = kb_bottom - (kb_rows_n * kb_row_h + (kb_rows_n - 1) * kb_gap)

        # Input line just above the keyboard
        in_h = max(30, h // 18)
        in_bottom = kb_top - kb_gap
        in_top = in_bottom - in_h
        self.dbg_in = (pad, in_top, w - pad, in_bottom)
        self.dbg_out = (pad, self.header[3] + gap, w - pad, in_top - kb_gap)

        self.buttons = []
        back_w = max(100, w // 10)
        estop_w = max(120, w // 7)
        # E-STOP sits left of BACK so a thumb can kill the rover from either
        # side of the screen while in the console.
        self.buttons.append((w - pad - estop_w - gap - estop_w, pad,
                             w - pad - estop_w - gap, pad + header_h,
                             "estop", "E-STOP"))
        self.buttons.append((w - pad - back_w, pad, w - pad, pad + header_h, "back", "BACK"))

        # On-screen keyboard rows (SYM switches to punctuation for shell args).
        # Letters follow self.upper (lowercase by default; SHIFT toggles).
        # Canonical bottom-row key ids/labels: DEL SPC ENT TAB SHIFT SYM CLR EXIT
        # (activate() also accepts the legacy BACKSPACE/SPACE/ENTER/CLEAR/CLOSE).
        bottom_row = ["DEL", "SPC", "ENT", "TAB",
                      "SHIFT", "SYM", "▲", "▼", "CLR", "EXIT"]
        if self.dbg_sym:
            key_rows = [
                list("!@#$%^&*()"),
                list("~/;'\"<>|?\\"),
                list("[]{}=+-_.:"),
                list("0123456789"),
                bottom_row,
            ]
        else:
            key_rows = [
                list("1234567890"),
                list("QWERTYUIOP" if self.upper else "qwertyuiop"),
                list("ASDFGHJKL-" if self.upper else "asdfghjkl-"),
                list("ZXCVBNM.?_" if self.upper else "zxcvbnm.?_"),
                bottom_row,
            ]
        self._tablet_keys(key_rows, kb_top, kb_bottom, kb_gap, pad, w - pad,
                          bottom_weights=[1.5, 3.0, 1.5, 1.0, 1.5, 1.0, 1.0, 1.0, 1.0, 1.0])

    # ------------------------------------------------------------------
    # Drawing helpers
    # ------------------------------------------------------------------

    def draw_button(self, bx1: int, by1: int, bx2: int, by2: int,
                    label: str, bg: tuple[int, int, int] = WHITE,
                    fg: tuple[int, int, int] = WHITE,
                    scale: int = 2, radius: int = 12,
                    action: str = "", rim: tuple[int, int, int] | None = None
                    ) -> None:
        """Rounded button with border, optional press darkening, wrapped text.

        `rim` overrides the outer BORDER colour (used for a white rim around a
        latched E-STOP so the emergency state stays visible even when the
        button colour could be mistaken for a normal red button).
        """
        pressed = bool(action) and self.pressed == action
        inner = tuple(max(0, c - 45) for c in bg) if pressed else bg
        # Outer rounded rect for the rim, inner rounded rect for the fill; the
        # concentric 2px gap between them stays BORDER (or `rim` when set).
        rim_color = rim if rim is not None else BORDER
        self.fb.fill_rounded(bx1, by1, bx2, by2, rim_color, radius=radius)
        self.fb.fill_rounded(bx1 + 2, by1 + 2, bx2 - 2, by2 - 2, inner,
                             radius=max(1, radius - 2))
        avail = bx2 - bx1 - 24 - 8
        lines = wrap_text(label, scale, avail)
        # Auto-fit: shrink until every line fits the width and the block fits
        # the height, so labels never clip/ellipsis-truncate inside a button.
        while scale > 1 and (len(lines) * 9 * scale > (by2 - by1) - 8
                             or any(text_width(ln, scale) > avail for ln in lines)):
            scale -= 1
            lines = wrap_text(label, scale, avail)
        line_h = 9 * scale
        top_y = by1 + (by2 - by1 - len(lines) * line_h) // 2
        for i, line in enumerate(lines):
            self.fb.text_centered(bx1 + 12, bx2 - 12, top_y + i * line_h, line, scale, fg)

    def draw_info_panel(self, line: str) -> None:
        """Rounded status bar for Wi-Fi screens (no health dots, colour-coded text)."""
        fb = self.fb
        x1, y1, x2, y2 = self.status_box
        radius = min(14, (y2 - y1) // 3)
        fb.fill_rounded(x1, y1, x2, y2, BORDER, radius=radius)
        fb.fill_rounded(x1 + 2, y1 + 2, x2 - 2, y2 - 2, PANEL,
                        radius=max(1, radius - 2))
        low = line.lower()
        if "error" in low or "fail" in low or "not found" in low or "not connected" in low:
            color = ERR
        elif "disconnect" in low:
            color = CYAN
        elif "connected" in low or "ready" in low:
            color = GREEN
        else:
            color = CYAN
        avail = x2 - x1 - 32
        scale = self.small_scale
        lines = wrap_text(line, scale, avail)
        while len(lines) > 2 and scale > 1:
            scale -= 1
            lines = wrap_text(line, scale, avail)
        if len(lines) > 2:
            # Keep the TAIL visible: reasons/remedies live at the end.
            suffix = " ".join(lines[1:])
            while suffix and text_width("..." + suffix, scale) > avail:
                suffix = suffix.split(None, 1)[-1] if " " in suffix.strip() else suffix[1:]
            lines = lines[:1] + ["..." + suffix]
        line_h = 7 * scale + 2
        total_h = len(lines) * line_h - 2
        yy = y1 + max(0, (y2 - y1 - total_h) // 2)
        for shown in lines[:2]:
            fb.text_raw(x1 + 16, yy, shown, scale, color, max_width=avail)
            yy += line_h

    def _draw_net_card(self, bx1: int, by1: int, bx2: int, by2: int,
                       n: dict[str, Any], radius: int,
                       row_idx: int = -1) -> None:
        fb = self.fb
        bh = by2 - by1
        ssid = str(n.get("ssid", "") or "")
        sig = _signal_int(n.get("signal", 0))
        bars = _bars_for_signal(n.get("signal", 0))
        tier = _tier_color(bars)
        saved = _is_true(n.get("saved", False))
        in_use = _is_true(n.get("in_use", False))
        security_raw = str(n.get("security_raw") or n.get("security", "") or "")
        try:
            security = str(wifi_manager.normalize_security(security_raw)).upper()
        except Exception:
            security = str(n.get("security", "") or "").upper()
        chan = str(n.get("chan", "") or "").strip()
        inner = (24, 56, 44) if in_use else PANEL
        # Pressed state is keyed on the absolute row index so duplicate dicts
        # (e.g. two identical scanned rows) never highlight the wrong card.
        pressed = self.pressed == f"net:{row_idx}"
        if pressed:
            inner = dim_color(inner, 18)
        fb.fill_rounded(bx1, by1, bx2, by2, BORDER, radius=radius)
        fb.fill_rounded(bx1 + 2, by1 + 2, bx2 - 2, by2 - 2, inner,
                        radius=max(1, radius - 2))

        ssid_scale = getattr(self, "ssid_scale", max(2, min(3, self.font_scale - 1)))
        sub_scale = getattr(self, "sub_scale", max(1, ssid_scale - 1))
        # Right-hand zone: fixed-width [%] field + [wifi icon] at a constant x
        # so the icon column never jitters as % text width changes, then an
        # optional CONNECTED pill at the far right.
        pct_text = f"{sig}%"
        pct_scale = max(1, min(2, sub_scale))
        pct_field_w = max(46, text_width("100%", pct_scale))
        badge_w = 122 if in_use else 0
        pct_x = bx2 - 14 - badge_w - 10 - pct_field_w if in_use else bx2 - 14 - pct_field_w
        icon_cx = pct_x - 26
        icon_cy = by1 + bh // 2 + 7
        # In-use is shown by the pill + inner fill; the icon keeps its tier
        # colour so a weak but in-use link still reads as weak.
        icon_color = tier
        draw_wifi_icon(fb, icon_cx, icon_cy, bars, icon_color)
        # Right-align the % inside its fixed field so every card's right edge
        # (and therefore the icon column) sits at the same x.
        pct_draw_x = pct_x + max(0, pct_field_w - text_width(pct_text, pct_scale))
        fb.text_raw(pct_draw_x, by1 + (bh - 7 * pct_scale) // 2, pct_text, pct_scale,
                    icon_color, max_width=pct_field_w)
        if in_use:
            pill_x2 = bx2 - 14
            pill_x1 = pill_x2 - badge_w
            pill_h = min(24, max(16, bh - 18))
            pill_y1 = by1 + (bh - pill_h) // 2
            fb.fill_rounded(pill_x1, pill_y1, pill_x2, pill_y1 + pill_h,
                            (27, 105, 68), radius=pill_h // 2)
            bscale = max(1, min(2, (badge_w - 12) // max(1, text_width("CONNECTED", 1))))
            fb.text_raw_centered(pill_x1 + 4, pill_x2 - 4,
                                 pill_y1 + (pill_h - 7 * bscale) // 2,
                                 "CONNECTED", bscale, WHITE)

        # Vertically centre SSID + subline as a block so neither clips.
        if bh < 58:
            ssid_scale = min(ssid_scale, 2)
            sub_scale = min(max(sub_scale, 1), 2)
        total_h = 7 * ssid_scale + 3 + 7 * sub_scale
        ssid_y = by1 + max(3, (bh - total_h) // 2)
        text_x = bx1 + 14
        text_avail = max(40, icon_cx - 24 - text_x)
        sid_shown = truncate_ellipsis(ssid, ssid_scale, text_avail)
        fb.text_raw(text_x, ssid_y, sid_shown, ssid_scale, WHITE,
                    max_width=text_avail)

        if in_use:
            # CONNECTED already appears in the pill; don't repeat it in the
            # subline.
            parts = []
            if saved:
                parts.append("SAVED")
            if security:
                parts.append(security)
            if chan:
                parts.append(f"CH {chan}")
            subline = " · ".join(parts)
        elif security == "OPEN":
            subline = "OPEN · SAVED · TAP TO CONNECT" if saved else "OPEN · TAP TO CONNECT"
        elif saved:
            subline = f"{security} · SAVED · TAP TO CONNECT" if security else "SAVED · TAP TO CONNECT"
        else:
            subline = f"{security} · TAP FOR PASSWORD" if security else "TAP FOR PASSWORD"
        sub_shown = truncate_ellipsis(subline, sub_scale, text_avail)
        sub_color = GREEN if in_use else MUTED
        # Subline sits below the SSID (never pulled up over it on short cards).
        sub_y = ssid_y + 7 * ssid_scale + 3
        fb.text_raw(text_x, sub_y, sub_shown, sub_scale, sub_color,
                    max_width=text_avail)

    # ----- ESP health probing (background, throttled, never blocks draw) -----

    def _probe_health_once(self) -> dict[str, Any] | None:
        """One health probe via the rover's own helper or wifi_link.probe_health."""
        rover = getattr(self.nav, "rover", None)
        if isinstance(rover, SimHardware):
            return None
        host = getattr(rover, "host", DEFAULT_ESP_IP) or DEFAULT_ESP_IP
        fn = getattr(rover, "probe_health", None)
        if callable(fn):
            try:
                result = fn(host)
            except TypeError:
                try:
                    result = fn()
                except Exception:
                    return None
            except Exception:
                return None
            return result if isinstance(result, dict) else None
        try:
            return probe_health(host)
        except Exception:
            return None

    def _maybe_probe_esp(self, s: dict[str, Any]) -> None:
        if isinstance(getattr(self.nav, "rover", None), SimHardware):
            return
        state_up = str(s.get("state", "")).strip().upper()
        if state_up in ("DRIVING", "BLOCKED", "AVOID"):
            return
        now = time.monotonic()
        if getattr(self, "_esp_probe_inflight", False):
            return
        if now - getattr(self, "_esp_probe_t", 0.0) < 2.0:
            return
        self._esp_probe_t = now
        self._esp_probe_inflight = True

        def work() -> None:
            try:
                self._esp_health = self._probe_health_once()
            except Exception:
                self._esp_health = None
            finally:
                self._esp_probe_inflight = False

        threading.Thread(target=work, name="esp-health-probe", daemon=True).start()

    def _esp_footer_text(self, s: dict[str, Any]) -> str:
        health = getattr(self, "_esp_health", None)
        if isinstance(health, dict) and health:
            state_txt = str(health.get("s") or health.get("state") or "")
            if not state_txt and health.get("ok"):
                state_txt = "RUN"
            bits = ["ESP"]
            if state_txt:
                bits.append(state_txt.upper())
            wifi_txt = str(health.get("wifi") or "").strip()
            if wifi_txt:
                bits.append(wifi_txt)
            try:
                faults = int(float(health.get("faults")))  # type: ignore[arg-type]
                if faults > 0:
                    bits.append(f"FAULTS {faults}")
            except (TypeError, ValueError):
                pass
            try:
                age_ms = int(float(health.get("age")))  # type: ignore[arg-type]
                if age_ms >= 1000:
                    bits.append(f"AGE {age_ms / 1000:.1f}s")
            except (TypeError, ValueError):
                pass
            try:
                rssi = int(float(health.get("rssi")))  # type: ignore[arg-type]
                bits.append(f"RSSI {rssi}dBm")
            except (TypeError, ValueError):
                pass
            return " ".join(bits)
        if wifi_manager.is_ap_mode():
            return "ESP --"
        return ""

    def _rover_online(self, rover: Any) -> bool:
        """Short-timeout reachability check (run in a background thread)."""
        if isinstance(rover, SimHardware):
            return bool(getattr(rover, "connected", True))
        fn = getattr(rover, "probe_health", None)
        if callable(fn):
            try:
                try:
                    result = fn(DEFAULT_ESP_IP)
                except TypeError:
                    result = fn()
            except Exception:
                return False
            if isinstance(result, dict):
                return True
            if isinstance(result, bool):
                return result
            return result is not None
        probe = getattr(rover, "probe", None)
        if callable(probe):
            try:
                try:
                    return bool(probe(0.3))
                except TypeError:
                    return bool(probe())
            except Exception:
                return False
        try:
            if probe_health(DEFAULT_ESP_IP, timeout_s=0.4) is not None:
                return True
        except Exception:
            pass
        return bool(getattr(rover, "connected", True))

    def draw_status_panel(self, s: dict[str, Any]) -> None:
        """Status bar with coloured health dots + text."""
        fb = self.fb
        x1, y1, x2, y2 = self.status_box
        radius = min(14, (y2 - y1) // 3)
        fb.fill_rounded(x1, y1, x2, y2, BORDER, radius=radius)
        fb.fill_rounded(x1 + 2, y1 + 2, x2 - 2, y2 - 2, PANEL,
                        radius=max(1, radius - 2))

        cx = x1 + 16
        cy = y1 + (y2 - y1) // 2
        dot_r = 5
        # Wi-Fi dot: cached ESP health (RSSI) wins when present.
        link = s.get("link", "").upper()
        dot_color = GREY
        health = getattr(self, "_esp_health", None)
        rssi = None
        if isinstance(health, dict):
            try:
                rssi = float(health.get("rssi"))  # type: ignore[arg-type]
            except (TypeError, ValueError):
                rssi = None
        if rssi is not None:
            if rssi >= -65:
                dot_color = GREEN
            elif rssi >= -80:
                dot_color = CYAN
            elif rssi >= -95:
                dot_color = YELLOW
            else:
                dot_color = ERR
        elif health:
            dot_color = GREEN
        elif wifi_manager.is_ap_mode():
            dot_color = CYAN
        else:
            # Client mode with no ESP health: never green (that means ESP OK).
            dot_color = GREY
        fb.dot(cx, cy, dot_r, dot_color)
        cx += dot_r * 2 + 6
        # LiDAR dot
        lidar_ok = s.get("lidar_pts", 0) > 0
        fb.dot(cx, cy, dot_r, CYAN if lidar_ok else GREY)
        cx += dot_r * 2 + 6
        # E-STOP dot (latched emergency stop shows as red)
        estop = "EMERGENCY STOP" in str(s.get("detail", "")).upper()
        fb.dot(cx, cy, dot_r, RED if estop else GREY)
        cx += dot_r * 2 + 12

        state_up = str(s.get("state", "")).strip().upper()
        if state_up == "DRIVING":
            state_color = CYAN
        elif state_up == "ARRIVED":
            state_color = GREEN
        elif state_up in ("AVOID", "BLOCKED"):
            state_color = YELLOW
        elif state_up in ("ERROR", "TIMEOUT"):
            state_color = ERR
        elif state_up == "READY":
            state_color = WHITE
        else:
            state_color = MUTED
        # Thin progress bar inside the panel while en route.
        progress = s.get("progress")
        show_bar = (
            progress is not None
            and state_up in ("DRIVING", "BLOCKED", "AVOID")
        )
        line = f"{state_up} {s['destination']} {s['detail']}".strip()
        avail = x2 - cx - 16
        shown = truncate_ellipsis(line, self.small_scale, avail)
        text_y = y1 + (y2 - y1 - 7 * self.small_scale) // 2
        if show_bar:
            text_y -= 3
        fb.text_raw(cx, text_y, shown, self.small_scale, state_color,
                    max_width=avail)
        if show_bar:
            try:
                prog = min(1.0, max(0.0, float(progress)))  # type: ignore[arg-type]
            except (TypeError, ValueError):
                prog = 0.0
            bx1 = x1 + 16
            bx2 = x2 - 16
            by2 = y2 - 7
            by1 = by2 - 5
            fb.fill_rounded(bx1, by1, bx2, by2, (52, 68, 92), radius=2)
            fill_w = int(round((bx2 - bx1) * prog))
            if fill_w >= 4:
                fb.fill_rounded(bx1, by1, min(bx2, bx1 + fill_w), by2,
                                state_color, radius=2)
            elif fill_w > 0:
                fb.fill(bx1, by1, bx1 + fill_w, by2, state_color)

    def _draw_minimap(self, readings, theta: float) -> None:
        """Corner LiDAR minimap in the left rail (main screen only).

        Robot-centred, forward = up: readings are heading-relative
        (0 = ahead, CCW+), so a point to the rover's left (a=+pi/2) lands
        left of centre via px = cx - sin(a)*d*px_per_m (and the world
        rotates around the rover as it turns, with no pose math here).
        """
        if self.minimap_box is None:
            return
        fb = self.fb
        x1, y1, x2, y2 = self.minimap_box
        cx, cy = self.minimap_center
        side = x2 - x1
        radius = min(12, max(4, side // 12))
        fb.fill_rounded(x1, y1, x2, y2, BORDER, radius=radius)
        fb.fill_rounded(x1 + 2, y1 + 2, x2 - 2, y2 - 2, PANEL,
                        radius=max(1, radius - 2))
        for dx, dy in self._minimap_ring_offsets or []:
            fb.fill(cx + dx, cy + dy, cx + dx + 2, cy + dy + 2, GREY)

        try:
            range_m = float(self.minimap_range_m)
        except (TypeError, ValueError):
            range_m = 5.0
        if not math.isfinite(range_m) or range_m <= 0:
            range_m = 5.0
        try:
            px_per_m = float(self.minimap_px_per_m)
        except (TypeError, ValueError):
            px_per_m = 0.0
        if not math.isfinite(px_per_m) or px_per_m <= 0:
            px_per_m = 0.0

        if isinstance(readings, (list, tuple)):
            items = readings
        elif readings is None:
            items = []
        else:
            try:
                items = list(readings)
            except Exception:
                items = []
        stride = (len(items) + 199) // 200 if len(items) > 200 else 1
        clip_r = max(0.0, side / 2 - 3)
        clip_r2 = clip_r * clip_r
        drawn = 0
        if px_per_m > 0:
            for reading in items[::stride]:
                try:
                    angle, dist, valid = reading
                except (TypeError, ValueError):
                    continue
                if not valid:
                    continue
                try:
                    angle_f = float(angle)
                    dist_f = float(dist)
                except (TypeError, ValueError):
                    continue
                if not (math.isfinite(angle_f) and math.isfinite(dist_f)):
                    continue
                if dist_f < 0.15 or dist_f >= range_m:
                    continue
                off_x = -math.sin(angle_f) * dist_f * px_per_m
                off_y = -math.cos(angle_f) * dist_f * px_per_m
                if off_x * off_x + off_y * off_y > clip_r2:
                    continue
                px = int(round(cx + off_x))
                py = int(round(cy + off_y))
                if dist_f < 1.5:
                    color = YELLOW
                elif dist_f < 3.0:
                    color = WHITE
                else:
                    color = CYAN
                fb.fill(px - 1, py - 1, px + 2, py + 2, color)
                drawn += 1
        if drawn == 0:
            # Below the centre marker (drawn next): centred on cy would put
            # the rover dot/tick right across the middle of the text.
            fb.text_centered(x1, x2, cy + 8, "NO LIDAR", 1, GREY)

        fb.dot(cx, cy, 4, WHITE)
        fb.fill(cx - 1, cy - 11, cx + 2, cy - 4, WHITE)

        fb.text(x1 + 6, y1 + 5, "LIVE", 1, CYAN)
        fb.text(x1 + 6, y2 - 12, f"{range_m:g}M", 1, GREY)
        try:
            theta_f = float(theta)
        except (TypeError, ValueError):
            theta_f = 0.0
        if not math.isfinite(theta_f):
            theta_f = 0.0
        deg = int(round(math.degrees(theta_f))) % 360
        fb.text(x1 + 6, y2 + 6, f"HDG {deg}", 1, WHITE)

    # ------------------------------------------------------------------
    # Main draw
    # ------------------------------------------------------------------

    def draw(self) -> None:
        # RLock: recursive draw() calls from activate() on the main thread
        # re-enter safely; background threads never call draw() (the main
        # loop redraws every 0.2s).
        with self._draw_lock:
            self._draw_impl()

    def _draw_impl(self) -> None:
        if self.screen != getattr(self, "_layout_screen", None):
            self._layout()  # a background worker switched screens
        if self.screen == "main" and wifi_manager.is_ap_mode() != self._ap_mode_at_layout:
            self._layout()  # header label follows external AP changes
        fb = self.fb
        s = dict(self.nav.snapshot())
        # Idle snapshot has link="unknown": show the real Wi-Fi mode (client /
        # AP) instead of "UNKNOWN" on the status bar and footer.
        if str(s.get("link", "unknown")).lower() == "unknown":
            s["link"] = wifi_manager.mode_summary()
        # Live LiDAR point count even when idle, so the status dot/footer tell
        # the truth at a glance (snapshot only updates lidar_pts while driving).
        # Fetched once per frame and reused for the minimap below; on failure
        # the snapshot lidar_pts value stands, exactly as before.
        scan_readings: list = []
        try:
            scan_readings = list(self.nav.lidar.latest_scan().readings)
            s["lidar_pts"] = len(scan_readings)
        except Exception:
            scan_readings = []
        # DEBUG is blocked while driving: auto-close if a drive started
        # while the console was open.
        if self.screen == "debug" and str(s.get("state", "")).strip().upper() in (
                "DRIVING", "BLOCKED", "AVOID"):
            self.screen = "main"
            self._notice = "DEBUG closed - rover driving"
            self._layout()
        if self.screen == "main":
            self._maybe_probe_esp(s)
        fb.fill(0, 0, fb.width, fb.height, BG)

        # Header
        x1, y1, x2, y2 = self.header
        titles = {"main": "NEXUS-4", "network": "WIFI NETWORKS",
                  "debug": "DEBUG CONSOLE"}
        title = titles.get(self.screen, "NEXUS-4")
        ts = self.header_scale
        header_btn_left = min(
            (b[0] for b in self.buttons if b[1] >= y1 and b[3] <= y2 + 2),
            default=x2 - 300)
        title_avail = max(80, header_btn_left - (x1 + 12) - 8)
        if self.screen == "password":
            ptitle = truncate_ellipsis(
                f"Password: {self.pending_ssid or ''}", ts, title_avail)
            fb.text_raw(x1 + 12, y1 + (y2 - y1 - 7 * ts) // 2, ptitle, ts, WHITE,
                        max_width=title_avail)
        else:
            fb.text(x1 + 12, y1 + (y2 - y1 - 7 * ts) // 2, title, ts, WHITE,
                    max_width=title_avail)

        if self.screen == "debug":
            # Pressed state must clear even on the debug screen (draw returns
            # early here), so the press-timeout lives above the early return.
            now = time.monotonic()
            if self.pressed and now - getattr(self, "_pressed_t", 0) > 0.18:
                self.pressed = None
            self._draw_debug(s)
            fb.flush()
            if self.preview:
                fb.save_ppm(self.preview)
                self.preview = None
            return

        # Status panel (Wi-Fi screens show their own status message)
        if self.screen == "network" and getattr(self, "net_scanning", False):
            dots = "." * (1 + int(time.monotonic() * 2) % 3)
            self.draw_info_panel(f"Scanning Wi-Fi networks{dots}")
        elif self.screen in ("network", "password"):
            self.draw_info_panel(self.net_status or wifi_manager.mode_summary())
        else:
            self.draw_status_panel(s)

        # Corner LiDAR minimap (main screen only, rail layouts only; other
        # layouts leave the geometry attrs stale, so gate on both).
        if self.screen == "main" and getattr(self, "minimap_box", None) is not None:
            pose = s.get("pose") or ()
            theta = pose[2] if isinstance(pose, (list, tuple)) and len(pose) >= 3 else 0.0
            self._draw_minimap(scan_readings, theta)

        # Masked password field (stars + blinking cursor block)
        if self.screen == "password":
            px1, py1, px2, py2 = getattr(self, "pwd_box", (0, 0, 0, 0))
            if px2 > px1 and py2 > py1:
                pr = min(10, (py2 - py1) // 3)
                fb.fill_rounded(px1, py1, px2, py2, BORDER, radius=pr)
                fb.fill_rounded(px1 + 2, py1 + 2, px2 - 2, py2 - 2, PANEL,
                                radius=max(1, pr - 2))
                pscale = max(2, min(3, self.small_scale + 1))
                masked = "*" * len(self.password)
                max_chars = max(0, (px2 - px1 - 36) // (6 * pscale))
                shown_stars = masked[-max_chars:] if len(masked) > max_chars and max_chars else masked
                ty = py1 + (py2 - py1 - 7 * pscale) // 2
                fb.text_raw(px1 + 14, ty, shown_stars, pscale, WHITE,
                            max_width=px2 - px1 - 36)
                if (time.monotonic() - self._cursor_t) % 1.0 < 0.55:
                    cur_w = max(6, 3 * pscale)
                    cur_x = px1 + 14 + len(shown_stars) * 6 * pscale + 3
                    # Clamp inside the box: with a long password the star field
                    # is tail-clipped, so the cursor parks at the right edge.
                    cur_x = min(cur_x, px2 - 12 - cur_w)
                    if cur_x >= px1 + 8:
                        fb.fill(cur_x, ty, cur_x + cur_w, ty + 7 * pscale, CYAN)

        # Destination button scale (uniform, wraps long names)
        dest_labels = [b[5] for b in self.buttons if b[4].startswith("go:")]
        dest_avail = (self.buttons[0][2] - self.buttons[0][0] - 24) if self.buttons else 400
        longest_word = max((len(w) for lbl in dest_labels for w in lbl.split()), default=10)
        dest_scale = min(self.font_scale,
                         max(2, dest_avail // max(1, text_width("M" * longest_word, 1))))

        # Buttons
        now = time.monotonic()
        if self.pressed and now - getattr(self, "_pressed_t", 0) > 0.18:
            self.pressed = None
        for bx1, by1, bx2, by2, action, label in self.buttons:
            bw = bx2 - bx1
            bh = by2 - by1
            radius = min(18, max(5, bh // 3))
            fg = WHITE
            rim = None
            # Arrived destination button turns green (nav clears destination
            # on finish, so also match the destination name in the detail).
            arrived_dest = False
            if action.startswith("go:") and str(s.get("state", "")).strip().lower() == "arrived":
                dest_key = action[3:]
                dest_name = ""
                try:
                    dest_name = str(self.cfg["destinations"][dest_key].get("name", ""))
                except Exception:
                    dest_name = ""
                haystacks = [str(s.get("destination", "")), str(s.get("detail", ""))]
                if dest_name and any(dest_name.lower() in h.lower() for h in haystacks):
                    arrived_dest = True
                elif any(h.startswith(f"{dest_key}.") for h in haystacks):
                    arrived_dest = True
            if action == "estop":
                estop_latched = "EMERGENCY STOP" in str(s.get("detail", "")).upper()
                if estop_latched:
                    bg = RED_LATCH
                    label = "STOPPED"
                    fg = WHITE
                    scale = self.hdr_btn_scale
                    rim = WHITE
                else:
                    bg = RED
                    scale = min(self.font_scale, max(2, self.header_scale))
                    rim = None
            elif action in ("wifi", "ap_on", "rescan", "net_page"):
                if action in ("rescan", "ap_on") and getattr(self, "_net_busy", False):
                    bg = dim_color(BLUE)
                else:
                    bg = BLUE
                scale = min(self.font_scale, max(2, self.header_scale))
                rim = None
            elif action == "debug":
                bg = YELLOW
                fg = (20, 30, 40)
                scale = min(self.font_scale, max(2, self.header_scale))
                rim = None
            elif action == "power":
                scale = min(self.font_scale, max(2, self.header_scale))
                if time.monotonic() < getattr(self, "_power_confirm_until", 0):
                    bg = RED; label = "SURE?"; rim = WHITE
                else:
                    bg = (54, 68, 92); rim = None
            elif action == "back":
                bg = (36, 50, 74)
                scale = min(self.font_scale, max(1, (bw - 24) // max(1, text_width(label, 1))))
            elif action.startswith("net:"):
                # Slot index within the visible page -> absolute row index.
                idx = self.net_offset + int(action[4:])
                if idx >= len(self.net_rows):
                    continue
                n = self.net_rows[idx]
                bg = PANEL
                scale = self.small_scale
            elif action.startswith("key:"):
                bg = (36, 50, 74)
                scale = self.font_scale
            elif arrived_dest:
                bg = (27, 105, 68)
                scale = dest_scale
            elif action == "go:" + (s["destination"].split(".")[0] if s["destination"] else ""):
                bg = BLUE_ACTIVE
                scale = dest_scale
            else:
                bg = BLUE
                scale = dest_scale if action.startswith("go:") else self.font_scale

            if action == "net_page":
                total = len(self.net_rows)
                if total > 6:
                    start = self.net_offset + 1
                    end = min(self.net_offset + 6, total)
                    if self.net_offset + 6 >= total:
                        label = f"TOP {start}-{end} OF {total}"
                    else:
                        label = f"MORE {start}-{end} OF {total}"
                else:
                    label = ""
                    bg = (36, 50, 74)

            if action.startswith("key:"):
                # Rounded on-screen keys (Wi-Fi password keyboard)
                if action == "key:SHIFT":
                    glyph = "SHIFT"
                elif action == "key:SYM":
                    glyph = "SYM"
                elif action == "key:SPACE":
                    glyph = "SPACE"
                elif action == "key:CLEAR":
                    glyph = "CLEAR"
                elif action == "key:DEL":
                    glyph = "DEL"
                elif action == "key:OK":
                    glyph = "CONNECT"
                else:
                    glyph = label if (self.upper or not label.isalpha()) else label.lower()
                pressed = self.pressed == action
                shift_on = ((action == "key:SHIFT" and self.upper)
                            or (action == "key:SYM" and getattr(self, "pwd_sym", False)))
                if pressed:
                    inner = BLUE_DIM if shift_on else (24, 36, 56)
                else:
                    inner = BLUE if shift_on else bg
                kr = min(12, max(3, bh // 4))
                self.fb.fill_rounded(bx1, by1, bx2, by2, BORDER, radius=kr)
                self.fb.fill_rounded(bx1 + 2, by1 + 2, bx2 - 2, by2 - 2, inner,
                                     radius=max(1, kr - 2))
                ks = min(max(2, min(5, bh // 10)),
                         max(1, (bw - 12) // max(1, text_width(glyph, 1))))
                self.fb.text_raw_centered(bx1 + 4, bx2 - 4,
                                          by1 + (bh - 7 * ks) // 2, glyph, ks, WHITE)
                continue

            if action.startswith("net:"):
                self._draw_net_card(bx1, by1, bx2, by2, n, radius, row_idx=idx)
                continue

            self.draw_button(bx1, by1, bx2, by2, label, bg, fg=fg, scale=scale,
                             radius=radius, action=action, rim=rim)

        # Empty network list state
        if self.screen == "network" and not self.net_rows and not getattr(self, "net_scanning", False):
            net_btns = [b for b in self.buttons if b[4].startswith("net:")]
            if net_btns:
                ex1 = net_btns[0][0]
                ey1 = net_btns[0][1]
                ex2 = net_btns[0][2]
                ey2 = net_btns[-1][3]
                er = min(14, max(4, (ey2 - ey1) // 10))
                fb.fill_rounded(ex1, ey1, ex2, ey2, BORDER, radius=er)
                fb.fill_rounded(ex1 + 2, ey1 + 2, ex2 - 2, ey2 - 2, PANEL,
                                radius=max(1, er - 2))
                escale = max(2, self.small_scale)
                msg = "No networks found - tap Rescan"
                mshown = truncate_ellipsis(msg, escale, ex2 - ex1 - 32)
                fb.text_raw_centered(ex1 + 12, ex2 - 12,
                                     ey1 + (ey2 - ey1 - 7 * escale) // 2,
                                     mshown, escale, MUTED)

        # Footer info
        x1, y1, x2, y2 = self.footer
        if self.screen == "password":
            # No star duplicate in the footer: the masked field above the
            # keyboard already shows the password length.
            info = "Tap keys to enter Wi-Fi password - CONNECT when done"
        elif self.screen == "network":
            info = "Select a network - ESP AP On restores NEXUS-4-PI"
        else:
            px, py, th = s["pose"]
            info = (f"WIFI {s['link']}  LIDAR {s['lidar_pts']}  "
                    f"X {px:.1f} Y {py:.1f} {math.degrees(th):.0f} DEG  T {s['elapsed']:.0f}S")
            dist_rem = s.get("dist_remaining")
            state_up_f = str(s.get("state", "")).strip().upper()
            if dist_rem is not None and state_up_f in ("DRIVING", "BLOCKED", "AVOID"):
                try:
                    info += f"  {float(dist_rem):.1f} m left"
                except (TypeError, ValueError):
                    pass
            esp_txt = self._esp_footer_text(s)
            if esp_txt:
                info += f"  {esp_txt}"
        notice = getattr(self, "_notice", "") if self.screen == "main" else ""
        if notice:
            info = notice
        if self.screen == "main":
            fs = max(2, self.small_scale - 1) if fb.width >= 1024 else max(1, self.small_scale - 1)
        elif self.screen == "network":
            fs = max(2, self.small_scale)
        elif self.screen == "password":
            fs = self.small_scale
        else:
            fs = max(1, self.small_scale - 1)
        if notice:
            ftxt = YELLOW
        else:
            ftxt = WHITE if self.screen == "password" else MUTED
        favail = x2 - x1 - 16
        fshown = truncate_ellipsis(info, fs, favail)
        fb.text_raw(x1 + 8, y1 + (y2 - y1 - 7 * fs) // 2,
                    fshown, fs, ftxt, max_width=favail)

        fb.flush()
        if self.preview:
            fb.save_ppm(self.preview)
            self.preview = None

    # ------------------------------------------------------------------
    # Debug console
    # ------------------------------------------------------------------

    def _draw_debug(self, s: dict[str, Any]) -> None:
        fb = self.fb
        x1, y1, x2, y2 = self.dbg_out
        # output panel with 2px rim (outer rounded rect + inner rounded rect)
        fb.fill_rounded(x1, y1, x2, y2, BORDER, radius=12)
        fb.fill_rounded(x1 + 2, y1 + 2, x2 - 2, y2 - 2, PANEL, radius=10)

        avail_w = x2 - x1 - 28
        # Dense console: glyph height 7*scale + 2px leading (>=9 lines @600p).
        line_h = 7 * self.small_scale + 2
        visible = max(1, (y2 - y1 - 16) // line_h)
        # debug_scroll == 0 follows the tail; >0 pins the window that many
        # lines back from the end (▲/▼ keys, clamped to the buffer).
        with self._debug_lock:
            total = len(self.debug_lines)
            scroll = min(max(0, getattr(self, "debug_scroll", 0)),
                         max(0, total - visible))
            self.debug_scroll = scroll
            start = max(0, total - visible - scroll)
            lines = self.debug_lines[start:start + visible]
        for i, line in enumerate(lines):
            fb.text_raw(x1 + 14, y1 + 9 + i * line_h, line, self.small_scale,
                        MUTED, max_width=avail_w)

        # Input line: real case/spaces, tail-clipped so the cursor stays visible.
        xi1, yi1, xi2, yi2 = self.dbg_in
        fb.fill_rounded(xi1, yi1, xi2, yi2, BORDER, radius=8)
        fb.fill_rounded(xi1 + 2, yi1 + 2, xi2 - 2, yi2 - 2, PANEL, radius=6)
        cursor = "_" if (time.monotonic() - self._cursor_t) % 1.0 < 0.5 else " "
        prompt = f"> {self.debug_input}{cursor}"
        in_w = xi2 - xi1 - 24
        in_chars = max(1, (in_w + self.small_scale) // (6 * self.small_scale))
        if len(prompt) > in_chars:
            prompt = prompt[-in_chars:]
        fb.text_raw(xi1 + 12, yi1 + (yi2 - yi1 - 7 * self.small_scale) // 2,
                    prompt, self.small_scale, CYAN, max_width=in_w)

        # Header buttons (BACK + E-STOP)
        estop_latched = "EMERGENCY STOP" in str(s.get("detail", "")).upper()
        for bx1, by1, bx2, by2, action, label in self.buttons:
            if action.startswith("key:"):
                continue
            radius = min(16, max(4, (by2 - by1) // 3))
            if action == "estop":
                btn_label = "STOPPED" if estop_latched else "E-STOP"
                btn_bg = RED_LATCH if estop_latched else RED
                btn_rim = WHITE if estop_latched else None
            else:
                btn_label = label
                btn_bg = (36, 50, 74)
                btn_rim = None
            self.draw_button(bx1, by1, bx2, by2, btn_label, btn_bg,
                             scale=max(2, self.header_scale - 1),
                             radius=radius, action=action, rim=btn_rim)

        # Keyboard keys (rounded, auto-scaled labels, raw case)
        for bx1, by1, bx2, by2, action, label in self.buttons:
            if not action.startswith("key:"):
                continue
            pressed = self.pressed == action
            shift_on = action == "key:SHIFT" and self.upper
            sym_on = action == "key:SYM" and self.dbg_sym
            if pressed:
                inner = BLUE_DIM if (shift_on or sym_on) else (24, 36, 56)
            else:
                inner = BLUE if (shift_on or sym_on) else (36, 50, 74)
            kr = min(12, max(3, (by2 - by1) // 4))
            fb.fill_rounded(bx1, by1, bx2, by2, BORDER, radius=kr)
            fb.fill_rounded(bx1 + 2, by1 + 2, bx2 - 2, by2 - 2, inner,
                            radius=max(1, kr - 2))
            ch = label
            if ch.isalpha() and label not in ("DEL", "SPC", "ENT", "TAB",
                                              "SHIFT", "SYM", "CLR", "EXIT",
                                              "BACKSPACE", "SPACE", "ENTER",
                                              "CLEAR", "CLOSE"):
                ch = ch if self.upper else ch.lower()
            disp = {"BACKSPACE": "DEL", "SPACE": "SPC", "ENTER": "ENT",
                    "CLEAR": "CLR", "CLOSE": "EXIT", "DEL": "DEL",
                    "SPC": "SPC", "ENT": "ENT", "CLR": "CLR",
                    "EXIT": "EXIT", "TAB": "TAB",
                    "SHIFT": "SHIFT", "SYM": "SYM"}.get(label, ch)
            ks = min(max(2, min(5, (by2 - by1) // 10)),
                     max(1, (bx2 - bx1 - 12) // max(1, text_width(disp, 1))))
            fb.text_raw_centered(bx1 + 4, bx2 - 4,
                                 by1 + (by2 - by1 - 7 * ks) // 2, disp, ks, WHITE)

        # Footer: current working directory + shell hint (raw case), ellipsis-
        # truncated so a long cwd never clips mid-character without notice.
        fx1, fy1, fx2, fy2 = self.footer
        foot = f"cwd: {self.debug_cwd} | bash | 30s timeout | SHIFT=upper SYM=symbols"
        favail = fx2 - fx1 - 16
        fshown = fit_text(foot, self.small_scale, favail)
        fy = fy1 + (fy2 - fy1 - 7 * self.small_scale) // 2
        fb.text_raw(fx1 + 8, fy, fshown, self.small_scale, MUTED, max_width=favail)
        # Right-aligned status suffixes (never truncated away by the footer).
        suffixes: list[str] = []
        if getattr(self, "debug_scroll", 0) > 0:
            suffixes.append(f"SCROLL {self.debug_scroll}")
        if getattr(self, "_debug_running", 0) > 0:
            suffixes.append("RUNNING")
        sx = fx2 - 8
        for suf in suffixes:
            sw = text_width(suf, self.small_scale)
            sx -= sw + 8
            fb.text_raw(sx, fy, suf, self.small_scale, YELLOW, max_width=sw + 8)

    def _debug_max_scroll(self) -> int:
        """Largest ▲ scroll offset for the current buffer/panel geometry."""
        try:
            y1, y2 = self.dbg_out[1], self.dbg_out[3]
        except Exception:
            return 0
        line_h = 7 * self.small_scale + 2
        visible = max(1, (y2 - y1 - 16) // line_h)
        return max(0, len(self.debug_lines) - visible)

    def _debug_log(self, text: str) -> None:
        """Append terminal-wrapped lines to the debug buffer (case/spaces kept)."""
        avail_w = self.dbg_out[2] - self.dbg_out[0] - 28
        lines = wrap_terminal(text, self.small_scale, avail_w)
        with self._debug_lock:
            self.debug_lines.extend(lines)
            if len(self.debug_lines) > DEBUG_MAX_LINES:
                del self.debug_lines[:-DEBUG_MAX_LINES]

    def _debug_run_cd(self, arg: str) -> None:
        """Handle `cd [dir]` in-process so cwd persists between commands."""
        shown = arg.strip()
        if len(shown) >= 2 and shown[0] == shown[-1] and shown[0] in ("'", '"'):
            shown = shown[1:-1]
        if not shown or shown == "~":
            target = Path.home()
        elif shown.startswith("~/"):
            target = Path.home() / shown[2:]
        else:
            target = Path(shown)
        try:
            if not target.is_absolute():
                target = self.debug_cwd / target
            target = target.resolve()
            if not target.is_dir():
                self._debug_log(f"cd: {shown or '~'}: No such directory")
                return
        except OSError as exc:
            self._debug_log(f"cd: {shown or '~'}: {exc}")
            return
        self.debug_cwd = target

    def _run_debug_cmd(self) -> None:
        cmd = self.debug_input.strip()
        if not cmd:
            return
        low = cmd.lower()
        self._debug_log("> " + cmd)
        self.debug_input = ""
        self.debug_scroll = 0  # running a command returns to the live tail
        self.draw()

        if low in ("clear", "cls"):
            with self._debug_lock:
                self.debug_lines = []
            self.draw()
            return
        if low in ("help", "?"):
            self._debug_log("commands: ls | pwd | cd [dir] | cd ~ | ip addr | cat /etc/hostname")
            self._debug_log("ps | df -h | free -m | vcgencmd measure_temp | ping -c 3 8.8.8.8")
            self._debug_log("systemctl status nexus4-touch | uptime | whoami | uname -a")
            self._debug_log("admin: wifi-status | ap-on | ap-off | journal")
            self._debug_log("SHIFT is momentary here (one capital); SYM shows punctuation.")
            self._debug_log("sudo needs a password and is not available here - use the admin commands above or SSH.")
            self._debug_log("Type 'clear' to wipe output; tap EXIT to leave debug.")
            self.draw()
            return

        # Allow-listed admin commands (exact match, before bash -c). These
        # delegate to wifi_manager's existing sudo-wrapper paths; no general
        # sudo is available in the touch console.
        if low == "wifi-status":
            self._debug_log(wifi_manager.mode_summary())
            self.draw()
            return
        if low in ("ap-on", "ap-off"):
            if getattr(self, "_net_busy", False):
                self._debug_log("Wi-Fi busy - wait for the current operation to finish.")
                self.draw()
                return
            fn = wifi_manager.enable_esp_ap if low == "ap-on" else wifi_manager.disconnect_esp

            def admin_work() -> None:
                self._debug_running = getattr(self, "_debug_running", 0) + 1
                try:
                    _ok, msg = fn()
                    self._debug_log(str(msg))
                except Exception as exc:  # noqa: BLE001
                    self._debug_log(f"ERROR: {exc}")
                finally:
                    self._debug_running = max(0, getattr(self, "_debug_running", 1) - 1)

            threading.Thread(target=admin_work, name="debug-admin", daemon=True).start()
            return
        if low == "journal":
            cmd = "journalctl -u nexus4-touch --no-pager -n 40"

        parts = cmd.split(None, 1)
        head = parts[0].lower()
        arg = parts[1] if len(parts) > 1 else ""
        # Honest sudo policy: a `sudo` token ANYWHERE in the line (leading,
        # after ;/&&/|, or as a path) is refused with a clear message,
        # instead of the old first-token-only check that was bypassable.
        sep = low
        for ch in ";|&()<>":
            sep = sep.replace(ch, " ")
        if any(tok == "sudo" or tok.endswith("/sudo") for tok in sep.split()):
            self._debug_log("sudo needs a password and is not available in the touch console.")
            self._debug_log("Use wifi-status | ap-on | ap-off | journal, or SSH for full admin.")
            self.draw()
            return
        if head == "cd":
            self._debug_run_cd(arg)
            self.draw()
            return

        cwd = self.debug_cwd
        if not cwd.is_dir():
            self._debug_log(f"ERROR: working directory no longer exists: {cwd} (use 'cd' to move)")
            self.draw()
            return

        budget = DEBUG_TIMEOUT_LONG if head in ("nmcli", "journalctl") else DEBUG_TIMEOUT_DEFAULT

        def work() -> None:
            self._debug_running = getattr(self, "_debug_running", 0) + 1
            try:
                try:
                    p = subprocess.Popen(
                        ["/bin/bash", "-c", cmd], cwd=str(cwd),
                        stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                        text=True, start_new_session=True)
                    try:
                        out, _ = p.communicate(timeout=budget)
                        text = (out or "").rstrip("\n")
                        if p.returncode != 0:
                            text = (text + "\n" if text else "") + f"[exit {p.returncode}]"
                        elif not text:
                            text = "(exit 0)"
                    except subprocess.TimeoutExpired:
                        try:
                            os.killpg(os.getpgid(p.pid), signal.SIGKILL)
                        except Exception:
                            pass
                        out, _ = p.communicate()
                        text = ((out or "").rstrip("\n") + "\n" if out else "") + "[timeout]"
                except Exception as exc:
                    text = f"ERROR: {exc}"
                # Worker threads only append to the buffer; the main loop redraws.
                self._debug_log(text)
            finally:
                self._debug_running = max(0, getattr(self, "_debug_running", 0) - 1)

        threading.Thread(target=work, name="debug-cmd", daemon=True).start()

    # ------------------------------------------------------------------
    # Input handling
    # ------------------------------------------------------------------

    def tap(self, x: int, y: int) -> None:
        # Reset the cursor blink timer on any tap so the caret reappears.
        self._cursor_t = time.monotonic()
        for bx1, by1, bx2, by2, action, label in self.buttons:
            if bx1 <= x <= bx2 and by1 <= y <= by2:
                if self.screen == "password" and action.startswith("key:"):
                    # Never journal-log password characters.
                    print(f"TAP ({x},{y}) -> key:** [**]", flush=True)
                else:
                    print(f"TAP ({x},{y}) -> {action} [{label}]", flush=True)
                self.pressed = action
                self._pressed_t = time.monotonic()
                self.activate(action)
                return
        print(f"TAP ({x},{y}) -> no button", flush=True)

    def _bg(self, fn, *args: object) -> None:
        def work() -> None:
            try:
                fn(*args)
            except Exception as exc:
                self.net_status = f"Error: {exc}"
                self.net_scanning = False
        threading.Thread(target=work, name="net-action", daemon=True).start()

    def _mark_connected_row(self, ssid: str) -> None:
        """Patch cached scan rows after a successful connect (no rescan)."""
        for r in self.net_rows:
            r["saved"] = "True"
            r["in_use"] = "True" if r.get("ssid") == ssid else "False"

    def _start_scan(self) -> None:
        """Kick off a background Wi-Fi scan (RESCAN / opening the list)."""
        self.net_scanning = True
        self._net_busy = True
        self.net_status = "Scanning Wi-Fi networks..."
        # A fresh scan invalidates the pager position and the card cache.
        self.net_rows = []
        self.net_offset = 0

        def do_scan() -> None:
            try:
                rows = wifi_manager.scan_networks()
                self.net_rows = list(rows)
                self.net_status = (f"{len(rows)} networks found - tap one to connect"
                                   if rows else "No networks found - tap Rescan")
            finally:
                self.net_scanning = False
                self._net_busy = False

        self._bg(do_scan)

    def open_network_screen(self, scan: bool = True) -> None:
        self.screen = "network"
        if scan:
            self.net_scanning = True
            self.net_status = "Scanning Wi-Fi networks..."
        else:
            self.net_status = wifi_manager.mode_summary()
        self._layout()
        self.draw()
        if scan:
            self._start_scan()

    def activate(self, action: str) -> None:
        rover = self.nav.rover

        # ---------- Debug console keyboard / navigation ----------
        if self.screen == "debug":
            if action == "back":
                self.screen = "main"
                self.upper = False
                self.dbg_sym = False
                self._layout()
                self.draw()
                return
            if action.startswith("key:"):
                k = action[4:]
                if k in ("BACKSPACE", "DEL"):
                    self.debug_input = self.debug_input[:-1]
                elif k in ("SPACE", "SPC"):
                    self.debug_input += " "
                elif k in ("ENTER", "ENT"):
                    self._run_debug_cmd()
                    return
                elif k == "TAB":
                    self.debug_input += "    "
                elif k == "SHIFT":
                    self.upper = not self.upper
                    self._layout()
                elif k == "SYM":
                    self.dbg_sym = not self.dbg_sym
                    self._layout()
                elif k in ("CLEAR", "CLR"):
                    self.debug_input = ""
                elif k in ("CLOSE", "EXIT"):
                    self.screen = "main"
                    self.upper = False
                    self.dbg_sym = False
                    self._layout()
                    self.draw()
                    return
                elif k == "▲":
                    self.debug_scroll = min(self._debug_max_scroll(),
                                            getattr(self, "debug_scroll", 0) + 1)
                elif k == "▼":
                    self.debug_scroll = max(0, getattr(self, "debug_scroll", 0) - 1)
                elif k.isalpha():
                    self.debug_input += k.upper() if self.upper else k.lower()
                    if self.upper:
                        # SHIFT is momentary: one capital, then back to lower.
                        self.upper = False
                        self._layout()
                else:
                    self.debug_input += k
                self.draw()
                return

        # ---------- Main / network / password actions ----------
        if action == "power":
            now = time.monotonic()
            if now < getattr(self, "_power_confirm_until", 0):
                self._notice = "POWERING OFF..."
                with self._go_lock:
                    self._go_epoch = getattr(self, "_go_epoch", 0) + 1
                    self.nav.cancel("Powering off")

                def _do_poweroff() -> None:
                    try:
                        subprocess.run(["sudo", "-n", "/usr/bin/systemctl", "poweroff"], timeout=10)
                    except Exception:
                        pass

                threading.Thread(target=_do_poweroff, name="poweroff", daemon=True).start()
            else:
                self._power_confirm_until = now + 5.0
                self._notice = "Tap POWER again within 5s to shut down"
        elif action == "estop":
            # Cancel pending go/drive first, then latch /estop in background:
            # an in-flight start can never clear the latch after this point.
            with self._go_lock:
                self._go_epoch = getattr(self, "_go_epoch", 0) + 1
                self.nav.cancel("EMERGENCY STOP - tap a destination to resume")

            def _do_estop() -> None:
                try:
                    if hasattr(rover, "estop"):
                        rover.estop()
                except Exception:
                    pass

            threading.Thread(target=_do_estop, name="estop", daemon=True).start()
        elif action.startswith("go:"):
            if getattr(self, "_go_pending", False):
                return
            key = action[3:]
            try:
                name = self.cfg["destinations"][key]["name"]
            except Exception:
                name = key
            self._go_seq = getattr(self, "_go_seq", 0) + 1
            go_seq = self._go_seq
            go_epoch = getattr(self, "_go_epoch", 0)
            self._go_pending = True
            try:
                with self.nav._lock:
                    self.nav.status.update(
                        destination=f"{key}. {name}",
                        detail="Checking ESP32...",
                    )
            except Exception:
                try:
                    st = self.nav.status
                    st["destination"] = f"{key}. {name}"
                    st["detail"] = "Checking ESP32..."
                except Exception:
                    pass

            def _go_work() -> None:
                if wifi_manager.is_ap_mode():
                    err_detail = ("ESP32 192.168.50.2 NOT FOUND - "
                                  "check ESP32 on NEXUS-4-PI")
                else:
                    err_detail = ("ESP32 192.168.50.2 NOT FOUND - "
                                  "ESP AP OFF - turn ESP AP ON")
                try:
                    online = self._rover_online(rover)
                    with self._go_lock:
                        if (self._go_epoch != go_epoch
                                or self._go_seq != go_seq):
                            return  # estop/wi-fi switch/power superseded this go
                        if online:
                            self.nav.start(key)
                        else:
                            with self.nav._lock:
                                self.nav.status.update(
                                    state="ERROR",
                                    destination=f"{key}. {name}",
                                    detail=err_detail,
                                )
                except Exception:
                    with self._go_lock:
                        if (self._go_epoch == go_epoch
                                and self._go_seq == go_seq):
                            try:
                                with self.nav._lock:
                                    self.nav.status.update(
                                        state="ERROR",
                                        destination=f"{key}. {name}",
                                        detail=err_detail,
                                    )
                            except Exception:
                                pass
                finally:
                    if self._go_seq == go_seq:
                        self._go_pending = False

            threading.Thread(target=_go_work, name="go-probe", daemon=True).start()
        elif action == "wifi":
            with self._go_lock:
                self._go_epoch = getattr(self, "_go_epoch", 0) + 1
                if self._net_busy:
                    self.draw()
                    return
                try:
                    snap_state = str(self.nav.snapshot().get("state", "")).strip().upper()
                except Exception:
                    snap_state = ""
                if snap_state in ("DRIVING", "BLOCKED", "AVOID"):
                    self.nav.cancel("Switching to LAN Wi-Fi")
            self.open_network_screen(scan=False)
            self.net_scanning = True
            self.net_status = "Scanning Wi-Fi networks..."

            def do_off() -> None:
                try:
                    ok, msg = wifi_manager.disconnect_esp()
                    self.net_status = msg if ok else "Error: " + msg
                    rows = wifi_manager.scan_networks()
                    self.net_rows = list(rows)
                    if ok:
                        self.net_status = "ESP disconnected - SSH ready - tap a network"
                    elif not rows:
                        self.net_status = "Error: " + msg
                finally:
                    self.net_scanning = False
                    self._net_busy = False

            self._net_busy = True
            self._bg(do_off)
        elif action == "debug":
            with self._go_lock:
                self._go_epoch = getattr(self, "_go_epoch", 0) + 1
                try:
                    dbg_state = str(self.nav.snapshot().get("state", "")).strip().upper()
                except Exception:
                    dbg_state = ""
            if dbg_state in ("DRIVING", "BLOCKED", "AVOID"):
                self._notice = "DEBUG blocked - rover driving"
                self.draw()
                return
            self._notice = ""
            self.screen = "debug"
            self.upper = False
            self.dbg_sym = False
            self.debug_input = ""
            with self._debug_lock:
                self.debug_lines = []
            self._layout()
            self._debug_log("NEXUS-4 DEBUG CONSOLE")
            self._debug_log(f"bash -c | 30s timeout | cwd: {self.debug_cwd}")
            self._debug_log(
                "Try: ls, pwd, ip addr, cat /etc/hostname, vcgencmd measure_temp")
            self._debug_log("cwd is kept between commands: cd, cd /tmp, cd ~")
            self._debug_log(
                "SHIFT = uppercase, SYM = punctuation, DEL = backspace, CLR = clear input")
            self._debug_log(
                "Type 'help' for more; 'clear' wipes output. Tap EXIT to return.")
            self._debug_log("")
            self.draw()
        elif action == "rescan":
            if self._net_busy:
                return
            self._start_scan()
        elif action == "ap_on":
            with self._go_lock:
                self._go_epoch = getattr(self, "_go_epoch", 0) + 1
                if self._net_busy:
                    return
                self.nav.cancel("Enabling ESP AP")
            self.net_status = "Starting ESP AP (NEXUS-4-PI)..."

            def do_ap() -> None:
                try:
                    ok, msg = wifi_manager.enable_esp_ap()
                    self.net_status = msg if ok else "Error: " + msg
                finally:
                    self._net_busy = False

            self._net_busy = True
            self._bg(do_ap)
        elif action == "back":
            self.screen = "main"
            self.upper = False
            self.pwd_sym = False
            self.password = ""
            self.pending_ssid = None
            self.net_status = ""
            self._layout()
            self.draw()
        elif action.startswith("net:"):
            if self._net_busy:
                return
            idx = self.net_offset + int(action[4:])
            if idx >= len(self.net_rows):
                return
            net = self.net_rows[idx]
            if _is_true(net.get("saved", False)) or str(net.get("security", "")).upper() == "OPEN":
                self.net_status = f"Connecting to {net['ssid']}..."

                def do_conn() -> None:
                    try:
                        ok, msg = wifi_manager.connect(net["ssid"])
                        if not ok and str(net.get("security", "")).upper() != "OPEN":
                            # Only mutate UI state if the user is still on
                            # the network screen (BACK during connect wins).
                            if self.screen == "network":
                                self.pending_ssid = net["ssid"]
                                self.password = ""
                                self.upper = False
                                self.pwd_sym = False
                                self.screen = "password"
                                self.net_status = f"Saved login failed ({msg}) - password for {net['ssid']}"
                            # No draw/layout here: the main loop redraws and
                            # _draw_impl re-layouts when the screen changes.
                        else:
                            self.net_status = msg if ok else "Error: " + msg
                            if ok:
                                self._mark_connected_row(net["ssid"])
                    finally:
                        self._net_busy = False

                self._net_busy = True
                self._bg(do_conn)
            else:
                self.pending_ssid = net["ssid"]
                self.password = ""
                self.upper = False
                self.pwd_sym = False
                self.screen = "password"
                self.net_status = f"Enter password for {net['ssid']}"
                self._layout()
                self.draw()
        elif action == "net_page":
            if self._net_busy:
                return
            total = len(self.net_rows)
            page = 6
            if total <= page or self.net_offset + page >= total:
                self.net_offset = 0
            else:
                self.net_offset += page
        elif action.startswith("key:"):
            k = action[4:]
            if k == "CLEAR":
                self.password = ""
            elif k == "DEL":
                self.password = self.password[:-1]
            elif k == "SHIFT":
                self.upper = not self.upper
                self._layout()
            elif k == "SYM":
                self.pwd_sym = not self.pwd_sym
                self._layout()
            elif k in ("SPACE", "SPC"):
                self.password += " "
            elif k in ("OK", "CONNECT"):
                ssid = self.pending_ssid or ""
                pwd = self.password
                if not pwd:
                    self.net_status = f"Enter a password for {ssid}"
                elif self._net_busy:
                    self.net_status = "Wi-Fi busy - please wait"
                else:
                    self.net_status = f"Connecting to {ssid}..."

                    def do_conn() -> None:
                        try:
                            ok, msg = wifi_manager.connect(ssid, pwd or None)
                            self.net_status = msg if ok else "Error: " + msg
                            if ok:
                                self._mark_connected_row(ssid)
                                self.password = ""
                                self.pending_ssid = None
                                self.pwd_sym = False
                                # Only switch if the user is still on the
                                # password screen (BACK during connect wins).
                                if self.screen == "password":
                                    self.screen = "network"
                        finally:
                            self._net_busy = False

                    self._net_busy = True
                    self._bg(do_conn)
            elif k.isalpha():
                self.password += k.upper() if self.upper else k.lower()
                if self.upper:
                    # SHIFT is momentary here too (one capital, like DEBUG).
                    self.upper = False
                    self._layout()
            else:
                self.password += k
            self.draw()


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main() -> None:
    ap = argparse.ArgumentParser(description="NEXUS-4 direct framebuffer touchscreen menu (Pi OS Lite)")
    ap.add_argument("--simulate", action="store_true", help="use synthetic LiDAR/rover + in-memory display")
    ap.add_argument("--host", default=DEFAULT_ESP_IP)
    ap.add_argument("--lidar-port", default=None)
    ap.add_argument("--fb", default="/dev/fb0")
    ap.add_argument("--touch", default=None, help="evdev touch device (auto-detected)")
    ap.add_argument("--invert-x", action="store_true")
    ap.add_argument("--invert-y", action="store_true")
    ap.add_argument("--swap-xy", action="store_true")
    ap.add_argument("--preview", default=None, help="save a PPM snapshot of the first frame")
    ap.add_argument("--click", default=None, help="simulate a tap at X,Y (with --simulate)")
    ap.add_argument("--once", action="store_true", help="draw one frame and exit (with --preview)")
    args = ap.parse_args()

    cfg = load_config()
    if args.simulate:
        hw = SimHardware(cfg)
        rover, lidar = hw, hw
        fb: Framebuffer = FakeFramebuffer()
        touch = None
    else:
        rover = WifiRover(host=args.host)
        threading.Thread(target=rover.probe, name="esp-probe", daemon=True).start()
        port = args.lidar_port or find_lidar_port()
        try:
            if port is None:
                raise RuntimeError("no LiDAR adapter found (ESP32-only USB serial is not a LiDAR)")
            lidar = open_lidar(port)
        except Exception as exc:
            print(f"WARNING: RPLidar C1 not ready on {port} ({exc}); showing menu without scans")
            lidar = NullLidar()
        fb = Framebuffer(args.fb)
        tp = args.touch or find_touchscreen()
        if not tp:
            raise SystemExit("No touchscreen found in /proc/bus/input/devices. "
                             "Pass --touch /dev/input/eventN or use --simulate.")
        touch = TouchReader(tp, fb.width, fb.height, args.invert_x, args.invert_y, args.swap_xy)
        touch.start()

    nav = TourNavigator(cfg, rover, lidar)
    menu = TouchMenu(fb, cfg, nav, args.preview)
    if args.click:
        cx, cy = (int(v) for v in args.click.split(","))
        menu.tap(cx, cy)
    if args.once:
        menu.draw()
        nav.cancel()
        return

    try:
        while True:
            if touch:
                try:
                    while True:
                        menu.tap(*touch.events.get_nowait())
                except queue.Empty:
                    pass
            menu.draw()
            time.sleep(0.2)
    except KeyboardInterrupt:
        pass
    finally:
        nav.cancel("Shutting down")
        if touch:
            touch.close()
        try:
            lidar.stop()
        except Exception:
            pass
        rover.close()
        fb.close()


if __name__ == "__main__":
    main()
