#!/usr/bin/env python3
"""Behaviour tests for the NEXUS-4 touchscreen UI (touch_fb.py).

Runs headless on macOS/Linux with FakeFramebuffer + SimHardware: no /dev/fb0,
no touchscreen and no Pi hardware needed.  Run with:
    python3 test_touch_fb.py
"""

from __future__ import annotations

import math
import struct
import threading
import time
import unittest
from pathlib import Path
from unittest import mock

import touch_fb as t
import wifi_manager
from nav_core import LidarScan
from tour_gui import SimHardware, TourNavigator, load_config


# ---------------------------------------------------------------------------
# Test doubles / helpers
# ---------------------------------------------------------------------------

class RecordingFB(t.FakeFramebuffer):
    """FakeFramebuffer that records every text render call."""

    def __init__(self, width: int = 1024, height: int = 600):
        super().__init__(width, height)
        self.glyphs: list[tuple[int, int, str, int, tuple[int, int, int]]] = []
        self.raws: list[tuple[int, int, str, int, tuple[int, int, int], int | None]] = []
        self.plains: list[tuple[int, int, str, int, tuple[int, int, int], int | None]] = []

    def clear_log(self) -> None:
        self.glyphs.clear()
        self.raws.clear()
        self.plains.clear()

    def _draw_glyphs(self, cx, y, text, scale, color):
        self.glyphs.append((cx, y, text, scale, tuple(color)))
        return super()._draw_glyphs(cx, y, text, scale, color)

    def text(self, x, y, text, scale, color, max_width=None):
        self.plains.append((x, y, text, scale, tuple(color), max_width))
        return super().text(x, y, text, scale, color, max_width)

    def text_raw(self, x, y, text, scale, color, max_width=None):
        self.raws.append((x, y, text, scale, tuple(color), max_width))
        return super().text_raw(x, y, text, scale, color, max_width)


def pix(fb: RecordingFB, x: int, y: int) -> tuple[int, int, int]:
    off = y * fb.stride + x * 4
    v = struct.unpack_from("<I", fb.buf, off)[0]
    return ((v >> 16) & 255, (v >> 8) & 255, v & 255)


def wait_until(pred, timeout: float = 4.0) -> bool:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return True
        time.sleep(0.01)
    return False


def row(ssid: str, signal: str = "80", security: str = "WPA2",
        saved: str = "False", in_use: str = "False", chan: str = "6") -> dict:
    return {"ssid": ssid, "signal": signal, "security": security,
            "saved": saved, "in_use": in_use, "chan": chan}


def btn(menu: t.TouchMenu, action: str):
    for b in menu.buttons:
        if b[4] == action:
            return b
    raise AssertionError(f"button {action!r} not found; have {[b[4] for b in menu.buttons]}")


def tap_btn(menu: t.TouchMenu, action: str) -> None:
    bx1, by1, bx2, by2, _a, _l = btn(menu, action)
    menu.tap((bx1 + bx2) // 2, (by1 + by2) // 2)


def footer_raws(menu: t.TouchMenu, fb: RecordingFB):
    return [r for r in fb.raws if r[1] >= menu.footer[1] - 2]


def btn_calls(menu: t.TouchMenu):
    """Wrap menu.draw_button and return (calls, restore)."""
    calls: list[tuple] = []
    orig = menu.draw_button

    def rec(bx1, by1, bx2, by2, label, bg=t.WHITE, fg=t.WHITE, scale=2,
            radius=12, action="", rim=None):
        calls.append({"rect": (bx1, by1, bx2, by2), "label": label, "bg": bg,
                      "fg": fg, "scale": scale, "radius": radius,
                      "action": action, "rim": rim})
        return orig(bx1, by1, bx2, by2, label, bg=bg, fg=fg, scale=scale,
                    radius=radius, action=action, rim=rim)

    menu.draw_button = rec
    return calls, lambda: setattr(menu, "draw_button", orig)


class MenuTestCase(unittest.TestCase):
    _PATCH_NAMES = ("is_ap_mode", "mode_summary", "scan_networks", "connect",
                    "enable_esp_ap", "disconnect_esp")

    def setUp(self):
        self._orig = {n: getattr(wifi_manager, n) for n in self._PATCH_NAMES}
        self._menus: list[t.TouchMenu] = []
        self.patch_wifi(
            is_ap_mode=lambda: False,
            mode_summary=lambda: "CLIENT MODE TestNet (SSH ON LAN)",
        )

    def tearDown(self):
        for m in self._menus:
            try:
                m.nav.cancel()
            except Exception:
                pass
        for n, fn in self._orig.items():
            setattr(wifi_manager, n, fn)

    def patch_wifi(self, **kw):
        for k, v in kw.items():
            setattr(wifi_manager, k, v)

    def make_menu(self, width: int = 1024, height: int = 600,
                  ap: bool = False) -> tuple[t.TouchMenu, TourNavigator, RecordingFB]:
        self.patch_wifi(is_ap_mode=lambda: ap)
        if ap:
            self.patch_wifi(mode_summary=lambda: "ESP AP ACTIVE  NEXUS-4-PI (SSH: 192.168.50.1)")
        else:
            self.patch_wifi(mode_summary=lambda: "CLIENT MODE  TestNet  (SSH ON LAN)")
        fb = RecordingFB(width, height)
        cfg = load_config()
        hw = SimHardware(cfg)
        nav = TourNavigator(cfg, hw, hw)
        menu = t.TouchMenu(fb, cfg, nav)
        self._menus.append(menu)
        return menu, nav, fb


# ---------------------------------------------------------------------------
# Phase 1: terminal hardening
# ---------------------------------------------------------------------------

class TerminalHardeningTests(MenuTestCase):
    def test_font_has_backtick_and_symbol_glyphs(self):
        for ch in ("`", "▲", "▼", "‹", "›"):
            self.assertIn(ch, t.FONT, f"missing glyph {ch!r}")
            self.assertEqual(len(t.FONT[ch]), 7)
            self.assertTrue(all(len(r) == 5 for r in t.FONT[ch]))

    def test_uppercase_cd_and_sudo_are_intercepted(self):
        menu, _nav, _fb = self.make_menu()
        menu.activate("debug")
        menu.debug_input = "CD /tmp"
        menu.activate("key:ENT")
        # resolve(): macOS /tmp is a symlink to /private/tmp; Linux Pi is not.
        self.assertEqual(menu.debug_cwd, Path("/tmp").resolve())
        n_before = len(menu.debug_lines)
        menu.debug_input = "SUDO rm -rf /"
        menu.activate("key:ENT")
        self.assertIn("sudo needs a password", " ".join(menu.debug_lines[n_before:]).lower())
        self.assertFalse(any("rm -rf" in ln and "sudo needs" not in ln.lower() and not ln.startswith(">")
                             for ln in menu.debug_lines[n_before:]))

    def test_debug_exit_resets_upper_and_sym(self):
        menu, _nav, _fb = self.make_menu()
        menu.activate("debug")
        menu.upper = True
        menu.dbg_sym = True
        menu.activate("key:EXIT")
        self.assertEqual(menu.screen, "main")
        self.assertFalse(menu.upper)
        self.assertFalse(menu.dbg_sym)

    def test_debug_back_resets_upper_and_sym(self):
        menu, _nav, _fb = self.make_menu()
        menu.activate("debug")
        menu.upper = True
        menu.dbg_sym = True
        menu.activate("back")
        self.assertEqual(menu.screen, "main")
        self.assertFalse(menu.upper)
        self.assertFalse(menu.dbg_sym)

    def test_password_back_resets_upper(self):
        menu, _nav, _fb = self.make_menu()
        menu.screen = "password"
        menu.pending_ssid = "Campus"
        menu.password = "abc"
        menu.upper = True
        menu.activate("back")
        self.assertEqual(menu.screen, "main")
        self.assertFalse(menu.upper)

    def test_terminal_keeps_case_when_typing_and_running(self):
        menu, _nav, _fb = self.make_menu()
        menu.activate("debug")
        # Phone-keyboard model: SHIFT state sets case; toggle SHIFT for capitals.
        for ch in "echo MiXeD":
            if ch.isupper():
                menu.activate("key:SHIFT")
                menu.activate("key:" + ch.lower())
            elif ch == " ":
                menu.activate("key:SPACE")
            else:
                menu.activate("key:" + ch)
        self.assertEqual(menu.debug_input, "echo MiXeD")
        menu.activate("key:ENT")
        self.assertTrue(wait_until(lambda: any(ln == "MiXeD" for ln in menu.debug_lines)))
        self.assertIn("> echo MiXeD", menu.debug_lines)

    def test_debug_keys_are_lowercase_by_default_and_shift_uppercases(self):
        menu, _nav, _fb = self.make_menu()
        menu.activate("debug")
        labels = [b[5] for b in menu.buttons if b[4].startswith("key:")]
        self.assertIn("a", labels)
        self.assertNotIn("A", labels)
        menu.activate("key:a")
        self.assertEqual(menu.debug_input, "a")
        menu.activate("key:SHIFT")
        menu.activate("key:a")
        self.assertEqual(menu.debug_input, "aA")


# ---------------------------------------------------------------------------
# Phase 2: P0/P1 UI fixes
# ---------------------------------------------------------------------------

class Phase2UITests(MenuTestCase):
    def test_fb_text_truncates_with_ellipsis_not_single_dot(self):
        fb = RecordingFB()
        fb.text(0, 0, "ABCDEFGHIJ", 2, t.WHITE, max_width=60)
        rendered = fb.glyphs[-1][2]
        self.assertTrue(rendered.endswith("..."), rendered)
        self.assertLessEqual(t.text_width(rendered, 2), 60)

    def test_fit_text_helper(self):
        s = t.fit_text("A very long status line that will not fit", 2, 120)
        self.assertTrue(s.endswith("..."))
        self.assertLessEqual(t.text_width(s, 2), 120)

    def test_status_line_uppercases_state_token(self):
        menu, nav, fb = self.make_menu()
        nav.status.update(state="error", destination="1. Library",
                          detail="ESP32 192.168.50.2 NOT FOUND")
        fb.clear_log()
        menu.draw()
        texts = [r[2] for r in fb.raws]
        line = next((x for x in texts if "Library" in x and "NOT FOUND" in x), None)
        self.assertIsNotNone(line, texts)
        self.assertTrue(line.startswith("ERROR "), line)

    def test_info_panel_not_connected_is_error_colour(self):
        menu, _nav, fb = self.make_menu()
        fb.clear_log()
        menu.draw_info_panel("ESP32 not connected")
        self.assertEqual(fb.raws[-1][4], t.ERR)
        fb.clear_log()
        menu.draw_info_panel("Connected to NEXUS-4-PI")
        self.assertEqual(fb.raws[-1][4], t.GREEN)

    def test_header_buttons_uniform_scale_and_estop_widest(self):
        menu, _nav, fb = self.make_menu()
        calls, restore = btn_calls(menu)
        try:
            fb.clear_log()
            menu.draw()
        finally:
            restore()
        hdr = {c["action"]: c for c in calls if c["action"] in ("wifi", "debug", "estop")}
        self.assertEqual(set(hdr), {"wifi", "debug", "estop"})
        self.assertEqual(len({c["scale"] for c in hdr.values()}), 1,
                         {k: v["scale"] for k, v in hdr.items()})
        w = {k: v["rect"][2] - v["rect"][0] for k, v in hdr.items()}
        self.assertGreater(w["estop"], w["debug"])
        self.assertGreater(w["estop"], w["wifi"])

    def test_estop_latched_shows_stopped_style_and_rim(self):
        menu, nav, fb = self.make_menu()
        calls, restore = btn_calls(menu)
        try:
            nav.status.update(detail="EMERGENCY STOP - tap a destination to resume")
            fb.clear_log()
            menu.draw()
        finally:
            restore()
        est = next(c for c in calls if c["action"] == "estop")
        self.assertEqual(est["label"], "STOPPED")
        self.assertEqual(est["bg"], t.RED_LATCH)
        self.assertEqual(est["rim"], t.WHITE)

    def test_estop_unlatched_is_red(self):
        menu, _nav, fb = self.make_menu()
        calls, restore = btn_calls(menu)
        try:
            fb.clear_log()
            menu.draw()
        finally:
            restore()
        est = next(c for c in calls if c["action"] == "estop")
        self.assertEqual(est["label"], "E-STOP")
        self.assertEqual(est["bg"], t.RED)

    def test_debug_has_red_estop_header_button(self):
        menu, nav, fb = self.make_menu()
        menu.activate("debug")
        calls, restore = btn_calls(menu)
        try:
            fb.clear_log()
            menu.draw()
        finally:
            restore()
        hdr = {c["action"]: c for c in calls if c["action"] in ("back", "estop")}
        self.assertEqual(set(hdr), {"back", "estop"})
        self.assertEqual(hdr["estop"]["bg"], t.RED)
        self.assertEqual(hdr["back"]["bg"], (36, 50, 74))
        nav.status.update(detail="EMERGENCY STOP - tap a destination to resume")
        calls2, restore2 = btn_calls(menu)
        try:
            menu.draw()
        finally:
            restore2()
        est = next(c for c in calls2 if c["action"] == "estop")
        self.assertEqual(est["label"], "STOPPED")
        self.assertEqual(est["bg"], t.RED_LATCH)
        self.assertEqual(est["rim"], t.WHITE)

    def test_pressed_clears_on_debug_screen(self):
        menu, _nav, fb = self.make_menu()
        menu.activate("debug")
        menu.draw()
        k = next(b for b in menu.buttons if b[4].startswith("key:"))
        menu.tap((k[0] + k[2]) // 2, (k[1] + k[3]) // 2)
        self.assertIsNotNone(menu.pressed)
        menu._pressed_t = time.monotonic() - 1.0
        menu.draw()
        self.assertIsNone(menu.pressed)

    def test_tap_resets_cursor_blink_timer(self):
        menu, _nav, _fb = self.make_menu()
        menu._cursor_t = 0.0
        menu.tap(2, 2)  # dead corner, no button
        self.assertLess(abs(menu._cursor_t - time.monotonic()), 0.5)

    def test_sym_key_is_highlighted_when_active(self):
        menu, _nav, fb = self.make_menu()
        menu.activate("debug")
        fb.clear_log()
        menu.draw()
        b = btn(menu, "key:SYM")
        cy = (b[1] + b[3]) // 2
        self.assertEqual(pix(fb, b[0] + 4, cy), (36, 50, 74))
        menu.activate("key:SYM")
        fb.clear_log()
        menu.draw()
        b = btn(menu, "key:SYM")
        self.assertEqual(pix(fb, b[0] + 4, cy), t.BLUE)
        self.assertIn("!@#", "".join(lbl for bb in menu.buttons for lbl in [bb[5]]))
        self.assertIn(")", [bb[5] for bb in menu.buttons])

    def test_password_connect_empty_is_blocked(self):
        conn_calls = []

        def fake_connect(ssid, pwd=None):
            conn_calls.append((ssid, pwd))
            return True, "Connected to " + ssid

        self.patch_wifi(connect=fake_connect)
        menu, _nav, fb = self.make_menu()
        menu.screen = "password"
        menu.pending_ssid = "CampusWiFi"
        menu.password = ""
        menu.net_status = "Enter password for CampusWiFi"
        menu._layout()
        menu.activate("key:OK")
        time.sleep(0.1)
        self.assertEqual(conn_calls, [])
        self.assertIn("password", menu.net_status.lower())
        menu.password = "secret"
        menu.activate("key:OK")
        self.assertTrue(wait_until(lambda: len(conn_calls) == 1))
        self.assertEqual(conn_calls[0], ("CampusWiFi", "secret"))
        self.assertTrue(wait_until(lambda: not menu._net_busy))

    def test_password_cursor_stays_inside_box_when_overflowing(self):
        menu, _nav, fb = self.make_menu()
        menu.screen = "password"
        menu.pending_ssid = "CampusWiFi"
        menu.password = "x" * 80
        menu._layout()
        menu._cursor_t = time.monotonic() - 0.1
        fb.clear_log()
        menu.draw()
        px1, py1, px2, py2 = menu.pwd_box
        cyan = [(x, y) for x in range(px1, px2) for y in range(py1, py2)
                if pix(fb, x, y) == t.CYAN]
        self.assertTrue(cyan, "blinking cursor not drawn inside password box")
        max_x = max(x for x, _ in cyan)
        self.assertLessEqual(max_x, px2 - 8)

    def test_network_footer_scale_two(self):
        menu, _nav, fb = self.make_menu()
        menu.screen = "network"
        menu.net_rows = [row("HomeNet")]
        menu.net_offset = 0
        menu.net_status = "1 networks found - tap one to connect"
        menu._layout()
        fb.clear_log()
        menu.draw()
        foot = footer_raws(menu, fb)
        self.assertTrue(foot)
        self.assertTrue(any(r[3] == 2 for r in foot), foot)

    def test_password_footer_has_no_stars_duplicate(self):
        menu, _nav, fb = self.make_menu()
        menu.screen = "password"
        menu.pending_ssid = "CampusWiFi"
        menu.password = "Secret123"
        menu._layout()
        fb.clear_log()
        menu.draw()
        foot = footer_raws(menu, fb)
        self.assertTrue(foot)
        text_all = " ".join(r[2] for r in foot)
        self.assertNotIn("*", text_all)

    def test_status_dot_not_green_in_client_mode(self):
        menu, _nav, fb = self.make_menu(ap=False)
        menu._esp_health = None
        fb.clear_log()
        menu.draw()
        x1, y1, x2, y2 = menu.status_box
        cx, cy = x1 + 16, (y1 + y2) // 2
        self.assertNotEqual(pix(fb, cx, cy), t.GREEN)
        self.patch_wifi(is_ap_mode=lambda: True)
        fb.clear_log()
        menu.draw()
        self.assertEqual(pix(fb, cx, cy), t.CYAN)
        menu._esp_health = {"ok": True, "s": "RUN", "rssi": -50, "wifi": "STA"}
        fb.clear_log()
        menu.draw()
        self.assertEqual(pix(fb, cx, cy), t.GREEN)

    def test_go_not_found_state_uppercase_and_reason(self):
        menu, nav, _fb = self.make_menu(ap=False)
        menu._rover_online = lambda rover: False
        menu.activate("go:1")
        self.assertTrue(wait_until(lambda: str(nav.snapshot().get("state")).upper() == "ERROR"
                                   and not menu._go_pending))
        snap = nav.status
        self.assertEqual(snap["state"], "ERROR")
        detail_off = snap["detail"]
        self.assertIn("ESP AP", detail_off)
        self.assertIn("OFF", detail_off)

        menu2, nav2, _fb2 = self.make_menu(ap=True)
        menu2._rover_online = lambda rover: False
        menu2.activate("go:1")
        self.assertTrue(wait_until(lambda: str(nav2.snapshot().get("state")).upper() == "ERROR"
                                   and not menu2._go_pending))
        detail_on = nav2.status["detail"]
        self.assertEqual(nav2.status["state"], "ERROR")
        self.assertIn("NOT FOUND", detail_on)
        self.assertIn("NEXUS-4-PI", detail_on)

    def test_debug_blocked_while_driving_with_notice(self):
        menu, nav, fb = self.make_menu()
        nav.status.update(state="DRIVING", detail="Clear path", destination="1. Library")
        menu.activate("debug")
        self.assertEqual(menu.screen, "main")
        self.assertIn("DEBUG", menu._notice)
        self.assertIn("driving", menu._notice.lower())
        fb.clear_log()
        menu.draw()
        foot = footer_raws(menu, fb)
        hit = [r for r in foot if menu._notice in r[2]]
        self.assertTrue(hit, foot)
        self.assertEqual(hit[0][4], t.YELLOW)

    def test_debug_auto_closes_if_driving_starts(self):
        menu, nav, _fb = self.make_menu()
        menu.activate("debug")
        self.assertEqual(menu.screen, "debug")
        nav.status.update(state="DRIVING", detail="Clear path", destination="1. Library")
        menu.draw()
        self.assertEqual(menu.screen, "main")
        self.assertIn("DEBUG", menu._notice)

    def test_debug_footer_uses_ellipsis_for_long_cwd(self):
        menu, _nav, fb = self.make_menu()
        menu.activate("debug")
        menu.debug_cwd = Path("/" + "a" * 120)
        fb.clear_log()
        menu.draw()
        foot = footer_raws(menu, fb)
        self.assertTrue(foot)
        self.assertTrue(any(r[2].endswith("...") for r in foot), foot)

    def test_esp_footer_shows_wifi_mode_faults_age(self):
        menu, _nav, _fb = self.make_menu(ap=False)
        menu._esp_health = {"ok": True, "s": "RUN", "wifi": "STA", "rssi": -58,
                            "faults": 2, "age": 1500, "hz": 6.6}
        text = menu._esp_footer_text({})
        self.assertIn("ESP RUN", text)
        self.assertIn("STA", text)
        self.assertIn("FAULTS 2", text)
        self.assertIn("RSSI -58dBm", text)
        self.assertIn("AGE 1.5s", text)
        menu._esp_health = {"ok": True, "s": "RUN", "wifi": "AP", "rssi": -40,
                            "faults": 0, "age": 120}
        text2 = menu._esp_footer_text({})
        self.assertIn("AP", text2)
        self.assertNotIn("FAULTS", text2)
        self.assertNotIn("AGE", text2)


# ---------------------------------------------------------------------------
# Phase 3: network card polish + pager + busy guards
# ---------------------------------------------------------------------------

class NetworkPhase3Tests(MenuTestCase):
    def _network_menu(self, rows):
        menu, nav, fb = self.make_menu()
        menu.screen = "network"
        menu.net_rows = rows
        menu.net_offset = 0
        menu._layout()
        return menu, nav, fb

    def test_net_card_icon_column_stable_across_signal_widths(self):
        rows = [row("NetA", signal="5"), row("NetB", signal="50"), row("NetC", signal="100")]
        menu, _nav, fb = self._network_menu(rows)
        icon_calls = []
        orig = t.draw_wifi_icon

        def rec(fb_, cx, cy, bars, color, *a, **k):
            icon_calls.append((cx, cy, bars, tuple(color)))
            return orig(fb_, cx, cy, bars, color, *a, **k)

        t.draw_wifi_icon = rec
        try:
            fb.clear_log()
            menu.draw()
        finally:
            t.draw_wifi_icon = orig
        self.assertEqual(len(icon_calls), 3)
        self.assertEqual(len({c[0] for c in icon_calls}), 1, icon_calls)
        self.assertEqual(icon_calls[0][3], t._tier_color(1))
        pcts = [(r[0], r[2], r[3]) for r in fb.raws if r[2] in ("5%", "50%", "100%")]
        self.assertEqual(len(pcts), 3, fb.raws)
        right_edges = {x + t.text_width(txt, sc) for x, txt, sc in pcts}
        self.assertEqual(len(right_edges), 1, pcts)

    def test_net_card_in_use_weak_signal_icon_uses_tier_not_green(self):
        rows = [row("Weak", signal="10", saved="True", in_use="True")]
        menu, _nav, fb = self._network_menu(rows)
        icon_calls = []
        orig = t.draw_wifi_icon

        def rec(fb_, cx, cy, bars, color, *a, **k):
            icon_calls.append((bars, tuple(color)))
            return orig(fb_, cx, cy, bars, color, *a, **k)

        t.draw_wifi_icon = rec
        try:
            fb.clear_log()
            menu.draw()
        finally:
            t.draw_wifi_icon = orig
        self.assertEqual(icon_calls[0][1], t._tier_color(1))
        self.assertNotEqual(icon_calls[0][1], t.GREEN)

    def test_net_card_in_use_subline_drops_duplicate_connected(self):
        rows = [row("HomeNet", signal="88", saved="True", in_use="True", chan="6")]
        menu, _nav, fb = self._network_menu(rows)
        fb.clear_log()
        menu.draw()
        connected_hits = [r[2] for r in fb.raws if "CONNECTED" in r[2].upper()]
        self.assertEqual(len(connected_hits), 1, connected_hits)
        joined = " ".join(r[2] for r in fb.raws)
        self.assertIn("SAVED", joined)
        self.assertIn("WPA2", joined)
        self.assertIn("CH 6", joined)

    def test_net_card_pressed_uses_row_index_with_duplicate_dicts(self):
        dup = row("DupNet", security="OPEN")
        rows = [dict(dup), dict(dup)]
        menu, _nav, fb = self._network_menu(rows)
        menu.pressed = "net:1"
        menu._pressed_t = time.monotonic()
        fb.clear_log()
        menu.draw()
        b0 = btn(menu, "net:0")
        b1 = btn(menu, "net:1")
        p0 = pix(fb, b0[0] + 10, (b0[1] + b0[3]) // 2)
        p1 = pix(fb, b1[0] + 10, (b1[1] + b1[3]) // 2)
        self.assertEqual(p0, t.PANEL)
        self.assertEqual(p1, t.dim_color(t.PANEL, 18))

    def test_network_pager_reaches_all_rows(self):
        rows = [row(f"Net{i:02d}", signal=str(10 + i)) for i in range(14)]
        menu, _nav, fb = self._network_menu(rows)
        shown = []
        orig = menu._draw_net_card

        def rec(bx1, by1, bx2, by2, n, radius, row_idx=-1):
            shown.append((n["ssid"], row_idx))
            return orig(bx1, by1, bx2, by2, n, radius, row_idx)

        menu._draw_net_card = rec
        fb.clear_log()
        menu.draw()
        self.assertEqual(shown, [(f"Net{i:02d}", i) for i in range(6)])
        label0 = " ".join(p[2] for p in fb.plains)
        self.assertIn("MORE", label0)
        self.assertIn("1-6", label0)
        self.assertIn("OF 14", label0)

        tap_btn(menu, "net_page")
        self.assertEqual(menu.net_offset, 6)
        shown.clear()
        fb.clear_log()
        menu.draw()
        self.assertEqual(shown, [(f"Net{i:02d}", i) for i in range(6, 12)])
        label1 = " ".join(p[2] for p in fb.plains)
        self.assertIn("MORE", label1)
        self.assertIn("7-12", label1)

        tap_btn(menu, "net_page")
        self.assertEqual(menu.net_offset, 12)
        shown.clear()
        fb.clear_log()
        menu.draw()
        self.assertEqual(shown, [("Net12", 12), ("Net13", 13)])
        label2 = " ".join(p[2] for p in fb.plains)
        self.assertIn("TOP", label2)
        self.assertIn("13-14", label2)

        tap_btn(menu, "net_page")
        self.assertEqual(menu.net_offset, 0)
        shown.clear()
        menu.draw()
        self.assertEqual(shown, [(f"Net{i:02d}", i) for i in range(6)])

    def test_network_pager_hidden_with_six_or_fewer_rows(self):
        rows = [row(f"Net{i}") for i in range(3)]
        menu, _nav, fb = self._network_menu(rows)
        shown = []
        orig = menu._draw_net_card

        def rec(bx1, by1, bx2, by2, n, radius, row_idx=-1):
            shown.append(n["ssid"])
            return orig(bx1, by1, bx2, by2, n, radius, row_idx)

        menu._draw_net_card = rec
        fb.clear_log()
        menu.draw()
        self.assertEqual(len(shown), 3)
        self.assertNotIn("MORE", " ".join(p[2] for p in fb.plains))
        tap_btn(menu, "net_page")
        self.assertEqual(menu.net_offset, 0)

    def test_start_scan_clears_rows_and_busy_blocks_actions(self):
        gate = threading.Event()
        started = threading.Event()
        scan_calls = []
        ap_calls = []
        rows12 = [row(f"R{i:02d}") for i in range(12)]

        def fake_scan():
            scan_calls.append(1)
            started.set()
            gate.wait(3)
            return list(rows12)

        def fake_ap():
            ap_calls.append(1)
            return True, "starting"

        self.patch_wifi(scan_networks=fake_scan, enable_esp_ap=fake_ap)
        menu, _nav, fb = self.make_menu()
        menu.open_network_screen(scan=False)
        menu.net_rows = [row("Old")]
        menu.net_offset = 6
        menu._layout()
        menu._start_scan()
        self.assertEqual(menu.net_rows, [])
        self.assertEqual(getattr(menu, "net_offset", None), 0)
        self.assertTrue(getattr(menu, "_net_busy", False))
        self.assertTrue(menu.net_scanning)
        self.assertTrue(started.wait(2))
        menu.activate("rescan")
        menu.activate("ap_on")
        menu.activate("net:0")
        menu.activate("net_page")
        time.sleep(0.05)
        self.assertEqual(len(scan_calls), 1)
        self.assertEqual(ap_calls, [])
        calls, restore = btn_calls(menu)
        try:
            fb.clear_log()
            menu.draw()
        finally:
            restore()
        res = next(c for c in calls if c["action"] == "rescan")
        apb = next(c for c in calls if c["action"] == "ap_on")
        self.assertEqual(res["bg"], t.dim_color(t.BLUE))
        self.assertEqual(apb["bg"], t.dim_color(t.BLUE))
        gate.set()
        self.assertTrue(wait_until(lambda: not menu.net_scanning and not menu._net_busy))
        self.assertEqual(len(menu.net_rows), 12)

    def test_open_network_screen_keeps_all_scanned_rows(self):
        self.patch_wifi(scan_networks=lambda: [row(f"N{i}") for i in range(12)])
        menu, _nav, _fb = self.make_menu()
        menu.open_network_screen(scan=True)
        self.assertTrue(wait_until(lambda: not menu.net_scanning))
        self.assertTrue(wait_until(lambda: not menu._net_busy))
        self.assertEqual(len(menu.net_rows), 12)

    def test_ap_on_busy_guard(self):
        gate = threading.Event()
        started = threading.Event()
        ap_calls = []

        def fake_ap():
            ap_calls.append(1)
            started.set()
            gate.wait(3)
            return True, "ESP AP starting (NEXUS-4-PI)"

        self.patch_wifi(enable_esp_ap=fake_ap)
        menu, _nav, _fb = self.make_menu()
        menu.open_network_screen(scan=False)
        menu.activate("ap_on")
        self.assertTrue(started.wait(2))
        menu.activate("ap_on")
        time.sleep(0.05)
        self.assertEqual(len(ap_calls), 1)
        self.assertTrue(menu._net_busy)
        gate.set()
        self.assertTrue(wait_until(lambda: not menu._net_busy))


# ---------------------------------------------------------------------------
# Phase 4: DEBUG depth
# ---------------------------------------------------------------------------

class DebugPhase4Tests(MenuTestCase):
    def test_debug_console_is_denser_at_least_nine_lines(self):
        menu, _nav, fb = self.make_menu()
        menu.activate("debug")
        menu.debug_lines[:] = [f"line {i}" for i in range(30)]
        fb.clear_log()
        menu.draw()
        panel = [r for r in fb.raws if menu.dbg_out[1] <= r[1] <= menu.dbg_out[3]]
        self.assertGreaterEqual(len(panel), 9, [r[2] for r in panel])
        self.assertEqual(panel[-1][2], "line 29")

    def test_debug_scroll_keys_scroll_and_reset(self):
        menu, _nav, fb = self.make_menu()
        menu.activate("debug")
        actions = [b[4] for b in menu.buttons]
        self.assertIn("key:▲", actions)
        self.assertIn("key:▼", actions)
        menu.debug_lines[:] = [f"line {i}" for i in range(40)]
        menu.debug_scroll = 0

        def shown():
            fb.clear_log()
            menu.draw()
            return [r[2] for r in fb.raws if menu.dbg_out[1] <= r[1] <= menu.dbg_out[3]]

        tail = shown()
        self.assertEqual(tail[-1], "line 39")
        self.assertNotIn("line 0", tail)
        menu.activate("key:▲")
        up1 = shown()
        self.assertGreater(menu.debug_scroll, 0)
        self.assertNotIn("line 39", up1)
        self.assertLess(int(up1[-1].split()[1]), 39)
        self.assertEqual(len(up1), len(tail))
        for _ in range(40):
            menu.activate("key:▲")
        top = shown()
        self.assertIn("line 0", top)
        sc_at_top = menu.debug_scroll
        menu.activate("key:▲")
        self.assertEqual(menu.debug_scroll, sc_at_top)
        fb.clear_log()
        menu.draw()
        foot = " ".join(r[2] for r in footer_raws(menu, fb))
        self.assertIn("SCROLL", foot)
        for _ in range(40):
            menu.activate("key:▼")
        self.assertEqual(menu.debug_scroll, 0)
        self.assertEqual(shown()[-1], "line 39")

        menu.activate("key:▲")
        self.assertGreater(menu.debug_scroll, 0)
        menu.debug_input = "echo ok"
        menu.activate("key:ENT")
        self.assertEqual(menu.debug_scroll, 0)
        self.assertTrue(wait_until(lambda: not menu._debug_running))

    def test_debug_running_indicator(self):
        gate = threading.Event()
        started = threading.Event()

        class P:
            returncode = 0
            pid = 999998

            def communicate(self, timeout=None):
                started.set()
                gate.wait(3)
                return ("done", None)

        orig_run = t.subprocess.Popen
        t.subprocess.Popen = lambda *a, **k: P()
        try:
            menu, _nav, fb = self.make_menu()
            menu.activate("debug")
            menu.debug_input = "echo hi"
            menu.activate("key:ENT")
            self.assertTrue(started.wait(2))
            self.assertGreaterEqual(menu._debug_running, 1)
            fb.clear_log()
            menu.draw()
            foot = footer_raws(menu, fb)
            run_lines = [r for r in foot if "running" in r[2].lower()]
            self.assertTrue(run_lines, foot)
            self.assertEqual(run_lines[0][4], t.YELLOW)
            gate.set()
            self.assertTrue(wait_until(lambda: menu._debug_running == 0))
            self.assertTrue(wait_until(lambda: "done" in menu.debug_lines))
            fb.clear_log()
            menu.draw()
            foot2 = footer_raws(menu, fb)
            self.assertFalse(any("running" in r[2].lower() for r in foot2), foot2)
        finally:
            gate.set()
            t.subprocess.Popen = orig_run


class DebugAllowlistTimeoutTests(MenuTestCase):
    """Task 3: DEBUG allow-listed admin commands, honest sudo block, timeouts."""

    def _run_cmd(self, menu, cmd):
        menu.debug_input = cmd
        menu.activate("key:ENT")

    def test_sudo_anywhere_blocked_and_never_executed(self):
        menu, _nav, _fb = self.make_menu()
        menu.activate("debug")
        with mock.patch.object(t.subprocess, "Popen") as popen_mock, \
                mock.patch.object(t.subprocess, "run") as run_mock:
            self._run_cmd(menu, "echo hi; sudo id")
            self._run_cmd(menu, "/usr/bin/sudo id")
        popen_mock.assert_not_called()
        run_mock.assert_not_called()
        joined = " ".join(menu.debug_lines).lower()
        self.assertIn("sudo needs a password", joined)
        self.assertIn("wifi-status", joined)

    def test_wifi_status_allowlist(self):
        menu, _nav, _fb = self.make_menu()
        menu.activate("debug")
        with mock.patch.object(t.subprocess, "Popen") as popen_mock:
            self._run_cmd(menu, "wifi-status")
        popen_mock.assert_not_called()
        self.assertIn("CLIENT MODE  TestNet  (SSH ON LAN)", menu.debug_lines)

    def test_ap_off_allowlist_delegates_to_wifi_manager(self):
        self.patch_wifi(disconnect_esp=lambda: (True, "ESP disconnected - Pi back on LAN Wi-Fi (SSH ready)"))
        menu, _nav, _fb = self.make_menu()
        menu.activate("debug")
        self._run_cmd(menu, "ap-off")
        self.assertTrue(wait_until(lambda: any("ESP disconnected" in ln for ln in menu.debug_lines)))

    def test_timeout_retains_partial_output(self):
        menu, _nav, _fb = self.make_menu()
        menu.activate("debug")

        class FakePopen:
            pid = 999999
            returncode = -9

            def __init__(self, *a, **k):
                self.calls = 0

            def communicate(self, timeout=None):
                self.calls += 1
                if self.calls == 1:
                    raise t.subprocess.TimeoutExpired(cmd="journalctl", timeout=timeout, output="partial line\n")
                return ("partial line\n", None)

        with mock.patch.object(t.subprocess, "Popen", FakePopen), \
                mock.patch.object(t.os, "killpg", return_value=None):
            self._run_cmd(menu, "journalctl -u NetworkManager")
        self.assertTrue(wait_until(lambda: any("partial line" in ln for ln in menu.debug_lines)))
        self.assertIn("[timeout]", " ".join(menu.debug_lines).lower())

    def test_help_mentions_allowlist_and_momentary_shift(self):
        menu, _nav, _fb = self.make_menu()
        menu.activate("debug")
        self._run_cmd(menu, "help")
        joined = " ".join(menu.debug_lines)
        self.assertIn("wifi-status", joined)
        self.assertIn("momentary", joined)


class PasswordUxTests(MenuTestCase):
    """Task 4: password keyboard case/symbols, busy guards, wrapped errors."""

    def _password_menu(self):
        menu, _nav, _fb = self.make_menu()
        menu.screen = "password"
        menu.pending_ssid = "Campus"
        menu.password = ""
        menu.upper = False
        menu._layout()
        return menu

    def test_password_shift_is_momentary(self):
        menu = self._password_menu()
        menu.activate("key:SHIFT")
        menu.activate("key:a")
        menu.activate("key:b")
        self.assertEqual(menu.password, "Ab")
        self.assertFalse(menu.upper)

    def test_password_sym_and_space_keys(self):
        menu = self._password_menu()
        menu.activate("key:SYM")
        self.assertTrue(menu.pwd_sym)
        menu.activate("key:!")
        menu.activate("key:SYM")
        self.assertFalse(menu.pwd_sym)
        menu.activate("key:SPACE")
        menu.activate("key:a")
        self.assertEqual(menu.password, "! a")

    def test_password_layout_has_sym_and_space_buttons(self):
        menu = self._password_menu()
        actions = [b[4] for b in menu.buttons]
        self.assertIn("key:SYM", actions)
        self.assertIn("key:SPACE", actions)

    def test_connect_sets_net_busy_until_done(self):
        gate = threading.Event()
        started = threading.Event()

        def fake_connect(ssid, pw=None):
            started.set()
            gate.wait(3)
            return (True, f"Connected to {ssid}")

        self.patch_wifi(connect=fake_connect)
        menu = self._password_menu()
        menu.password = "pw"
        menu.activate("key:OK")
        self.assertTrue(started.wait(2))
        self.assertTrue(menu._net_busy)
        gate.set()
        self.assertTrue(wait_until(lambda: not menu._net_busy))

    def test_back_during_connect_suppresses_late_screen_switch(self):
        gate = threading.Event()
        started = threading.Event()

        def fake_connect(ssid, pw=None):
            started.set()
            gate.wait(3)
            return (True, f"Connected to {ssid}")

        self.patch_wifi(connect=fake_connect)
        menu = self._password_menu()
        menu.password = "pw"
        menu.activate("key:OK")
        self.assertTrue(started.wait(2))
        menu.activate("back")
        self.assertEqual(menu.screen, "main")
        gate.set()
        self.assertTrue(wait_until(lambda: not menu._net_busy))
        self.assertEqual(menu.screen, "main")

    def test_saved_fail_preserves_failure_reason_on_password_screen(self):
        self.patch_wifi(connect=lambda ssid, pw=None: (False, "Connect failed: Not authorized - re-run install_sudoers"))
        menu, _nav, _fb = self.make_menu()
        menu.screen = "network"
        menu.net_rows = [row("SavedNet", saved="True")]
        menu.net_offset = 0
        menu._layout()
        menu.activate("net:0")
        self.assertTrue(wait_until(lambda: menu.screen == "password"))
        self.assertTrue(wait_until(lambda: not menu._net_busy))
        self.assertIn("install_sudoers", menu.net_status)

    def test_normalise_strips_newlines(self):
        self.assertEqual(t.Framebuffer._normalise("a\nb\rc"), "a bc")

    def test_long_error_wraps_to_two_lines_showing_tail(self):
        menu, _nav, fb = self.make_menu()
        menu.screen = "network"
        menu.net_status = ("Error: Connect failed: Failed to add or activate new "
                           "connection: Not authorized (re-run install_sudoers.sh)")
        menu._layout()
        fb.clear_log()
        menu.draw()
        y1, y2 = menu.status_box[1], menu.status_box[3]
        panel = [r[2] for r in fb.raws if y1 - 2 <= r[1] <= y2 + 2]
        self.assertIn("install_sudoers", " ".join(panel))


class FixPassTests(MenuTestCase):
    """Final-review fix pass: busy suppression, late-fail guard, error tail, tap logging."""

    def test_second_connect_tap_ignored_while_busy(self):
        gate = threading.Event()
        started = threading.Event()
        calls = []

        def fake_connect(ssid, pw=None):
            calls.append(ssid)
            started.set()
            gate.wait(3)
            return (True, f"Connected to {ssid}")

        self.patch_wifi(connect=fake_connect)
        menu, _nav, _fb = self.make_menu()
        menu.screen = "password"
        menu.pending_ssid = "Campus"
        menu.password = "pw"
        menu._layout()
        menu.activate("key:OK")
        self.assertTrue(started.wait(2))
        menu.activate("key:OK")  # second tap while busy: must be ignored
        gate.set()
        self.assertTrue(wait_until(lambda: not menu._net_busy))
        self.assertEqual(calls, ["Campus"])

    def test_debug_ap_off_refused_while_net_busy(self):
        calls = []
        self.patch_wifi(disconnect_esp=lambda: calls.append(1) or (True, "off"))
        menu, _nav, _fb = self.make_menu()
        menu.activate("debug")
        menu._net_busy = True
        menu.debug_input = "ap-off"
        menu.activate("key:ENT")
        self.assertEqual(calls, [])
        self.assertIn("busy", " ".join(menu.debug_lines).lower())

    def test_saved_fail_after_back_does_not_clobber(self):
        gate = threading.Event()
        started = threading.Event()

        def fake_connect(ssid, pw=None):
            started.set()
            gate.wait(3)
            return (False, "Connect failed: boom")

        self.patch_wifi(connect=fake_connect)
        menu, _nav, _fb = self.make_menu()
        menu.screen = "network"
        menu.net_rows = [row("SavedNet", saved="True")]
        menu.net_offset = 0
        menu._layout()
        menu.activate("net:0")
        self.assertTrue(started.wait(2))
        menu.activate("back")
        gate.set()
        self.assertTrue(wait_until(lambda: not menu._net_busy))
        self.assertEqual(menu.screen, "main")
        self.assertIsNone(menu.pending_ssid)

    def test_very_long_error_tail_visible(self):
        menu, _nav, fb = self.make_menu()
        menu.screen = "network"
        menu.net_status = "Error: " + ("word " * 60) + "install_sudoers.sh"
        menu._layout()
        fb.clear_log()
        menu.draw()
        y1, y2 = menu.status_box[1], menu.status_box[3]
        panel = [r[2] for r in fb.raws if y1 - 2 <= r[1] <= y2 + 2]
        self.assertIn("install_sudoers.sh", " ".join(panel))

    def test_password_tap_not_journal_logged(self):
        import contextlib
        import io

        menu, _nav, _fb = self.make_menu()
        menu.screen = "password"
        menu.pending_ssid = "Campus"
        menu.password = ""
        menu._layout()
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            tap_btn(menu, "key:A")
        out = buf.getvalue()
        self.assertIn("TAP", out)
        self.assertNotIn("key:A", out)
        self.assertNotIn("[A]", out)
        self.assertNotIn("[a]", out)


class MinimapLayoutTests(MenuTestCase):
    def test_rail_layout_geometry(self):
        menu, nav, fb = self.make_menu()
        x1, y1, x2, y2 = menu.minimap_box
        self.assertEqual(x2 - x1, y2 - y1)                 # square
        self.assertGreaterEqual(x2 - x1, 180)
        self.assertLessEqual(x2 - x1, 240)
        self.assertEqual(menu.minimap_center, ((x1 + x2) // 2, (y1 + y2) // 2))
        self.assertAlmostEqual(menu.minimap_px_per_m,
                               ((x2 - x1) / 2 - 4) / menu.minimap_range_m, places=6)
        self.assertEqual(menu.minimap_range_m, 5.0)        # tour_map.json default
        for b in menu.buttons:
            if b[4].startswith("go:"):
                self.assertGreaterEqual(b[0], x2 + 4)      # no rail overlap
                self.assertLessEqual(b[2], fb.width - 8)
        # header buttons unchanged in position logic: estop right edge at
        # width-pad, with pad = max(8, width//64) as in _layout_main.
        pad = max(8, fb.width // 64)
        self.assertEqual(btn(menu, "estop")[2], fb.width - pad)

    def test_ring_offsets_present(self):
        menu, nav, fb = self.make_menu()
        self.assertGreaterEqual(len(menu._minimap_ring_offsets), 80)
        radii = {round(math.hypot(dx, dy)) for dx, dy in menu._minimap_ring_offsets}
        self.assertGreaterEqual(len(radii), 2)

    def test_no_rail_below_700_width(self):
        menu, nav, fb = self.make_menu(width=640, height=600)
        self.assertIsNone(menu.minimap_box)
        self.assertEqual(menu._rail_w, 0)
        self.assertEqual(menu._minimap_ring_offsets, [])
        pad = max(8, fb.width // 64)
        go_x1 = [b[0] for b in menu.buttons if b[4].startswith("go:")]
        self.assertEqual(min(go_x1), pad)                  # full-width as before


class FillRecordingFB(RecordingFB):
    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        self.fills = []
    def fill(self, x1, y1, x2, y2, color):
        self.fills.append((x1, y1, x2, y2, tuple(color)))
        return super().fill(x1, y1, x2, y2, color)

class _StubLidar:
    def __init__(self, readings): self._readings = readings
    def latest_scan(self): return LidarScan(list(self._readings))

class MinimapTests(MenuTestCase):
    def _menu_with_scan(self, readings):
        menu, nav, fb = self.make_menu()
        # swap RecordingFB for FillRecordingFB keeping same size:
        fb2 = FillRecordingFB(fb.width, fb.height)
        menu.fb = fb2
        nav.lidar = _StubLidar(readings)
        menu.draw()
        return menu, fb2

    def _point_fills(self, fb2, menu):
        x1,y1,x2,y2 = menu.minimap_box
        return [f for f in fb2.fills if f[2]-f[0] == 3 and f[3]-f[1] == 3
                and x1 <= f[0] < x2 and y1 <= f[1] < y2]

    def test_projection_directions(self):
        pts = [(0.0, 2.0, True), (math.pi/2, 2.0, True), (math.pi, 2.0, True)]
        menu, fb2 = self._menu_with_scan(pts)
        cx, cy = menu.minimap_center
        fills = self._point_fills(fb2, menu)
        centers = [((f[0]+f[2])//2, (f[1]+f[3])//2) for f in fills]
        self.assertTrue(any(x == cx and y < cy for x, y in centers), centers)  # ahead = up
        self.assertTrue(any(y == cy and x < cx for x, y in centers), centers)  # left = left
        self.assertTrue(any(x == cx and y > cy for x, y in centers), centers)  # behind = down

    def test_range_cap_and_clip(self):
        many = [(i * 0.01, 1.0, True) for i in range(400)]  # dense fan
        menu, fb2 = self._menu_with_scan(many)
        self.assertLessEqual(len(self._point_fills(fb2, menu)), 200)
        menu, fb2 = self._menu_with_scan([(0.0, 99.0, True), (1.0, 4.99, True)])
        fills = self._point_fills(fb2, menu)
        self.assertEqual(len(fills), 1)  # beyond-range point absent

    def test_empty_scan_no_lidar_label(self):
        menu, fb2 = self._menu_with_scan([])
        texts = [g[2] for g in fb2.glyphs] + [r[2] for r in fb2.raws]
        self.assertTrue(any("NO LIDAR" in t for t in texts), texts)
        self.assertEqual(self._point_fills(fb2, menu), [])

    def test_not_drawn_off_main(self):
        menu, fb2 = self._menu_with_scan([(0.0, 2.0, True)])
        fb2.fills.clear()
        menu.screen = "network"
        menu._layout()
        menu.draw()
        self.assertEqual(self._point_fills(fb2, menu), [])


class LidarPortTests(unittest.TestCase):
    def _fake_port(self, device, description):
        from types import SimpleNamespace
        return SimpleNamespace(device=device, description=description,
                               manufacturer="Silicon Labs", vid=0x10C4, pid=0xEA60)

    def test_prefers_cp2102n_over_esp_cp2102(self):
        # ESP32 (CP2102, non-N) enumerated first — must still pick the
        # LiDAR's CP2102N adapter (regression 2026-12-30: service opened
        # the ESP32 and reported LIDAR 0).
        from lidar_c1 import find_lidar_port
        esp = self._fake_port("/dev/ttyUSB1", "CP2102 USB to UART Bridge Controller")
        lidar = self._fake_port("/dev/ttyUSB0", "CP2102N USB to UART Bridge Controller")
        with mock.patch("serial.tools.list_ports.comports", return_value=[esp, lidar]):
            self.assertEqual(find_lidar_port(), "/dev/ttyUSB0")

    def test_fallback_first_cp210x_and_none(self):
        from lidar_c1 import find_lidar_port
        esp = self._fake_port("/dev/ttyUSB1", "CP2102 USB to UART Bridge Controller")
        # ESP32-only USB serial (LiDAR unplugged) must NOT be grabbed as a LiDAR.
        with mock.patch("serial.tools.list_ports.comports", return_value=[esp]):
            self.assertIsNone(find_lidar_port())
        ch340 = self._fake_port("/dev/ttyUSB2", "CH340 USB to UART")
        with mock.patch("serial.tools.list_ports.comports", return_value=[ch340]):
            self.assertEqual(find_lidar_port(), "/dev/ttyUSB2")
        with mock.patch("serial.tools.list_ports.comports", return_value=[]):
            self.assertIsNone(find_lidar_port())


class DriveSafetyGateTests(MenuTestCase):
    def _gated_online(self):
        started = threading.Event()
        gate = threading.Event()

        def online(_rover):
            started.set()
            gate.wait(3.0)
            return True

        return online, started, gate

    def test_estop_cancels_pending_go_probe(self):
        menu, nav, _fb = self.make_menu()
        online, started, gate = self._gated_online()
        menu._rover_online = online
        menu.activate("go:1")
        self.assertTrue(started.wait(2.0))
        tap_btn(menu, "estop")
        gate.set()
        self.assertTrue(wait_until(lambda: not menu._go_pending))
        time.sleep(0.1)
        snap = nav.snapshot()
        self.assertEqual(snap["state"], "IDLE", snap)
        self.assertIn("EMERGENCY STOP", snap["detail"])
        self.assertTrue(nav._thread is None or not nav._thread.is_alive(),
                        "pending go started driving after E-STOP")

    def test_wifi_switch_cancels_pending_go_probe(self):
        self.patch_wifi(disconnect_esp=lambda: (True, "ESP disconnected"),
                        scan_networks=lambda: [])
        menu, nav, _fb = self.make_menu()
        online, started, gate = self._gated_online()
        menu._rover_online = online
        menu.activate("go:1")
        self.assertTrue(started.wait(2.0))
        menu.activate("wifi")
        gate.set()
        self.assertTrue(wait_until(lambda: not menu._go_pending))
        self.assertTrue(wait_until(lambda: not menu._net_busy))
        time.sleep(0.1)
        self.assertNotEqual(nav.snapshot()["state"], "DRIVING")
        self.assertTrue(nav._thread is None or not nav._thread.is_alive(),
                        "pending go started driving during Wi-Fi switch")

    def test_health_probe_uses_rover_configured_host(self):
        menu, nav, _fb = self.make_menu()

        class FakeRover:
            host = "10.22.33.44"

        nav.rover = FakeRover()
        with mock.patch.object(t, "probe_health", return_value={"ok": True}) as probe:
            self.assertEqual(menu._probe_health_once(), {"ok": True})
        probe.assert_called_once_with("10.22.33.44")


class PowerButtonTests(MenuTestCase):
    def test_layout_has_power_left_of_wifi(self):
        menu, nav, fb = self.make_menu()
        p = btn(menu, "power")
        w = btn(menu, "wifi")
        self.assertLess(p[2], w[0])                          # POWER left of WIFI
        self.assertEqual(btn(menu, "estop")[2], fb.width - max(8, fb.width // 64))

    def test_first_tap_arms_only(self):
        menu, nav, fb = self.make_menu()
        with mock.patch.object(t.subprocess, "run") as run:
            tap_btn(menu, "power")
            self.assertFalse(run.called)
            self.assertGreater(menu._power_confirm_until, time.monotonic())

    def test_second_tap_powers_off(self):
        menu, nav, fb = self.make_menu()
        with mock.patch.object(t.subprocess, "run") as run:
            tap_btn(menu, "power")
            tap_btn(menu, "power")
            self.assertTrue(wait_until(lambda: run.called, timeout=3.0))
            argv = run.call_args[0][0]
            self.assertEqual(list(argv), ["sudo", "-n", "/usr/bin/systemctl", "poweroff"])

    def test_expired_confirm_rearms(self):
        menu, nav, fb = self.make_menu()
        menu._power_confirm_until = time.monotonic() - 1.0
        with mock.patch.object(t.subprocess, "run") as run:
            tap_btn(menu, "power")
            time.sleep(0.3)
            self.assertFalse(run.called)
            self.assertGreater(menu._power_confirm_until, time.monotonic())

    def test_label_switches_when_armed(self):
        menu, nav, fb = self.make_menu()
        tap_btn(menu, "power")
        fb.clear_log()
        menu.draw()
        self.assertTrue(any("SURE" in g[2] for g in fb.glyphs), fb.glyphs)
        menu._power_confirm_until = time.monotonic() - 1.0
        fb.clear_log()
        menu.draw()
        self.assertTrue(any("POWER" in g[2] for g in fb.glyphs), fb.glyphs)


if __name__ == "__main__":
    unittest.main(verbosity=2)
