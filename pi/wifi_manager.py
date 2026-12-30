#!/usr/bin/env python3
"""Wi-Fi mode switching for the NEXUS-4 touchscreen (Pi OS Lite / NetworkManager).

Two modes:
  ESP AP mode     : Pi runs hostapd "NEXUS-4-PI" at 192.168.50.1; ESP32 joins as
                    192.168.50.2 and the rover drives autonomously.
  Client mode     : Pi leaves AP mode, ESP32 is disconnected, and the Pi rejoins
                    a regular Wi-Fi network so SSH works on the LAN.

Requires a passwordless sudoers rule for the specific network commands (see
AP_README.md / install_sudoers.sh). Pure stdlib; calls nmcli/systemctl.
"""

from __future__ import annotations

import shlex
import subprocess
import time
from pathlib import Path

# Root-owned copies installed by install_sudoers.sh (never run user-writable files as root)
STOP_AP = Path("/usr/local/sbin/nexus4-stop-ap.sh")
SETUP_AP = Path("/usr/local/sbin/nexus4-setup-ap.sh")
WIFI_CONNECT = Path("/usr/local/sbin/nexus4-wifi-connect.sh")

SUDO = "sudo -n"


def _run(cmd: str, timeout: float = 40.0) -> tuple[bool, str]:
    try:
        p = subprocess.run(
            cmd, shell=True, capture_output=True, text=True, timeout=timeout
        )
        out = (p.stdout + p.stderr).strip()
        return p.returncode == 0, out[-600:] or "ok"
    except subprocess.TimeoutExpired:
        return False, "Command timed out"
    except Exception as exc:
        return False, str(exc)


_ap_cache: tuple[float, bool] | None = None


def is_ap_mode() -> bool:
    """Cached (2 s) so the 5 Hz touchscreen redraw doesn't spawn sudo constantly."""
    global _ap_cache
    now = time.monotonic()
    if _ap_cache and now - _ap_cache[0] < 2.0:
        return _ap_cache[1]
    ok, out = _run("systemctl is-active hostapd", 5)
    val = ok and out.strip() == "active"
    _ap_cache = (now, val)
    return val


def current_ssid() -> str:
    ok, out = _run("nmcli -t -f IN-USE,SSID dev wifi list", 8)
    if ok:
        for line in out.splitlines():
            # nmcli marks the active network with '*' (older versions: 'yes')
            fields = _split_nmcli(line)
            if len(fields) >= 2 and fields[0].strip().lower() in ("*", "yes"):
                return fields[1]
    return ""


_summary_cache: tuple[float, str] | None = None


def mode_summary() -> str:
    """Cached (2 s) so the 5 Hz touchscreen redraw doesn't spawn nmcli constantly."""
    global _summary_cache
    now = time.monotonic()
    if _summary_cache and now - _summary_cache[0] < 2.0:
        return _summary_cache[1]
    if is_ap_mode():
        text = "ESP AP ACTIVE  NEXUS-4-PI (SSH: 192.168.50.1)"
    else:
        ssid = current_ssid()
        text = f"CLIENT MODE  {ssid or 'NO WIFI'}  (SSH ON LAN)"
    _summary_cache = (now, text)
    return text


def disconnect_esp() -> tuple[bool, str]:
    """Stop the Pi AP so the ESP32 disconnects and the Pi is SSH-able on Wi-Fi."""
    global _ap_cache, _summary_cache
    ok, out = _run(f"{SUDO} /usr/bin/bash {shlex.quote(str(STOP_AP))}", 90)
    time.sleep(2)
    _ap_cache = None
    _summary_cache = None
    if is_ap_mode():
        return False, "AP still active: " + out
    return True, "ESP disconnected - Pi back on LAN Wi-Fi (SSH ready)"


def enable_esp_ap() -> tuple[bool, str]:
    """Re-enable the Pi AP (detached so it survives the network switch)."""
    global _ap_cache, _summary_cache
    cmd = (f"{SUDO} systemd-run --unit=nexus4-ap-setup --collect "
           f"/usr/bin/bash {shlex.quote(str(SETUP_AP))}")
    ok, out = _run(cmd, 25)
    _ap_cache = (time.monotonic(), ok)  # optimistic; refreshed on next redraw
    _summary_cache = None
    return ok, "ESP AP starting (NEXUS-4-PI)" if ok else "Failed: " + out


def _split_nmcli(line: str) -> list[str]:
    """Split nmcli ':' separated fields honouring \\: escapes."""
    fields, cur, escaped = [], [], False
    for ch in line:
        if escaped:
            cur.append(ch)
            escaped = False
        elif ch == "\\":
            escaped = True
        elif ch == ":":
            fields.append("".join(cur))
            cur = []
        else:
            cur.append(ch)
    fields.append("".join(cur))
    return fields


def saved_ssids() -> set[str]:
    ok, out = _run("nmcli -t -f NAME,TYPE con show", 8)
    names: set[str] = set()
    if ok:
        for line in out.splitlines():
            f = _split_nmcli(line)
            if len(f) >= 2 and f[1] == "802-11-wireless":
                names.add(f[0])
    return names


def normalize_security(raw: str) -> str:
    """Collapse nmcli's SECURITY text into a short label for the UI."""
    s = str(raw or "").strip().upper()
    if s in ("", "--", "OPEN", "NONE", "N/A", "NA"):
        return "OPEN"
    has_wpa3 = "WPA3" in s
    has_wpa2 = "WPA2" in s
    if has_wpa3 and has_wpa2:
        return "WPA2/WPA3"
    if has_wpa3:
        return "WPA3"
    if has_wpa2:
        return "WPA2"
    if "WPA" in s:
        return "WPA"
    if "WEP" in s:
        return "WEP"
    return s if len(s) <= 16 else "OTHER"


def signal_bars(signal: object) -> int:
    """Map a signal percentage (0-100) to 0..4 UI bars."""
    try:
        value = float(signal)  # type: ignore[arg-type]
    except (TypeError, ValueError):
        return 0
    if value >= 75:
        return 4
    if value >= 50:
        return 3
    if value >= 25:
        return 2
    if value > 0:
        return 1
    return 0


def _is_in_use(raw: str) -> bool:
    """nmcli marks the active connection with '*' (older versions: 'yes')."""
    return raw.strip().lower() in ("*", "yes")


def scan_networks() -> list[dict[str, str]]:
    """Return nearby Wi-Fi networks, connected network first then by signal."""
    ok, out = _run(
        "nmcli -t -f IN-USE,SSID,SIGNAL,SECURITY,CHAN dev wifi list --rescan yes",
        35,
    )
    if not ok:
        return []
    saved = saved_ssids()
    seen: dict[str, dict[str, str]] = {}
    for line in out.splitlines():
        f = _split_nmcli(line)
        # Need at least IN-USE,SSID,SIGNAL; SECURITY/CHAN may be missing/empty.
        if len(f) < 3:
            continue
        in_use_raw, ssid, signal_raw = f[0], f[1], f[2]
        security_raw = f[3] if len(f) > 3 else ""
        chan = f[4].strip() if len(f) > 4 else ""
        if chan == "--":
            chan = ""
        if not ssid:
            continue
        try:
            sig = int(signal_raw)
        except (TypeError, ValueError):
            sig = 0
        in_use = _is_in_use(in_use_raw)
        norm_security = normalize_security(security_raw)
        row: dict[str, str] = {
            "ssid": ssid,
            "signal": str(sig),
            "security": norm_security,
            "saved": str(ssid in saved or in_use),
            "in_use": str(in_use),
            "chan": chan,
        }
        if security_raw != norm_security:
            row["security_raw"] = security_raw
        prev = seen.get(ssid)
        if prev is None:
            seen[ssid] = row
            continue
        # Merge duplicate SSIDs: sticky in_use/saved, highest signal wins.
        if prev["in_use"] == "True" or row["in_use"] == "True":
            row["in_use"] = "True"
            row["saved"] = "True"
        if prev["saved"] == "True":
            row["saved"] = "True"
        if sig > int(prev["signal"]):
            seen[ssid] = row
        else:
            prev["in_use"] = row["in_use"]
            prev["saved"] = row["saved"]
    return sorted(
        seen.values(),
        key=lambda d: (d["in_use"] != "True", -int(d["signal"]), d["ssid"].lower()),
    )


def connect(ssid: str, password: str | None = None) -> tuple[bool, str]:
    """Connect wlan0 to a Wi-Fi network (saved/open networks need no password).

    Adding a NEW system connection needs root (NetworkManager polkit), so
    this goes through the root-owned wrapper via sudo -n with SSID+password
    on stdin — the password never appears in argv/ps.
    """
    try:
        p = subprocess.run(
            ["sudo", "-n", "/usr/bin/bash", str(WIFI_CONNECT)],
            input=f"{ssid}\n{password or ''}\n",
            capture_output=True,
            text=True,
            timeout=35,
        )
        out = ((p.stdout or "") + (p.stderr or "")).strip()
        ok = p.returncode == 0
    except subprocess.TimeoutExpired:
        return False, "Connect timed out"
    except Exception as exc:  # noqa: BLE001 - surface any launch failure to the UI
        return False, f"Connect failed: {exc}"
    if ok:
        return True, f"Connected to {ssid}"
    msg = "Connect failed: " + (out[-600:] or "unknown error")
    if "Not authorized" in out:
        msg += " (Wi-Fi add blocked — re-run install_sudoers.sh on the Pi)"
    return False, msg


if __name__ == "__main__":
    import argparse

    ap = argparse.ArgumentParser(description="NEXUS-4 Wi-Fi mode / network manager")
    ap.add_argument("action", choices=["status", "off", "ap", "scan", "connect"])
    ap.add_argument("--ssid")
    ap.add_argument("--password")
    a = ap.parse_args()
    if a.action == "status":
        print(mode_summary())
    elif a.action == "off":
        print(disconnect_esp())
    elif a.action == "ap":
        print(enable_esp_ap())
    elif a.action == "scan":
        for n in scan_networks():
            print(f"{n['signal']:>3}%  {n['ssid']:<28s} {n['security']:<12s} "
                  f"{'SAVED' if n['saved'] == 'True' else ''}")
    elif a.action == "connect":
        if not a.ssid:
            raise SystemExit("--ssid required")
        print(connect(a.ssid, a.password))
