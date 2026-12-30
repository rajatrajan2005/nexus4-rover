"""Python driver for NEXUS-4 ESP32 motor controller over the Pi's Wi-Fi AP.

Network (set up by setup_ap.sh):
    Pi 5 AP : NEXUS-4-PI / $NEXUS4_AP_PASSWORD  -> 192.168.50.1
    ESP32   : WiFi STA, static IP 192.168.50.2  (esp32/nexus_wifi/nexus_wifi.ino)

The ESP32 runs an HTTP server with the same /drive API as the phone UI and a
500 ms watchdog + 400 ms failsafe ramp. To keep the wheels moving we repeat the
last command every 0.15 s from a background thread, so tour/navigation code can
call set_motors() once and continue.

Only Python standard library is used (urllib/http.client), so no pip installs.
"""

from __future__ import annotations

import http.client
import json
import threading
import time
from typing import Any

DEFAULT_ESP_IP = "192.168.50.2"


def encode_drive_pair(left: int, right: int) -> tuple[int, int]:
    """Encode desired wheel duties as ESP /drive?t=&r= integers.

    Firmware reconstructs mixL=t+r and mixR=t-r, so only same-parity
    wheel pairs are representable exactly. Old rounding with round()
    collapsed odd-difference pairs like (144,145) to (144,144), silently
    erasing +/-1 PWM straight-line dither compensation. Same-parity
    pairs encode exactly; odd-parity pairs pick the nearest same-parity
    pair, preferring to preserve the sign of the requested L/R difference.
    """
    left = int(left)
    right = int(right)
    if not (-255 <= left <= 255 and -255 <= right <= 255):
        raise ValueError("motor speeds must be in -255..255")
    if ((left - right) & 1) == 0:
        return (left + right) // 2, (left - right) // 2
    want = right - left
    best = None
    for l, r in ((left - 1, right), (left + 1, right), (left, right - 1), (left, right + 1)):
        if not (-255 <= l <= 255 and -255 <= r <= 255):
            continue
        got = r - l
        diff_err = abs(got - want)
        common_err = abs((l + r) - (left + right))
        sign_ok = 0 if (got != 0 and (got > 0) == (want > 0)) else 1
        key = (diff_err, sign_ok, common_err, abs(l) + abs(r))
        if best is None or key < best[0]:
            best = (key, (l + r) // 2, (l - r) // 2)
    if best is None:
        return (left + right) // 2, (left - right) // 2
    return best[1], best[2]


def probe_health(
    host: str = DEFAULT_ESP_IP, port: int = 80, timeout_s: float = 0.3
) -> dict[str, Any] | None:
    """One-shot ESP32 /health read on a private short-lived connection.

    Does not touch WifiRover._lock or its shared keep-alive connection, so it
    is safe to poll while driving/keep-alive is active. Returns the parsed JSON
    object, or None on any network/HTTP/JSON error.
    """
    conn: http.client.HTTPConnection | None = None
    try:
        conn = http.client.HTTPConnection(host, port, timeout=timeout_s)
        conn.request("GET", "/health")
        resp = conn.getresponse()
        body = resp.read()
        resp.close()
        data = json.loads(body.decode("utf-8", errors="replace"))
        return data if isinstance(data, dict) else None
    except Exception:
        return None
    finally:
        if conn is not None:
            try:
                conn.close()
            except Exception:
                pass


class WifiRover:
    """Control the NEXUS-4 rover over HTTP on the Pi's Wi-Fi AP."""

    def __init__(
        self,
        host: str = DEFAULT_ESP_IP,
        port: int = 80,
        timeout_s: float = 0.4,
        keepalive_s: float = 0.15,  # well under the ESP32's 0.5 s watchdog
    ):
        self.host = host
        self.port = port
        self.timeout_s = timeout_s
        self.keepalive_s = keepalive_s
        self._conn: http.client.HTTPConnection | None = None
        self._lock = threading.RLock()  # reentrant: set_motors/stop call _send_drive under lock
        self._last: tuple[int, int] | None = None
        self._stop = threading.Event()
        self.last_error: str | None = None
        self.last_contact: float = 0.0
        self._keepalive = threading.Thread(
            target=self._keepalive_loop, name="nexus-wifi-keepalive", daemon=True
        )
        self._keepalive.start()

    @property
    def connected(self) -> bool:
        return self.last_contact > 0 and (time.monotonic() - self.last_contact) < 2.0

    def probe(self, timeout_s: float = 0.25) -> bool:
        """Quick one-shot /health check; updates last_contact without retrying.

        The HTTP exchange runs on a private connection WITHOUT _lock (like
        probe_health): holding _lock across it would stall set_motors /
        keepalive drive sends for up to timeout_s. Only the shared
        last_contact/last_error updates take the lock, briefly, afterwards.
        """
        try:
            conn = http.client.HTTPConnection(self.host, self.port, timeout=timeout_s)
            conn.request("GET", "/health")
            resp = conn.getresponse()
            resp.read()
            resp.close()
            conn.close()
        except (OSError, http.client.HTTPException) as exc:
            with self._lock:
                self.last_error = str(exc)
            return False
        with self._lock:
            self.last_contact = time.monotonic()
            self.last_error = None
        return True

    def _request(self, path: str) -> str:
        """One GET request, reconnecting once if the connection is stale."""
        with self._lock:
            for attempt in (0, 1):
                try:
                    if self._conn is None:
                        self._conn = http.client.HTTPConnection(
                            self.host, self.port, timeout=self.timeout_s
                        )
                    self._conn.request("GET", path, headers={"Connection": "keep-alive"})
                    resp = self._conn.getresponse()
                    body = resp.read().decode("utf-8", errors="replace")
                    resp.close()
                    self.last_contact = time.monotonic()
                    self.last_error = None
                    return body
                except (OSError, http.client.HTTPException) as exc:
                    self.last_error = str(exc)
                    if self._conn is not None:
                        try:
                            self._conn.close()
                        except Exception:
                            pass  # a failing close must not mask the retry
                        self._conn = None
                    if attempt == 1:
                        raise ConnectionError(
                            f"Cannot reach ESP32 at {self.host}: {exc}"
                        ) from exc
            raise AssertionError("unreachable")

    def _send_drive(self, left: int, right: int) -> None:
        # Firmware mixes: mixL = throttle + turn, mixR = throttle - turn.
        # Same-parity pairs are exact; odd-parity pairs cannot be expressed
        # via integer t/r and must not silently collapse to equal duty.
        throttle, turn = encode_drive_pair(left, right)
        self._request(f"/drive?t={throttle}&r={turn}")

    def _keepalive_loop(self) -> None:
        while not self._stop.wait(self.keepalive_s):
            # Hold _lock across copy+send: releasing it between the two let a
            # concurrent stop()/estop() clear _last and send its command,
            # after which this thread re-sent the stale drive command.
            with self._lock:
                cmd = self._last
                if cmd is None:
                    continue
                try:
                    self._send_drive(*cmd)
                except Exception:
                    pass  # keep retrying; don't kill the thread on a brief Wi-Fi drop

    # ---------- rover commands ----------

    def set_motors(self, left: int, right: int, dt: float | None = None) -> None:
        """Set wheel speeds -255..255 (negative = reverse); keepalive keeps them alive.

        `dt` is accepted for compatibility with the shared TourNavigator/SimHardware
        controller interface and ignored (keepalive handles motor timing).
        """
        if not (-255 <= left <= 255 and -255 <= right <= 255):
            raise ValueError("motor speeds must be in -255..255")
        with self._lock:
            self._last = (left, right)
            self._send_drive(left, right)

    def stop(self) -> None:
        """Stop both motors and cancel the keepalive (never blocks long offline)."""
        with self._lock:
            self._last = None
            if not self.connected:
                # Link is already down (or was never up): ESP32 watchdog will stop
                # the motors anyway, so don't stall the UI on dead HTTP requests.
                if self.last_contact == 0:
                    return
                tries = 1
            else:
                tries = 2
            for _ in range(tries):
                try:
                    self._send_drive(0, 0)
                except ConnectionError:
                    break

    def drive(self, left: int, right: int, duration_s: float) -> None:
        """Drive for duration_s, then always stop (even on error / Ctrl-C)."""
        try:
            self.set_motors(left, right)
            time.sleep(duration_s)
        finally:
            self.stop()

    def estop(self) -> None:
        """Hardware-level emergency stop on the ESP32 (latched until clear_estop).

        Always attempts /estop, even when `connected` is False. Clears the
        keepalive command first so a failed request leaves no drive commands
        being resent; raises ConnectionError if the ESP32 is unreachable.
        Safe to call concurrently from a background thread.
        """
        # Hold _lock across clear+request (RLock: _request re-enters) so a
        # keepalive send in flight lands BEFORE /estop, never after it.
        with self._lock:
            self._last = None
            self._request("/estop")

    def clear_estop(self) -> None:
        self._request("/clear")

    def health(self) -> dict[str, Any]:
        return json.loads(self._request("/health"))

    def close(self) -> None:
        self._stop.set()
        self._keepalive.join(timeout=0.5)
        try:
            self.stop()
        except Exception:
            pass
        with self._lock:
            if self._conn is not None:
                try:
                    self._conn.close()
                except Exception:
                    pass
                self._conn = None

    def __enter__(self) -> "WifiRover":
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.close()


if __name__ == "__main__":
    import argparse

    ap = argparse.ArgumentParser(description="Test the NEXUS-4 Wi-Fi motor link")
    ap.add_argument("--host", default=DEFAULT_ESP_IP)
    args = ap.parse_args()

    print(f"Connecting to ESP32 at http://{args.host} ...")
    with WifiRover(host=args.host) as rover:
        print("Health:", rover.health())
        print("Forward 1s ...")
        rover.drive(120, 120, 1.0)
        print("Turn right 0.5s ...")
        rover.drive(120, -120, 0.5)
        print("Stopped. Health:", rover.health())
