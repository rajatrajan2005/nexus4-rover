#!/usr/bin/env python3
"""Unit test for wifi_link.py using a local fake ESP32 HTTP server."""
from __future__ import annotations

import http.server
import json
import threading
import time
import urllib.parse

from wifi_link import WifiRover


class FakeEsp(http.server.BaseHTTPRequestHandler):
    last_path = "/"
    hits = 0

    def do_GET(self) -> None:
        FakeEsp.last_path = self.path
        FakeEsp.hits += 1
        if self.path.startswith("/health"):
            body = json.dumps({"ok": True, "wifi": "STA", "s": "RUN"}).encode()
            ctype = "application/json"
        else:
            body = b"ok"
            ctype = "text/plain"
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *args: object) -> None:
        pass


def main() -> int:
    srv = http.server.HTTPServer(("127.0.0.1", 0), FakeEsp)
    port = srv.server_address[1]
    t = threading.Thread(target=srv.serve_forever, daemon=True)
    t.start()
    try:
        with WifiRover(host="127.0.0.1", port=port, keepalive_s=0.05) as rover:
            assert rover.health()["wifi"] == "STA"
            for left, right, expect_t, expect_r in [
                (120, 120, 120, 0),
                (120, -120, 0, 120),
                (200, 100, 150, 50),
                (-80, -80, -80, 0),
            ]:
                rover.set_motors(left, right)
                q = urllib.parse.parse_qs(urllib.parse.urlparse(FakeEsp.last_path).query)
                assert (int(q["t"][0]), int(q["r"][0])) == (expect_t, expect_r), (
                    left, right, FakeEsp.last_path
                )
                print(f"PASS  ({left},{right}) -> {FakeEsp.last_path}")
            time.sleep(0.22)
            assert FakeEsp.hits > 4, "keepalive did not re-send commands"
            print(f"PASS  keepalive active ({FakeEsp.hits} requests)")
            rover.stop()
            assert FakeEsp.last_path == "/drive?t=0&r=0"
            print("PASS  stop -> /drive?t=0&r=0")
    finally:
        srv.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
