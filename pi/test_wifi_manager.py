#!/usr/bin/env python3
"""Unit tests for wifi_manager.py (stdlib only, no real nmcli/network calls)."""
from __future__ import annotations

import sys
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parent))

import wifi_manager  # noqa: E402


class WifiManagerTestCase(unittest.TestCase):
    """Shared helpers: patch the two external dependencies of scan_networks()."""

    def scan(self, output: str, *, ok: bool = True, saved: set[str] | tuple[str, ...] = ()):
        saved_set = set(saved)
        with mock.patch.object(
            wifi_manager, "_run", return_value=(ok, output)
        ) as run_mock, mock.patch.object(
            wifi_manager, "saved_ssids", return_value=saved_set
        ) as saved_mock:
            rows = wifi_manager.scan_networks()
        return rows, run_mock, saved_mock

    def assert_rows_well_formed(self, rows: list[dict[str, str]]) -> None:
        for row in rows:
            self.assertIsInstance(row, dict)
            for key in ("ssid", "signal", "security", "saved", "in_use", "chan"):
                self.assertIn(key, row)
                self.assertIsInstance(row[key], str, f"{key} must be a string")
            self.assertIn(row["saved"], ("True", "False"))
            self.assertIn(row["in_use"], ("True", "False"))
            int(row["signal"])  # must be parseable
            if "security_raw" in row:
                self.assertIsInstance(row["security_raw"], str)


class ScanNetworksTest(WifiManagerTestCase):
    def test_normal_scan_fields_dedupe_and_saved(self) -> None:
        output = "\n".join(
            [
                r"*:HomeNet:88:WPA2:6",
                r":HomeNet:72:WPA2:6",
                r":Cafe\: Guest Wi-Fi:64:WPA2 WPA3:11",
                r":Open Guest:51:--:1",
                r":Old Router:30:WEP:3",
                r":Neighbor:12:WPA:9",
            ]
        )
        rows, _, saved_mock = self.scan(
            output, saved={"Old Router", "Cafe: Guest Wi-Fi"}
        )
        saved_mock.assert_called_once_with()
        self.assert_rows_well_formed(rows)
        self.assertEqual(
            rows,
            [
                {
                    "ssid": "HomeNet",
                    "signal": "88",
                    "security": "WPA2",
                    "saved": "True",
                    "in_use": "True",
                    "chan": "6",
                },
                {
                    "ssid": "Cafe: Guest Wi-Fi",
                    "signal": "64",
                    "security": "WPA2/WPA3",
                    "saved": "True",
                    "in_use": "False",
                    "chan": "11",
                    "security_raw": "WPA2 WPA3",
                },
                {
                    "ssid": "Open Guest",
                    "signal": "51",
                    "security": "OPEN",
                    "saved": "False",
                    "in_use": "False",
                    "chan": "1",
                    "security_raw": "--",
                },
                {
                    "ssid": "Old Router",
                    "signal": "30",
                    "security": "WEP",
                    "saved": "True",
                    "in_use": "False",
                    "chan": "3",
                },
                {
                    "ssid": "Neighbor",
                    "signal": "12",
                    "security": "WPA",
                    "saved": "False",
                    "in_use": "False",
                    "chan": "9",
                },
            ],
        )

    def test_nmcli_command_requests_chan(self) -> None:
        _, run_mock, _ = self.scan("")
        run_mock.assert_called_once_with(
            "nmcli -t -f IN-USE,SSID,SIGNAL,SECURITY,CHAN dev wifi list --rescan yes",
            35,
        )

    def test_in_use_markers(self) -> None:
        cases = [
            ("*", "True"),
            ("yes", "True"),
            ("no", "False"),
            ("", "False"),
            ("-", "False"),
        ]
        for marker, expected in cases:
            with self.subTest(marker=marker):
                rows, _, _ = self.scan(f"{marker}:NetOne:66:WPA2:6", saved=())
                self.assertEqual(len(rows), 1)
                row = rows[0]
                self.assertEqual(row["in_use"], expected)
                # In-use implies saved, even when it is not in saved_ssids().
                self.assertEqual(row["saved"], expected)

    def test_in_use_does_not_mutate_other_rows(self) -> None:
        output = "\n".join([r"*:Active:80:WPA2:6", r":Passive:70:WPA2:11"])
        rows, _, _ = self.scan(output, saved=())
        by_ssid = {row["ssid"]: row for row in rows}
        self.assertEqual(by_ssid["Active"]["in_use"], "True")
        self.assertEqual(by_ssid["Active"]["saved"], "True")
        self.assertEqual(by_ssid["Passive"]["in_use"], "False")
        self.assertEqual(by_ssid["Passive"]["saved"], "False")
        self.assertEqual([row["ssid"] for row in rows], ["Active", "Passive"])

    def test_duplicate_ssid_keeps_highest_signal_and_merges_in_use(self) -> None:
        output = "\n".join(
            [
                r"*:RoamNet:40:WPA2:1",
                r":RoamNet:70:WPA2:11",
                r":RoamNet:55:WPA2:6",
            ]
        )
        rows, _, _ = self.scan(output, saved=())
        self.assertEqual(len(rows), 1)
        row = rows[0]
        self.assertEqual(row["ssid"], "RoamNet")
        self.assertEqual(row["signal"], "70")
        self.assertEqual(row["chan"], "11")
        self.assertEqual(row["in_use"], "True")
        self.assertEqual(row["saved"], "True")

    def test_duplicate_ssid_in_use_seen_after_stronger_row(self) -> None:
        output = "\n".join(
            [
                r":RoamNet:70:WPA2:11",
                r"*:RoamNet:35:WPA2:1",
            ]
        )
        rows, _, _ = self.scan(output, saved=())
        self.assertEqual(len(rows), 1)
        row = rows[0]
        self.assertEqual(row["signal"], "70")
        self.assertEqual(row["chan"], "11")
        self.assertEqual(row["in_use"], "True")
        self.assertEqual(row["saved"], "True")

    def test_duplicate_ssid_keeps_strongest_row_security(self) -> None:
        output = "\n".join(
            [
                r":Dupe:50:--:1",
                r":Dupe:80:WPA3:6",
            ]
        )
        rows, _, _ = self.scan(output, saved=())
        self.assertEqual(len(rows), 1)
        self.assertEqual(rows[0]["signal"], "80")
        self.assertEqual(rows[0]["security"], "WPA3")
        self.assertNotIn("security_raw", rows[0])
        self.assertEqual(rows[0]["chan"], "6")

    def test_in_use_strongest_duplicate_stays_saved(self) -> None:
        output = "\n".join(
            [
                r"*:RoamNet:80:WPA2:11",
                r":RoamNet:40:WPA2:6",
            ]
        )
        rows, _, _ = self.scan(output, saved=())
        self.assertEqual(len(rows), 1)
        self.assertEqual(rows[0]["signal"], "80")
        self.assertEqual(rows[0]["in_use"], "True")
        self.assertEqual(rows[0]["saved"], "True")

    def test_ssid_case_is_preserved_and_distinct(self) -> None:
        output = "\n".join([r":Cafe:50:WPA2:1", r":cafe:40:WPA2:6"])
        rows, _, _ = self.scan(output, saved=())
        self.assertEqual([row["ssid"] for row in rows], ["Cafe", "cafe"])
        self.assertEqual(rows[0]["signal"], "50")
        self.assertEqual(rows[1]["signal"], "40")

    def test_sorting_in_use_first_then_signal_then_ssid_case_insensitive(self) -> None:
        output = "\n".join(
            [
                r":charlie:60:WPA2:1",
                r":Beta:60:WPA2:6",
                r"*:zeta:20:WPA2:11",
                r":alpha:60:WPA2:3",
                r":Delta:75:WPA2:1",
            ]
        )
        rows, _, _ = self.scan(output, saved=())
        self.assert_rows_well_formed(rows)
        self.assertEqual(
            [row["ssid"] for row in rows],
            ["zeta", "Delta", "alpha", "Beta", "charlie"],
        )

    def test_nmcli_failure_returns_empty_list_without_saved_lookup(self) -> None:
        rows, run_mock, saved_mock = self.scan("", ok=False)
        self.assertEqual(rows, [])
        run_mock.assert_called_once()
        saved_mock.assert_not_called()

    def test_empty_scan_output_returns_empty_list(self) -> None:
        rows, _, saved_mock = self.scan("", saved={"HomeNet"})
        self.assertEqual(rows, [])
        saved_mock.assert_called_once_with()

    def test_empty_and_short_lines_are_skipped(self) -> None:
        output = "\n".join(
            [
                "",
                r":TooFew",
                r"::WPA2:5",
                r":Valid:42:WPA2:6",
            ]
        )
        rows, _, _ = self.scan(output, saved=())
        self.assertEqual([row["ssid"] for row in rows], ["Valid"])

    def test_missing_chan_and_security_fields_are_tolerated(self) -> None:
        output = "\n".join(
            [
                r"*:ShortLine:70",
                r":NoChan:60:WPA2",
                r":EmptySecurity:45::6",
                r":DashChan:33:WPA2:--:extra:stuff",
                r":BadSignal:notanumber:WPA2:4",
            ]
        )
        rows, _, _ = self.scan(output, saved=())
        self.assert_rows_well_formed(rows)
        by_ssid = {row["ssid"]: row for row in rows}

        self.assertEqual(
            by_ssid["ShortLine"],
            {
                "ssid": "ShortLine",
                "signal": "70",
                "security": "OPEN",
                "security_raw": "",
                "saved": "True",
                "in_use": "True",
                "chan": "",
            },
        )
        self.assertEqual(
            by_ssid["NoChan"],
            {
                "ssid": "NoChan",
                "signal": "60",
                "security": "WPA2",
                "saved": "False",
                "in_use": "False",
                "chan": "",
            },
        )
        self.assertEqual(
            by_ssid["EmptySecurity"],
            {
                "ssid": "EmptySecurity",
                "signal": "45",
                "security": "OPEN",
                "security_raw": "",
                "saved": "False",
                "in_use": "False",
                "chan": "6",
            },
        )
        self.assertEqual(
            by_ssid["DashChan"],
            {
                "ssid": "DashChan",
                "signal": "33",
                "security": "WPA2",
                "saved": "False",
                "in_use": "False",
                "chan": "",
            },
        )
        self.assertEqual(by_ssid["BadSignal"]["signal"], "0")
        self.assertEqual(by_ssid["BadSignal"]["chan"], "4")
        self.assertEqual(
            [row["ssid"] for row in rows],
            ["ShortLine", "NoChan", "EmptySecurity", "DashChan", "BadSignal"],
        )


class NormalizeSecurityTest(unittest.TestCase):
    def test_open_variants(self) -> None:
        for raw in ("", "   ", "--", " -- ", "OPEN", "open", "Open", "none", "N/A"):
            with self.subTest(raw=raw):
                self.assertEqual(wifi_manager.normalize_security(raw), "OPEN")

    def test_none_is_tolerated(self) -> None:
        self.assertEqual(wifi_manager.normalize_security(None), "OPEN")  # type: ignore[arg-type]

    def test_known_securities(self) -> None:
        cases = [
            ("WPA", "WPA"),
            ("wpa", "WPA"),
            ("WPA2", "WPA2"),
            ("wpa2", "WPA2"),
            ("WPA2 802.1X", "WPA2"),
            ("WPA3", "WPA3"),
            ("wpa3", "WPA3"),
            ("WPA3 SAE", "WPA3"),
            ("WPA2 WPA3", "WPA2/WPA3"),
            ("WPA3 WPA2", "WPA2/WPA3"),
            ("WPA2/WPA3", "WPA2/WPA3"),
            ("wpa2 wpa3", "WPA2/WPA3"),
            ("WEP", "WEP"),
            ("wep", "WEP"),
        ]
        for raw, expected in cases:
            with self.subTest(raw=raw):
                self.assertEqual(wifi_manager.normalize_security(raw), expected)

    def test_fallback_short_and_long(self) -> None:
        self.assertEqual(wifi_manager.normalize_security("owe"), "OWE")
        self.assertEqual(wifi_manager.normalize_security("  sae  "), "SAE")
        self.assertEqual(wifi_manager.normalize_security("Unknown"), "UNKNOWN")
        self.assertEqual(
            wifi_manager.normalize_security("some very long proprietary security"),
            "OTHER",
        )


class SignalBarsTest(unittest.TestCase):
    def test_boundaries(self) -> None:
        cases = [
            (None, 0),
            ("", 0),
            ("abc", 0),
            (-10, 0),
            (0, 0),
            (0.0, 0),
            (1, 1),
            (24, 1),
            (24.9, 1),
            ("1", 1),
            (25, 2),
            (49, 2),
            (49.9, 2),
            ("25", 2),
            (50, 3),
            (74, 3),
            (74.9, 3),
            (" 50 ", 3),
            (75, 4),
            (100, 4),
            (150, 4),
            ("75", 4),
            (" 75 ", 4),
            (75.0, 4),
        ]
        for signal, expected in cases:
            with self.subTest(signal=signal):
                self.assertEqual(wifi_manager.signal_bars(signal), expected)


class HelperAndLegacyTest(unittest.TestCase):
    def test_split_nmcli_escaped_colon_and_spaces(self) -> None:
        self.assertEqual(
            wifi_manager._split_nmcli(r"*:Cafe\: Guest Wi-Fi:82:WPA2:6"),
            ["*", "Cafe: Guest Wi-Fi", "82", "WPA2", "6"],
        )
        self.assertEqual(
            wifi_manager._split_nmcli(r":My\:Net:81:WPA2:6"),
            ["", "My:Net", "81", "WPA2", "6"],
        )

    def test_split_nmcli_escaped_backslash(self) -> None:
        self.assertEqual(
            wifi_manager._split_nmcli(r"Back\\slash:80:WPA2"),
            [r"Back\slash", "80", "WPA2"],
        )

    def test_current_ssid_star_and_yes(self) -> None:
        for marker in ("*", "yes"):
            with self.subTest(marker=marker):
                # current_ssid() asks nmcli for IN-USE,SSID only.
                output = f" :Other\n{marker}:HomeNet"
                with mock.patch.object(
                    wifi_manager, "_run", return_value=(True, output)
                ):
                    self.assertEqual(wifi_manager.current_ssid(), "HomeNet")

    def test_current_ssid_unescapes_colon_in_ssid(self) -> None:
        output = "*:Cafe\\: Guest"
        with mock.patch.object(
            wifi_manager, "_run", return_value=(True, output)
        ):
            self.assertEqual(wifi_manager.current_ssid(), "Cafe: Guest")

    def test_current_ssid_failure_and_missing(self) -> None:
        with mock.patch.object(
            wifi_manager, "_run", return_value=(False, "nmcli failed")
        ):
            self.assertEqual(wifi_manager.current_ssid(), "")
        with mock.patch.object(
            wifi_manager, "_run", return_value=(True, ":Other")
        ):
            self.assertEqual(wifi_manager.current_ssid(), "")

    def test_saved_ssids_parsing_and_escaped_colon(self) -> None:
        output = "\n".join(
            [
                r"Home\:Net:802-11-wireless",
                "Wired connection 1:802-3-ethernet",
                "Phone Hotspot:802-11-wireless",
            ]
        )
        with mock.patch.object(wifi_manager, "_run", return_value=(True, output)):
            self.assertEqual(
                wifi_manager.saved_ssids(), {"Home:Net", "Phone Hotspot"}
            )

    def test_saved_ssids_failure(self) -> None:
        with mock.patch.object(
            wifi_manager, "_run", return_value=(False, "nmcli failed")
        ):
            self.assertEqual(wifi_manager.saved_ssids(), set())


class ConnectTest(unittest.TestCase):
    """connect() must use the root-owned wrapper via sudo -n, password on stdin only."""

    def _connect(self, ssid, password=None, *, rc=0, out="ok"):
        import subprocess as _sp

        done = _sp.CompletedProcess(args=[], returncode=rc, stdout=out, stderr="")
        with mock.patch.object(wifi_manager.subprocess, "run", return_value=done) as run_mock:
            result = wifi_manager.connect(ssid, password)
        return result, run_mock

    def test_connect_uses_sudo_wrapper_argv_and_stdin_password(self) -> None:
        (ok, msg), run_mock = self._connect("HomeNet", "s3cret; rm -rf /")
        self.assertTrue(ok, msg)
        args, kwargs = run_mock.call_args
        argv = args[0]
        self.assertEqual(argv[:3], ["sudo", "-n", "/usr/bin/bash"])
        self.assertTrue(argv[3].endswith("nexus4-wifi-connect.sh"), argv)
        # Password must never appear in argv (no ps exposure).
        self.assertFalse(any("s3cret" in str(a) for a in argv), argv)
        self.assertEqual(kwargs["input"], "HomeNet\ns3cret; rm -rf /\n")
        self.assertEqual(kwargs["timeout"], 35)

    def test_connect_metachar_ssid_passed_verbatim_on_stdin(self) -> None:
        ssid = 'a b";$(touch /tmp/pwned)'
        (_ok, _msg), run_mock = self._connect(ssid, 'p"w;$(id)')
        _args, kwargs = run_mock.call_args
        self.assertEqual(kwargs["input"], ssid + '\np"w;$(id)\n')

    def test_open_connect_sends_empty_password_line(self) -> None:
        (ok, _msg), run_mock = self._connect("Open Guest")
        self.assertTrue(ok)
        _args, kwargs = run_mock.call_args
        self.assertEqual(kwargs["input"], "Open Guest\n\n")

    def test_not_authorized_maps_to_actionable_message(self) -> None:
        (ok, msg), _ = self._connect(
            "NewNet", "pw", rc=1, out="Failed to add or activate new connection: Not authorized"
        )
        self.assertFalse(ok)
        self.assertIn("install_sudoers", msg)


class WifiConnectWrapperTest(unittest.TestCase):
    """Execute pi/wifi_connect.sh with a stub nmcli: password must never reach argv."""

    def _run_wrapper(self, stdin_text: str):
        import os
        import subprocess as _sp
        import tempfile

        wrapper = Path(__file__).resolve().parent / "wifi_connect.sh"
        with tempfile.TemporaryDirectory() as td:
            td = Path(td)
            fakebin = td / "bin"
            fakebin.mkdir()
            log = td / "nmcli.log"
            fake = fakebin / "nmcli"
            fake.write_text(
                "#!/bin/sh\n"
                'printf "%s\\n" "$@" >> "$FAKE_NMCLI_LOG"\n'
                'if [ "$1 $2" = "connection show" ]; then exit 1; fi\n'
                "exit 0\n"
            )
            fake.chmod(0o755)
            env = {
                "PATH": f"{fakebin}:/usr/bin:/bin",
                "FAKE_NMCLI_LOG": str(log),
                "NM_CONN_DIR": str(td / "conn"),
            }
            p = _sp.run(["bash", str(wrapper)], input=stdin_text, capture_output=True,
                        text=True, timeout=15, env=env)
            log_text = log.read_text() if log.exists() else ""
            files = list((td / "conn").glob("*.nmconnection")) if (td / "conn").exists() else []
            contents = {f.name: f.read_text() for f in files}
            modes = {f.name: oct(f.stat().st_mode & 0o777) for f in files}
            return p, log_text, contents, modes

    def test_password_never_in_nmcli_argv_and_profile_is_0600(self) -> None:
        p, log_text, contents, modes = self._run_wrapper("HomeNet\ns3cretpw\n")
        self.assertEqual(p.returncode, 0, p.stderr)
        self.assertNotIn("s3cretpw", log_text)
        flat = " ".join(log_text.split())
        self.assertIn("connection load", flat)
        self.assertIn("connection up", flat)
        self.assertEqual(len(contents), 1, contents)
        body = next(iter(contents.values()))
        self.assertIn("psk=s3cretpw", body)
        self.assertEqual(next(iter(modes.values())), "0o600")

    def test_open_network_profile_has_no_psk(self) -> None:
        p, _log, contents, _modes = self._run_wrapper("OpenNet\n\n")
        self.assertEqual(p.returncode, 0, p.stderr)
        self.assertEqual(len(contents), 1, contents)
        self.assertNotIn("psk=", next(iter(contents.values())))


if __name__ == "__main__":
    unittest.main(verbosity=2)
