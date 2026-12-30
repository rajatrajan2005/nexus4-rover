#!/usr/bin/env python3
"""Guided wheel-synchronisation test for the NEXUS-4 rover (lifted only).

Why: the ESP32 firmware has exactly TWO BTS7960 channels (left/right,
esp32/nexus_wifi/nexus_wifi.ino: setLeftMotorDirect/setRightMotorDirect);
both motors on a side are wired in parallel to one channel, so a single
reversed motor lead makes that wheel run backwards while its pair runs
forwards. No software setting (leftReverse/rightReverse/trim are per-SIDE)
can fix one wheel. This test drives one side at a time with the rover
lifted and records, per wheel (FL/FR/RL/RR), the observed direction so
the data says which wheel(s) are reversed or dead.

Run on the Pi (AP up, rover lifted, all four wheels clear of the ground):

    python3 wheel_sync_test.py                 # duty 150, 2.0 s/stage
    python3 wheel_sync_test.py --out sync_result.json

Stages: left fwd, right fwd, left rev, right rev (one side at a time,
motors stopped between stages). At each stage you press Enter to start
(or type q to abort), watch for the drive duration, then type each
wheel's direction. Direction is VIEWPOINT-INDEPENDENT: put a bright
tape mark on each tyre tread first, then judge the TOP of the wheel:
F = top of tyre moving toward the rover's FRONT, B = top moving toward
the rover's REAR, S/stopped = not turning. (Clockwise/anticlockwise
depends on which side you stand on - do not use it.) Wheel labels are
the rover's own: stand BEHIND the rover (front pointing away from
you); your left is the rover's left (FL/RL), your right is FR/RR.
The other side must stay stopped; record what you actually see,
including surprises.

Safety: requires typing LIFTED to confirm all wheels are clear, caps
duty at 150 and stage duration at 3 s, stops the motors after every
stage and on abort/error.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable

from wifi_link import DEFAULT_ESP_IP, WifiRover

WHEELS = ("FL", "FR", "RL", "RR")
MAX_DUTY = 150
MAX_DURATION_S = 3.0
DEFAULT_DUTY = 150
DEFAULT_DURATION_S = 2.0

# direction tokens accepted at the prompt -> canonical stored value
_TOKENS = {
    "f": "F", "forward": "F", "fwd": "F",
    "b": "B", "back": "B", "backward": "B", "reverse": "B", "rev": "B",
    "s": "stopped", "stop": "stopped", "stopped": "stopped",
    "0": "stopped", "none": "stopped", "-": "stopped",
}
ABORT_TOKENS = {"q", "quit", "abort", "x"}


class SyncAbort(Exception):
    """User aborted (or lifted-check failed); motors must already be stopped."""


@dataclass(frozen=True)
class Stage:
    name: str          # e.g. "left_forward"
    left: int          # signed duty for the left side (0 = right side only)
    right: int
    active_wheels: tuple[str, ...]
    expected: str      # "F" or "B" for the active wheels

    def prompt_label(self) -> str:
        side = "LEFT" if self.left else "RIGHT"
        direction = "FORWARD" if self.expected == "F" else "REVERSE"
        return f"{side} {direction} (duty {abs(self.left or self.right)})"


def build_stages(duty: int) -> list[Stage]:
    d = max(0, min(int(duty), MAX_DUTY))
    return [
        Stage("left_forward", d, 0, ("FL", "RL"), "F"),
        Stage("right_forward", 0, d, ("FR", "RR"), "F"),
        Stage("left_reverse", -d, 0, ("FL", "RL"), "B"),
        Stage("right_reverse", 0, -d, ("FR", "RR"), "B"),
    ]


def parse_direction(text: str) -> str | None:
    """Canonical 'F'/'B'/'stopped' for a prompt answer, or None if invalid."""
    return _TOKENS.get(text.strip().lower())


def is_abort(text: str) -> bool:
    return text.strip().lower() in ABORT_TOKENS


@dataclass
class SyncResult:
    duty: int = DEFAULT_DUTY
    duration_s: float = DEFAULT_DURATION_S
    lifted_confirmed: bool = False
    aborted: bool = False
    stages: list[dict[str, Any]] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return {
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "duty": self.duty,
            "duration_s": self.duration_s,
            "lifted_confirmed": self.lifted_confirmed,
            "aborted": self.aborted,
            "stages": self.stages,
            "analysis": analyse_stages(self.stages),
        }


def analyse_stages(stages: list[dict[str, Any]]) -> dict[str, Any]:
    """Verdict from recorded stages (pure function; unit-tested).

    A wheel is 'reversed' if it ran opposite to expectation in both of
    its active stages, 'stopped' (dead) if it stayed stopped in both,
    'inconsistent' if its two active stages disagree with each other,
    and 'unexpected_motion' lists wheels that moved while their side
    was commanded stopped."""
    by_name = {s.get("name"): s for s in stages}
    active = {
        "FL": ("left_forward", "left_reverse"),
        "RL": ("left_forward", "left_reverse"),
        "FR": ("right_forward", "right_reverse"),
        "RR": ("right_forward", "right_reverse"),
    }
    expected_active = {"left_forward": "F", "right_forward": "F",
                       "left_reverse": "B", "right_reverse": "B"}
    reversed_wheels, stopped_wheels, inconsistent = [], [], []
    for wheel, stage_names in active.items():
        seen = [by_name.get(n, {}).get("observed", {}).get(wheel)
                for n in stage_names]
        if any(v is None for v in seen):
            inconsistent.append(wheel)  # stage missing/not recorded
            continue
        want = [expected_active[n] for n in stage_names]
        if seen == ["stopped", "stopped"]:
            stopped_wheels.append(wheel)
        elif seen == [("B" if w == "F" else "F") for w in want]:
            reversed_wheels.append(wheel)
        elif seen != want:
            inconsistent.append(wheel)

    def side_sync(w1: str, w2: str, fwd: str, rev: str) -> bool:
        s1, s2 = by_name.get(fwd, {}).get("observed", {}), by_name.get(rev, {}).get("observed", {})
        return s1.get(w1) == s1.get(w2) == "F" and s1.get(w1) is not None \
            and s2.get(w1) == s2.get(w2) == "B"

    unexpected = []
    for s in stages:
        obs = s.get("observed", {})
        for w in WHEELS:
            if w not in s.get("active_wheels", ()) and obs.get(w) not in (None, "stopped"):
                unexpected.append(w)
    left_sync = side_sync("FL", "RL", "left_forward", "left_reverse")
    right_sync = side_sync("FR", "RR", "right_forward", "right_reverse")
    passed = (left_sync and right_sync and not unexpected
              and not reversed_wheels and not stopped_wheels and not inconsistent)
    return {
        "passed": passed,
        "left_sync": left_sync,
        "right_sync": right_sync,
        "reversed_wheels": reversed_wheels,
        "stopped_wheels": stopped_wheels,
        "inconsistent_wheels": inconsistent,
        "unexpected_motion_wheels": sorted(set(unexpected)),
        "note": ("All four wheels synchronised." if passed else
                 "NOT synchronised - see reversed/stopped/inconsistent wheels; "
                 "fix wiring (swap the reversed motor's leads) and re-run."),
    }


def _prompt_direction(prompt_fn: Callable[[str], str], wheel: str) -> str:
    while True:
        answer = prompt_fn(
            f"  {wheel}: top of tyre toward FRONT=F, toward REAR=B, "
            f"stopped=S: ")
        if is_abort(answer):
            raise SyncAbort(f"aborted while recording {wheel}")
        value = parse_direction(answer)
        if value is not None:
            return value
        print(f"  ! {answer.strip()!r} not understood - type F, B or S")


def run_test(
    rover: Any,
    prompt_fn: Callable[[str], str] = input,
    sleep_fn: Callable[[float], None] = time.sleep,
    duty: int = DEFAULT_DUTY,
    duration_s: float = DEFAULT_DURATION_S,
) -> SyncResult:
    """Run the lifted confirmation + 4 stages against any rover object
    with set_motors(left, right) / stop() (WifiRover or a fake in tests)."""
    duty = max(0, min(int(duty), MAX_DUTY))
    duration_s = max(0.0, min(float(duration_s), MAX_DURATION_S))
    result = SyncResult(duty=duty, duration_s=duration_s)
    print("WHEEL SYNC TEST - rover must be LIFTED, all 4 wheels clear.")
    try:
        confirm = prompt_fn(
            "Type LIFTED to confirm all four wheels are off the ground "
            "(anything else aborts, no motor will move): ")
        if confirm.strip().upper() != "LIFTED":
            result.aborted = True
            raise SyncAbort("lifted confirmation not given")
        result.lifted_confirmed = True

        for stage in build_stages(duty):
            go = prompt_fn(
                f"Stage {stage.name}: {stage.prompt_label()} for "
                f"{duration_s:.1f}s. Press Enter to run, q to abort: ")
            if is_abort(go):
                result.aborted = True
                raise SyncAbort(f"aborted before {stage.name}")
            record: dict[str, Any] = {
                "name": stage.name,
                "left": stage.left,
                "right": stage.right,
                "active_wheels": list(stage.active_wheels),
                "expected_active": stage.expected,
                "observed": {},
            }
            try:
                rover.set_motors(stage.left, stage.right)
                sleep_fn(duration_s)
            finally:
                rover.stop()
            print(f"  ({stage.prompt_label()} done, motors stopped)")
            for wheel in WHEELS:
                record["observed"][wheel] = _prompt_direction(prompt_fn, wheel)
            result.stages.append(record)
    except SyncAbort as exc:
        result.aborted = True
        exc.partial_result = result  # type: ignore[attr-defined]
        try:
            rover.stop()
        except Exception:
            pass
        raise
    except KeyboardInterrupt as exc:
        result.aborted = True
        exc.partial_result = result  # type: ignore[attr-defined]
        try:
            rover.stop()
        except Exception:
            pass
        raise
    finally:
        try:
            rover.stop()
        except Exception:
            pass
    return result


def _duty_arg(text: str) -> int:
    try:
        value = int(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f"duty must be an integer, got {text!r}")
    if not (0 < value <= MAX_DUTY):
        raise argparse.ArgumentTypeError(
            f"duty must be 1..{MAX_DUTY} (safety cap), got {value}")
    return value


def _duration_arg(text: str) -> float:
    try:
        value = float(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f"duration must be a number, got {text!r}")
    if not (0 < value <= MAX_DURATION_S):
        raise argparse.ArgumentTypeError(
            f"duration must be 0..{MAX_DURATION_S}s (safety cap), got {value}")
    return value


def main(argv: list[str] | None = None, rover: Any = None,
         prompt_fn: Callable[[str], str] = input,
         sleep_fn: Callable[[float], None] = time.sleep) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--host", default=DEFAULT_ESP_IP)
    ap.add_argument("--duty", type=_duty_arg, default=DEFAULT_DUTY,
                    help=f"stage duty 1..{MAX_DUTY} (default {DEFAULT_DUTY})")
    ap.add_argument("--duration", type=_duration_arg, default=DEFAULT_DURATION_S,
                    help=f"seconds per stage, max {MAX_DURATION_S} (default {DEFAULT_DURATION_S})")
    ap.add_argument("--out", default="wheel_sync_result.json",
                    help="JSON result path (default wheel_sync_result.json in cwd)")
    args = ap.parse_args(argv)

    own_rover = rover is None
    if own_rover:
        rover = WifiRover(host=args.host)
    result: SyncResult | None = None
    exit_code = 0
    try:
        if hasattr(rover, "health"):
            try:
                print("ESP32 health:", rover.health())
            except Exception as exc:  # never drive blind
                print(f"ABORT: cannot read ESP32 health ({exc}); no motor commanded")
                return 2
        try:
            result = run_test(rover, prompt_fn=prompt_fn, sleep_fn=sleep_fn,
                              duty=args.duty, duration_s=args.duration)
        except SyncAbort as exc:
            print(f"ABORTED: {exc} (motors stopped)")
            result = getattr(exc, "partial_result", None)
            exit_code = 2
        except KeyboardInterrupt as exc:
            print("ABORTED: Ctrl-C (motors stopped)")
            result = getattr(exc, "partial_result", None)
            exit_code = 2
    finally:
        try:
            rover.stop()
        except Exception:
            pass
        if own_rover:
            try:
                rover.close()
            except Exception:
                pass
    if result is None:  # aborted: save whatever was recorded (may be empty)
        result = SyncResult(duty=args.duty, duration_s=args.duration, aborted=True)
    data = result.to_dict()
    Path(args.out).write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
    print(f"Result written to {args.out}")
    print("Analysis:", json.dumps(data["analysis"]))
    if result.aborted:
        return exit_code or 2
    return 0 if data["analysis"]["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
