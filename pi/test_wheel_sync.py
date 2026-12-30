#!/usr/bin/env python3
"""Unit tests for wheel_sync_test.py + the TourNavigator sync gate.

No hardware: a FakeRover records set_motors/stop calls and scripted
prompt answers drive the sequencing. Run: python3 test_wheel_sync.py
"""
from __future__ import annotations

import copy
import json
import tempfile
import unittest
from pathlib import Path

from nav_core import LidarScan
from tour_gui import TourNavigator, _wheel_sync_verified, load_config
from wheel_sync_test import (
    MAX_DUTY,
    SyncAbort,
    analyse_stages,
    build_stages,
    main,
    parse_direction,
    run_test,
)


class FakeRover:
    def __init__(self):
        self.calls: list[tuple] = []
        self.stops = 0

    def set_motors(self, left, right, dt=None):
        self.calls.append((left, right))

    def stop(self):
        self.stops += 1
        self.calls.append(("stop",))

    def health(self):
        return {"ok": True, "s": "RUN"}


def scripted(answers):
    it = iter(answers)
    return lambda prompt="": next(it)


HEALTHY = [
    "LIFTED",
    "", "F", "S", "F", "S",   # left fwd: FL F, FR stopped, RL F, RR stopped
    "", "S", "F", "S", "F",   # right fwd
    "", "B", "S", "B", "S",   # left rev
    "", "S", "B", "S", "B",   # right rev
]


class StageSequencingTests(unittest.TestCase):
    def test_healthy_run_sequence_and_analysis(self):
        rover = FakeRover()
        sleeps: list[float] = []
        result = run_test(rover, prompt_fn=scripted(HEALTHY),
                          sleep_fn=sleeps.append, duty=999, duration_s=99)
        # duty/duration are capped, stop() between every stage
        self.assertEqual([c for c in rover.calls if c != ("stop",)],
                         [(MAX_DUTY, 0), (0, MAX_DUTY), (-MAX_DUTY, 0), (0, -MAX_DUTY)])
        self.assertEqual(sleeps, [3.0, 3.0, 3.0, 3.0])
        self.assertGreaterEqual(rover.stops, 4)
        data = result.to_dict()
        self.assertTrue(data["lifted_confirmed"])
        self.assertFalse(data["aborted"])
        self.assertTrue(data["analysis"]["passed"], data["analysis"])
        self.assertTrue(data["analysis"]["left_sync"])
        self.assertTrue(data["analysis"]["right_sync"])

    def test_not_lifted_never_drives(self):
        rover = FakeRover()
        with self.assertRaises(SyncAbort):
            run_test(rover, prompt_fn=scripted(["no"]), sleep_fn=lambda s: None)
        self.assertEqual([c for c in rover.calls if c != ("stop",)], [])

    def test_abort_at_stage_prompt_stops_and_partial(self):
        rover = FakeRover()
        answers = ["LIFTED", "", "F", "S", "B", "S", "q"]  # RL reversed, then abort
        with self.assertRaises(SyncAbort) as cm:
            run_test(rover, prompt_fn=scripted(answers), sleep_fn=lambda s: None)
        self.assertEqual(len(cm.exception.partial_result.stages), 1)
        self.assertTrue(cm.exception.partial_result.aborted)
        # first (left fwd) stage was recorded with RL backwards
        obs = cm.exception.partial_result.stages[0]["observed"]
        self.assertEqual(obs["RL"], "B")

    def test_invalid_direction_answer_reprompts(self):
        rover = FakeRover()
        answers = ["LIFTED", "", "huh", "F", "S", "F", "S",
                   "", "S", "F", "S", "F", "", "B", "S", "B", "S",
                   "", "S", "B", "S", "B"]
        result = run_test(rover, prompt_fn=scripted(answers), sleep_fn=lambda s: None)
        self.assertTrue(result.to_dict()["analysis"]["passed"])


class AnalyseTests(unittest.TestCase):
    def _analysis(self, per_stage):
        stages = []
        for stage in build_stages(150):
            stages.append({"name": stage.name,
                           "active_wheels": list(stage.active_wheels),
                           "observed": per_stage[stage.name]})
        return analyse_stages(stages)

    def test_parse_direction(self):
        self.assertEqual(parse_direction("forward"), "F")
        self.assertEqual(parse_direction(" B "), "B")
        self.assertEqual(parse_direction("stopped"), "stopped")
        self.assertIsNone(parse_direction("huh"))

    def test_one_reversed_left_wheel(self):
        a = self._analysis({
            "left_forward": {"FL": "F", "FR": "stopped", "RL": "B", "RR": "stopped"},
            "right_forward": {"FL": "stopped", "FR": "F", "RL": "stopped", "RR": "F"},
            "left_reverse": {"FL": "B", "FR": "stopped", "RL": "F", "RR": "stopped"},
            "right_reverse": {"FL": "stopped", "FR": "B", "RL": "stopped", "RR": "B"},
        })
        self.assertFalse(a["passed"])
        self.assertFalse(a["left_sync"])
        self.assertTrue(a["right_sync"])
        self.assertEqual(a["reversed_wheels"], ["RL"])

    def test_dead_wheel_and_unexpected_motion(self):
        a = self._analysis({
            "left_forward": {"FL": "F", "FR": "B", "RL": "F", "RR": "stopped"},
            "right_forward": {"FL": "stopped", "FR": "stopped", "RL": "stopped", "RR": "F"},
            "left_reverse": {"FL": "B", "FR": "stopped", "RL": "B", "RR": "stopped"},
            "right_reverse": {"FL": "stopped", "FR": "stopped", "RL": "stopped", "RR": "B"},
        })
        self.assertFalse(a["passed"])
        self.assertEqual(a["stopped_wheels"], ["FR"])
        self.assertEqual(a["unexpected_motion_wheels"], ["FR"])


class MainTests(unittest.TestCase):
    def test_main_writes_json_and_returns_0_when_healthy(self):
        with tempfile.TemporaryDirectory() as td:
            out = str(Path(td) / "result.json")
            rover = FakeRover()
            code = main(["--out", out], rover=rover,
                        prompt_fn=scripted(HEALTHY), sleep_fn=lambda s: None)
            self.assertEqual(code, 0)
            data = json.loads(Path(out).read_text())
            self.assertTrue(data["analysis"]["passed"])
            self.assertEqual(len(data["stages"]), 4)

    def test_main_returns_1_when_a_wheel_is_reversed(self):
        answers = ["LIFTED",
                   "", "F", "S", "B", "S", "", "S", "F", "S", "F",
                   "", "B", "S", "F", "S", "", "S", "B", "S", "B"]
        with tempfile.TemporaryDirectory() as td:
            out = str(Path(td) / "result.json")
            code = main(["--out", out], rover=FakeRover(),
                        prompt_fn=scripted(answers), sleep_fn=lambda s: None)
            self.assertEqual(code, 1)
            data = json.loads(Path(out).read_text())
            self.assertEqual(data["analysis"]["reversed_wheels"], ["RL"])


class _GateRover:  # not SimHardware -> gate applies
    connected = True

    def __init__(self):
        self.motor_calls: list[tuple] = []
        self.cleared = False

    def clear_estop(self):
        self.cleared = True

    def set_motors(self, left, right, dt=None):
        self.motor_calls.append((left, right))

    def stop(self):
        pass


class _GateLidar:
    def latest_scan(self):
        return LidarScan([])


class SyncGateTests(unittest.TestCase):
    def test_strict_verified_parser(self):
        self.assertTrue(_wheel_sync_verified({"robot": {"wheel_sync_verified": True}}))
        self.assertTrue(_wheel_sync_verified({"robot": {"wheel_sync_verified": 1}}))
        self.assertFalse(_wheel_sync_verified({"robot": {"wheel_sync_verified": "yes"}}))
        self.assertFalse(_wheel_sync_verified({"robot": {}}))
        self.assertFalse(_wheel_sync_verified({}))

    def _nav(self, verified):
        cfg = copy.deepcopy(load_config())
        cfg["robot"]["wheel_sync_verified"] = verified
        cfg["destinations"] = {"here": {"name": "Here",
                                        "x": cfg["start_pose"]["x"],
                                        "y": cfg["start_pose"]["y"]}}
        rover = _GateRover()
        return TourNavigator(cfg, rover, _GateLidar()), rover

    def test_unverified_real_rover_refuses_to_drive(self):
        nav, rover = self._nav(False)
        nav.start("here")
        if nav._thread:
            nav._thread.join(2.0)
        snap = nav.snapshot()
        self.assertEqual(snap["state"], "error")
        self.assertIn("Wheel sync", snap["detail"])
        self.assertEqual(rover.motor_calls, [])
        self.assertFalse(rover.cleared)

    def test_verified_real_rover_proceeds(self):
        nav, rover = self._nav(True)
        nav.start("here")  # destination == start pose -> arrived, no motors
        if nav._thread:
            nav._thread.join(2.0)
        self.assertEqual(nav.snapshot()["state"], "arrived")


if __name__ == "__main__":
    unittest.main(verbosity=2)
