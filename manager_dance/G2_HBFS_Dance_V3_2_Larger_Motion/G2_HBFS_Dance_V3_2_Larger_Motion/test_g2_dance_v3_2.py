#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""V3.2 离线回归测试；不导入 agibot_gdk，不连接机器人。"""

from __future__ import annotations

import math
import tempfile
import unittest
import wave
from pathlib import Path

import g2_harder_better_faster_stronger_dance_v3_2 as dance


class FakeReq:
    pass


class FakeRes:
    kSuccess = 0


class FakeGdk:
    GDKRes = FakeRes
    JointServoControlReq = FakeReq


class TrackingRobot:
    def __init__(self, names, positions, follow=True, result=0):
        self.names = list(names)
        self.positions = list(positions)
        self.follow = follow
        self.result = result
        self.requests = []

    def joint_servo_control(self, request, enable_low_latency=False):
        self.requests.append(request)
        if self.follow:
            self.names = list(request.joint_names)
            self.positions = list(request.joint_positions)
        return self.result

    def get_joint_states(self):
        return {
            "nums": len(self.names),
            "states": [
                {
                    "name": name,
                    "motor_position": position,
                    "error_code": 0,
                }
                for name, position in zip(self.names, self.positions)
            ],
        }


class V32Tests(unittest.TestCase):
    def test_default_plan_contract(self):
        plan = dance.build_plan(
            dance.REFERENCE_BASELINE,
            dance.REFERENCE_LIMITS,
            dance.DanceConfig(),
        )
        self.assertEqual(len(plan.positions), 3001)
        self.assertTrue(all(len(pose) == 22 for pose in plan.positions))
        self.assertTrue(all(math.isfinite(v) for pose in plan.positions for v in pose))
        self.assertEqual(plan.summary["version"], "3.2.0")
        self.assertEqual(plan.summary["config"]["amplitude"], 0.55)
        peaks = plan.summary["peak_abs_offset_rad"]
        self.assertGreaterEqual(max(peaks[name] for name in dance.ARM_JOINTS), 0.14)

    def test_micro_groups_are_isolated(self):
        expected = {"arms": 14, "waist": 5, "head": 3}
        for group, count in expected.items():
            names, target = dance.micro_target(
                group, dance.REFERENCE_BASELINE, dance.REFERENCE_LIMITS
            )
            self.assertEqual(len(names), count)
            self.assertEqual(len(target), count)
            self.assertEqual(names, dance.motion_group_joints(group))

    def test_servo_request_contains_only_arms(self):
        names, target = dance.micro_target(
            "arms", dance.REFERENCE_BASELINE, dance.REFERENCE_LIMITS
        )
        robot = TrackingRobot(names, [0.0] * len(names))
        dance.send_servo(robot, FakeGdk, names, target)
        self.assertEqual(robot.requests[-1].joint_names, dance.ARM_JOINTS)
        self.assertEqual(len(robot.requests[-1].joint_positions), 14)

    def test_servo_input_validation(self):
        robot = TrackingRobot(["j1"], [0.0])
        with self.assertRaises(ValueError):
            dance.send_servo(robot, FakeGdk, ["j1"], [])
        with self.assertRaises(ValueError):
            dance.send_servo(robot, FakeGdk, ["j1"], [float("nan")])
        with self.assertRaises(ValueError):
            dance.send_servo(robot, FakeGdk, ["j1", "j1"], [0.0, 0.0])

    def test_gdk_result_normalization(self):
        self.assertTrue(dance.gdk_result_is_success(0, FakeGdk))
        self.assertTrue(dance.gdk_result_is_success(True, FakeGdk))
        self.assertFalse(dance.gdk_result_is_success(1, FakeGdk))
        self.assertFalse(dance.gdk_result_is_success(False, FakeGdk))
        self.assertFalse(dance.gdk_result_is_success("success", FakeGdk))

    def test_runtime_relaunch_clears_env_positional_parameter(self):
        args, env = dance.build_gdk_relaunch(["preflight"])
        self.assertEqual(args[0:2], ["/bin/bash", "-c"])
        self.assertIn("set --\nsource", args[2])
        self.assertEqual(args[-1], "preflight")
        self.assertEqual(env["G2_DANCE_V3_RUNTIME_READY"], "1")

    def test_extract_named_state_rejects_error_code(self):
        states = {
            "states": [{"name": "j1", "motor_position": 0.0, "error_code": 7}]
        }
        with self.assertRaises(RuntimeError):
            dance.extract_named_state(states, ["j1"])

    def test_feedback_tracking_success(self):
        robot = TrackingRobot(["j1"], [0.0], follow=True)
        policy = dance.FeedbackPolicy(
            ("j1",), interval_s=0.0, grace_s=0.0,
            max_tracking_error_rad=0.01, max_consecutive_errors=1,
        )
        stats = dance.execute_position_sequence(
            robot, FakeGdk, ["j1"], [[0.01], [0.02]], 100.0,
            dance.StopState(), feedback_policy=policy,
        )
        self.assertEqual(stats["sent_servo_points"], 2)
        self.assertEqual(stats["feedback_samples"], 2)
        self.assertEqual(stats["max_tracking_error_rad"], 0.0)

    def test_feedback_tracking_failure_aborts(self):
        robot = TrackingRobot(["j1"], [0.0], follow=False)
        policy = dance.FeedbackPolicy(
            ("j1",), interval_s=0.0, grace_s=0.0,
            max_tracking_error_rad=0.05, max_consecutive_errors=1,
        )
        with self.assertRaisesRegex(RuntimeError, "跟踪误差"):
            dance.execute_position_sequence(
                robot, FakeGdk, ["j1"], [[0.20]], 100.0,
                dance.StopState(), feedback_policy=policy,
            )

    def test_safe_hold_uses_live_position(self):
        robot = TrackingRobot(["j1"], [0.123], follow=True)
        result = dance.safe_hold_current_position(
            robot, FakeGdk, ["j1"], duration_s=0.01
        )
        self.assertTrue(result["confirmed"])
        self.assertEqual(robot.requests[-1].joint_positions, [0.123])

    def test_quick_self_test(self):
        # Avoid a report write in this unit test; the command's report path is tested by CLI.
        original = dance.write_report
        try:
            dance.write_report = lambda *args, **kwargs: None
            report = dance.quick_self_test_command()
        finally:
            dance.write_report = original
        self.assertEqual(report["passed"], report["total"])
        self.assertGreaterEqual(report["total"], 19)

    def test_audio_inspection_accepts_required_pcm_wav(self):
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / "test.wav"
            with wave.open(str(path), "wb") as wav_file:
                wav_file.setnchannels(2)
                wav_file.setsampwidth(2)
                wav_file.setframerate(48000)
                wav_file.writeframes(b"\x00\x00\x00\x00" * 48000)
            metadata = dance.inspect_audio_file(path, expected_duration_s=1.0)
            self.assertTrue(metadata["valid"])
            self.assertEqual(metadata["channels"], 2)
            self.assertEqual(metadata["frame_rate_hz"], 48000)

    def test_audio_inspection_rejects_missing_file(self):
        with self.assertRaises(FileNotFoundError):
            dance.inspect_audio_file(Path("/definitely/missing/hbfs.wav"))

    def test_default_audio_path_is_package_relative(self):
        expected = dance.PACKAGE_DIR / "media" / "hbfs_chorus_30s.wav"
        self.assertEqual(Path(dance.DEFAULT_AUDIO_PATH), expected)

    def test_chassis_control_failure_has_actionable_message(self):
        class FailingPnc:
            def request_chassis_control(self, _mode):
                raise RuntimeError("busy")

        with self.assertRaisesRegex(RuntimeError, "PNC"):
            dance.request_chassis_control_checked(FailingPnc(), FakeGdk)


if __name__ == "__main__":
    unittest.main(verbosity=2)
