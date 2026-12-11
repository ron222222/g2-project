#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""G2 Dance V3 deterministic offline + mock-GDK integration tests."""

from __future__ import annotations

import ast
import importlib.util
import json
import math
import os
import shutil
import struct
import sys
import tempfile
import threading
import unittest
import wave
from pathlib import Path
from unittest.mock import patch


ROOT = Path(__file__).resolve().parents[1]
PROGRAM = ROOT / "g2_harder_better_faster_stronger_dance_v3.py"
SPEC = importlib.util.spec_from_file_location("g2_dance_v3_under_test", PROGRAM)
v3 = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = v3
assert SPEC.loader is not None
SPEC.loader.exec_module(v3)


class FakeVector:
    def __init__(self) -> None:
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0


class FakeTwist:
    def __init__(self) -> None:
        self.linear = FakeVector()
        self.angular = FakeVector()


class FakeJointServoControlReq:
    def __init__(self) -> None:
        self.control_period = 0.0
        self.joint_names = []
        self.joint_positions = []
        self.joint_velocities = []


class FakeRobot:
    def __init__(self, owner: "FakeGDK") -> None:
        self.owner = owner
        self.positions = dict(v3.REFERENCE_BASELINE)
        self.error_codes = {name: 0 for name in v3.ALL_JOINTS}
        self.servo_calls = []
        self.fail_after = None
        self.return_code = 0
        self.missing_joint = None
        self.whole_body_overrides = {}

    def get_joint_states(self):
        states = []
        for name in v3.ALL_JOINTS:
            if name == self.missing_joint:
                continue
            states.append({
                "name": name,
                "motor_position": self.positions[name],
                "motor_velocity": 0.0,
                "error_code": self.error_codes[name],
            })
        return {"timestamp": 1, "nums": len(states), "states": states}

    def get_joint_limits(self):
        return json.loads(json.dumps(v3.REFERENCE_LIMITS))

    def get_whole_body_status(self):
        status = {
            "right_arm_error": 0,
            "left_arm_error": 0,
            "waist_error": 0,
            "neck_error": 0,
            "chassis_error": 0,
            "right_arm_estop": False,
            "left_arm_estop": False,
        }
        status.update(self.whole_body_overrides)
        return status

    def joint_servo_control(self, req, enable_low_latency=False):
        if enable_low_latency is not False:
            raise AssertionError("V3 must not enable low-latency mode")
        if list(req.joint_names) != list(v3.ALL_JOINTS):
            raise AssertionError("unexpected joint order")
        if len(req.joint_positions) != 22:
            raise AssertionError("expected 22 joint positions")
        if req.joint_velocities != []:
            raise AssertionError("reserved velocities must be empty")
        if not math.isclose(req.control_period, v3.SERVO_CONTROL_PERIOD_S):
            raise AssertionError("unexpected control period")
        if self.fail_after is not None and len(self.servo_calls) >= self.fail_after:
            raise RuntimeError("injected servo failure")
        for name, value in zip(req.joint_names, req.joint_positions):
            limit = v3.REFERENCE_LIMITS[name]
            if not (limit["min"] <= value <= limit["max"]):
                raise AssertionError(f"mock received out-of-limit target: {name}")
            self.positions[name] = float(value)
        self.servo_calls.append({
            "positions": list(req.joint_positions),
            "enable_low_latency": enable_low_latency,
        })
        return 0


class FakePnc:
    def __init__(self) -> None:
        self.request_modes = []
        self.twists = []

    def request_chassis_control(self, mode):
        self.request_modes.append(mode)

    def move_chassis(self, twist):
        self.twists.append({
            "linear": (twist.linear.x, twist.linear.y, twist.linear.z),
            "angular": (twist.angular.x, twist.angular.y, twist.angular.z),
        })


class FakeInteraction:
    def __init__(self) -> None:
        self.audio_switches = []
        self.volumes = []
        self.audio_paths = []

    def set_audio_switch(self, value):
        self.audio_switches.append(bool(value))

    def set_volume(self, value):
        self.volumes.append(int(value))

    def play_audio(self, path):
        self.audio_paths.append(str(path))


class FakeGDK:
    class GDKRes:
        kSuccess = "SUCCESS"

    JointServoControlReq = FakeJointServoControlReq
    Twist = FakeTwist

    def __init__(self) -> None:
        self.robot = FakeRobot(self)
        self.pnc = FakePnc()
        self.interaction = FakeInteraction()
        self.init_calls = 0
        self.release_calls = 0

    def gdk_init(self):
        self.init_calls += 1
        return self.GDKRes.kSuccess

    def gdk_release(self):
        self.release_calls += 1
        return self.GDKRes.kSuccess

    def Robot(self):
        return self.robot

    def Pnc(self):
        return self.pnc

    def Interaction(self):
        return self.interaction


class FakeClock:
    def __init__(self) -> None:
        self.now = 1000.0
        self.lock = threading.Lock()

    def monotonic(self):
        with self.lock:
            return self.now

    def sleep(self, seconds):
        with self.lock:
            self.now += max(0.0, float(seconds))

    def sleep_until(self, target, stop_event=None):
        if stop_event is not None and stop_event.is_set():
            return False
        with self.lock:
            if target > self.now:
                self.now = float(target)
        return stop_event is None or not stop_event.is_set()


class ExecIntercept(RuntimeError):
    pass


class DanceV3Tests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.tmp_path = Path(self.tmp.name)

    def tearDown(self):
        self.tmp.cleanup()

    def test_01_python_310_grammar_and_static_safety_markers(self):
        source = PROGRAM.read_text(encoding="utf-8")
        ast.parse(source, filename=str(PROGRAM), feature_version=(3, 10))
        self.assertIn("ENABLE_REAL_MOTION = False", source)
        self.assertNotIn("enable_low_latency=True", source)
        self.assertNotIn("execute_trajectory(", source)

    def test_02_joint_contract_is_exact_and_unique(self):
        self.assertEqual(len(v3.ALL_JOINTS), 22)
        self.assertEqual(len(set(v3.ALL_JOINTS)), 22)
        self.assertEqual(set(v3.ALL_JOINTS), set(v3.REFERENCE_BASELINE))
        self.assertEqual(set(v3.ALL_JOINTS), set(v3.REFERENCE_LIMITS))

    def test_03_plan_parameter_matrix_and_phase_boundaries(self):
        for bpm in (60.0, 123.0, 180.0):
            for amplitude in (0.05, 0.20, 0.60):
                cfg = v3.DanceConfig(bpm=bpm, amplitude=amplitude)
                plan = v3.build_plan(v3.REFERENCE_BASELINE, v3.REFERENCE_LIMITS, cfg)
                self.assertEqual(len(plan.times), 3001)
                self.assertTrue(all(len(row) == 22 for row in plan.positions))
                self.assertEqual(plan.phases[0], "FRONT_GREETING_DANCE")
                self.assertEqual(plan.phases[1000], "LEFT_TURN_DANCE")
                self.assertEqual(plan.phases[1500], "RIGHT_TURN_DANCE")
                self.assertEqual(plan.phases[2000], "FRONT_CLIMAX")
                self.assertEqual(plan.phases[2700], "FINAL_POSE")
                self.assertGreater(
                    min(plan.summary["minimum_limit_margin_after_reserved_margin_rad"].values()), 0
                )

    def test_04_plan_obeys_group_velocity_and_acceleration_limits(self):
        plan = v3.build_plan(
            v3.REFERENCE_BASELINE, v3.REFERENCE_LIMITS,
            v3.DanceConfig(bpm=180.0, amplitude=0.60),
        )
        velocity = plan.summary["peak_velocity_rad_s"]
        acceleration = plan.summary["peak_acceleration_rad_s2"]
        self.assertLessEqual(max(velocity[n] for n in v3.WAIST_JOINTS + v3.HEAD_JOINTS), 0.180001)
        self.assertLessEqual(max(velocity[n] for n in v3.ARM_JOINTS), 0.350001)
        self.assertLessEqual(max(acceleration[n] for n in v3.WAIST_JOINTS), 1.000001)
        self.assertLessEqual(max(acceleration[n] for n in v3.HEAD_JOINTS), 1.200001)
        self.assertLessEqual(max(acceleration[n] for n in v3.ARM_JOINTS), 2.500001)

    def test_05_chassis_profile_integrates_to_zero_and_has_expected_signs(self):
        dt = 0.001
        net = sum(v3.chassis_angular_z(i * dt) * dt for i in range(int(30 / dt)))
        self.assertAlmostEqual(net, 0.0, places=5)
        self.assertGreater(v3.chassis_angular_z(11.25), 0.0)
        self.assertLess(v3.chassis_angular_z(16.75), 0.0)
        self.assertGreater(v3.chassis_angular_z(21.25), 0.0)
        self.assertEqual(v3.chassis_angular_z(5.0), 0.0)

    def test_06_invalid_config_and_limit_violation_are_rejected(self):
        class Args:
            bpm = 123.0
            amplitude = 0.61
            motion_delay = 0.15
            countdown = 5.0
            volume = 35
        with self.assertRaises(ValueError):
            v3.make_config(Args())
        limits = json.loads(json.dumps(v3.REFERENCE_LIMITS))
        limits["idx13_head_joint3"]["max"] = v3.REFERENCE_BASELINE["idx13_head_joint3"] + 0.04
        with self.assertRaises(RuntimeError):
            v3.build_plan(v3.REFERENCE_BASELINE, limits, v3.DanceConfig())

    def test_07_live_preflight_is_read_only(self):
        fake = FakeGDK()
        baseline, limits, plan, report = v3.live_preflight(fake.robot, v3.DanceConfig())
        self.assertEqual(len(baseline), 22)
        self.assertEqual(len(limits), 22)
        self.assertEqual(len(plan.positions), 3001)
        self.assertEqual(report["mode"], "LIVE_PREFLIGHT_READ_ONLY_NO_MOTION")
        self.assertEqual(fake.robot.servo_calls, [])
        self.assertEqual(fake.pnc.twists, [])
        self.assertEqual(fake.interaction.audio_paths, [])

    def test_08_preflight_command_initializes_releases_and_writes_report(self):
        fake = FakeGDK()
        output = self.tmp_path / "preflight.json"
        with patch.object(v3, "import_gdk", return_value=fake):
            v3.preflight_command(v3.DanceConfig(), output)
        self.assertEqual(fake.init_calls, 1)
        self.assertEqual(fake.release_calls, 1)
        payload = json.loads(output.read_text(encoding="utf-8"))
        self.assertEqual(payload["mode"], "LIVE_PREFLIGHT_READ_ONLY_NO_MOTION")
        self.assertEqual(fake.robot.servo_calls, [])

    def test_09_preflight_rejects_missing_joint_and_nonzero_errors(self):
        fake = FakeGDK()
        fake.robot.missing_joint = v3.ALL_JOINTS[-1]
        with self.assertRaises(RuntimeError):
            v3.live_preflight(fake.robot, v3.DanceConfig())
        fake = FakeGDK()
        fake.robot.error_codes[v3.ALL_JOINTS[0]] = 7
        with self.assertRaises(RuntimeError):
            v3.live_preflight(fake.robot, v3.DanceConfig())
        fake = FakeGDK()
        fake.robot.whole_body_overrides["chassis_error"] = 9
        with self.assertRaises(RuntimeError):
            v3.live_preflight(fake.robot, v3.DanceConfig())

    def test_10_send_servo_uses_ordinary_mode_and_exact_contract(self):
        fake = FakeGDK()
        pose = [v3.REFERENCE_BASELINE[n] for n in v3.ALL_JOINTS]
        v3.send_servo(fake.robot, fake, pose)
        self.assertEqual(len(fake.robot.servo_calls), 1)
        self.assertFalse(fake.robot.servo_calls[0]["enable_low_latency"])

    def test_11_zero_chassis_only_sends_zero_vectors(self):
        fake = FakeGDK()
        clock = FakeClock()
        with patch.object(v3.time, "sleep", side_effect=clock.sleep):
            v3.zero_chassis(fake.pnc, fake, repeats=4)
        self.assertEqual(len(fake.pnc.twists), 4)
        for twist in fake.pnc.twists:
            self.assertEqual(twist["linear"], (0.0, 0.0, 0.0))
            self.assertEqual(twist["angular"], (0.0, 0.0, 0.0))

    def test_12_micro_targets_all_groups_stay_inside_reserved_limits(self):
        for group in ("arms", "waist", "head"):
            target = v3.micro_target(group, v3.REFERENCE_BASELINE, v3.REFERENCE_LIMITS)
            self.assertEqual(len(target), 22)
            for name, value in zip(v3.ALL_JOINTS, target):
                self.assertGreaterEqual(value, v3.REFERENCE_LIMITS[name]["min"] + v3.LIMIT_MARGIN_RAD)
                self.assertLessEqual(value, v3.REFERENCE_LIMITS[name]["max"] - v3.LIMIT_MARGIN_RAD)

    def test_13_real_motion_gate_blocks_default_and_wrong_token(self):
        with patch.object(v3, "ENABLE_REAL_MOTION", False):
            with self.assertRaises(RuntimeError):
                v3.require_motion_gate("EXECUTE_V3_MICRO_TEST")
        with patch.object(v3, "ENABLE_REAL_MOTION", True), patch("builtins.input", return_value="yes"):
            with self.assertRaises(RuntimeError):
                v3.require_motion_gate("EXECUTE_V3_MICRO_TEST")

    def test_14_micro_test_orchestration_for_all_groups(self):
        for group in ("arms", "waist", "head"):
            fake = FakeGDK()
            clock = FakeClock()
            report_dir = self.tmp_path / group
            with patch.object(v3, "ENABLE_REAL_MOTION", True), \
                 patch("builtins.input", return_value="EXECUTE_V3_MICRO_TEST"), \
                 patch.object(v3, "import_gdk", return_value=fake), \
                 patch.object(v3, "REPORT_DIR", report_dir), \
                 patch.object(v3.time, "monotonic", side_effect=clock.monotonic), \
                 patch.object(v3.time, "sleep", side_effect=clock.sleep), \
                 patch.object(v3, "sleep_until", side_effect=clock.sleep_until):
                v3.micro_test_command(group, v3.DanceConfig(amplitude=0.20))
            self.assertEqual(fake.init_calls, 1)
            self.assertEqual(fake.release_calls, 1)
            self.assertEqual(len(fake.robot.servo_calls), 301)
            reports = list(report_dir.glob("*.json"))
            self.assertEqual(len(reports), 1)
            self.assertEqual(json.loads(reports[0].read_text())["mode"], "REAL_MOTION_MICRO_TEST")

    def test_15_chassis_test_orchestration_left_and_right(self):
        signs = {}
        for direction in ("left", "right"):
            fake = FakeGDK()
            clock = FakeClock()
            report_dir = self.tmp_path / direction
            with patch.object(v3, "ENABLE_REAL_MOTION", True), \
                 patch("builtins.input", return_value="EXECUTE_V3_CHASSIS_TEST"), \
                 patch.object(v3, "import_gdk", return_value=fake), \
                 patch.object(v3, "REPORT_DIR", report_dir), \
                 patch.object(v3.time, "monotonic", side_effect=clock.monotonic), \
                 patch.object(v3.time, "sleep", side_effect=clock.sleep), \
                 patch.object(v3, "sleep_until", side_effect=clock.sleep_until):
                v3.chassis_test_command(direction)
            moving = [x["angular"][2] for x in fake.pnc.twists if abs(x["angular"][2]) > 1e-9]
            self.assertTrue(moving)
            signs[direction] = math.copysign(1.0, moving[len(moving) // 2])
            self.assertEqual(fake.pnc.twists[-1]["angular"], (0.0, 0.0, 0.0))
            self.assertEqual(fake.release_calls, 1)
        self.assertEqual(signs["left"], 1.0)
        self.assertEqual(signs["right"], -1.0)

    def test_16_full_show_mock_success_path(self):
        fake = FakeGDK()
        clock = FakeClock()
        report_dir = self.tmp_path / "show_success"
        audio = "/home/agi/gdk_resources/media_pack/hbfs_chorus_30s.wav"
        cfg = v3.DanceConfig(amplitude=0.20, countdown_s=0.0, motion_delay_s=0.0)
        with patch.object(v3, "ENABLE_REAL_MOTION", True), \
             patch("builtins.input", return_value="EXECUTE_G2_DANCE_V3"), \
             patch.object(v3, "import_gdk", return_value=fake), \
             patch.object(v3, "REPORT_DIR", report_dir), \
             patch.object(v3.time, "monotonic", side_effect=clock.monotonic), \
             patch.object(v3.time, "sleep", side_effect=clock.sleep), \
             patch.object(v3, "sleep_until", side_effect=clock.sleep_until):
            v3.show_command(audio, cfg)
        self.assertEqual(fake.init_calls, 1)
        self.assertEqual(fake.release_calls, 1)
        self.assertEqual(len(fake.robot.servo_calls), 3001 + 301)
        self.assertEqual(fake.interaction.audio_paths, [audio])
        self.assertEqual(fake.interaction.volumes, [35])
        self.assertEqual(fake.pnc.request_modes, [0])
        self.assertEqual(fake.pnc.twists[-1]["angular"], (0.0, 0.0, 0.0))
        reports = list(report_dir.glob("*.json"))
        self.assertEqual(len(reports), 1)
        payload = json.loads(reports[0].read_text())
        self.assertEqual(payload["mode"], "REAL_MOTION_FULL_SHOW")
        self.assertTrue(payload["normal_complete"])

    def test_17_full_show_mock_failure_stops_chassis_and_audio(self):
        fake = FakeGDK()
        fake.robot.fail_after = 20
        clock = FakeClock()
        report_dir = self.tmp_path / "show_failure"
        cfg = v3.DanceConfig(amplitude=0.20, countdown_s=0.0, motion_delay_s=0.0)
        with patch.object(v3, "ENABLE_REAL_MOTION", True), \
             patch("builtins.input", return_value="EXECUTE_G2_DANCE_V3"), \
             patch.object(v3, "import_gdk", return_value=fake), \
             patch.object(v3, "REPORT_DIR", report_dir), \
             patch.object(v3.time, "monotonic", side_effect=clock.monotonic), \
             patch.object(v3.time, "sleep", side_effect=clock.sleep), \
             patch.object(v3, "sleep_until", side_effect=clock.sleep_until):
            with self.assertRaises(RuntimeError):
                v3.show_command("/home/agi/gdk_resources/media_pack/hbfs_chorus_30s.wav", cfg)
        self.assertEqual(fake.release_calls, 1)
        self.assertEqual(fake.pnc.twists[-1]["angular"], (0.0, 0.0, 0.0))
        self.assertIn(False, fake.interaction.audio_switches)
        reports = list(report_dir.glob("*.json"))
        self.assertEqual(len(reports), 1)
        payload = json.loads(reports[0].read_text())
        self.assertEqual(payload["mode"], "REAL_MOTION_FULL_SHOW_ABORTED")
        self.assertFalse(payload["normal_complete"])

    def test_18_gdk_runtime_bootstrap_builds_expected_exec_environment(self):
        original = os.environ.pop("G2_DANCE_V3_RUNTIME_READY", None)
        calls = []
        try:
            def intercepted(file, args, env):
                calls.append((file, args, env))
                raise ExecIntercept("captured")
            with patch.object(Path, "exists", return_value=True), \
                 patch.object(os, "execvpe", side_effect=intercepted):
                with self.assertRaises(ExecIntercept):
                    v3.ensure_gdk_runtime(["preflight"])
            self.assertEqual(calls[0][0], "/bin/bash")
            joined = " ".join(calls[0][1])
            self.assertIn("LD_PRELOAD=/lib/x86_64-linux-gnu/libexpat.so.1", joined)
            self.assertIn("gdk_compat_test", joined)
            self.assertIn("/usr/bin/python3.10", joined)
            self.assertEqual(calls[0][2]["G2_DANCE_V3_RUNTIME_READY"], "1")
        finally:
            os.environ.pop("G2_DANCE_V3_RUNTIME_READY", None)
            if original is not None:
                os.environ["G2_DANCE_V3_RUNTIME_READY"] = original

    def test_19_prepare_audio_with_synthetic_wave(self):
        if shutil.which("ffmpeg") is None:
            self.skipTest("ffmpeg not installed")
        source = self.tmp_path / "source.wav"
        output = self.tmp_path / "clip.wav"
        sample_rate = 44100
        with wave.open(str(source), "wb") as w:
            w.setnchannels(1)
            w.setsampwidth(2)
            w.setframerate(sample_rate)
            frames = bytearray()
            for i in range(sample_rate):
                value = int(8000 * math.sin(2 * math.pi * 440 * i / sample_rate))
                frames.extend(struct.pack("<h", value))
            w.writeframes(bytes(frames))
        v3.prepare_audio(source, 0.10, output, 0.50)
        with wave.open(str(output), "rb") as w:
            self.assertEqual(w.getframerate(), 48000)
            self.assertEqual(w.getnchannels(), 2)
            self.assertEqual(w.getsampwidth(), 2)
            self.assertTrue(23500 <= w.getnframes() <= 24500)

    def test_20_interactive_default_and_report_json_round_trip(self):
        with patch("builtins.input", return_value=""):
            self.assertEqual(v3.interactive_argv(), ["dry-run"])
        report = self.tmp_path / "dry.json"
        rc = v3.main(["dry-run", "--amplitude", "0.20", "--output", str(report)])
        self.assertEqual(rc, 0)
        payload = json.loads(report.read_text(encoding="utf-8"))
        self.assertEqual(payload["joint_count"], 22)
        self.assertEqual(payload["trajectory_points"], 3001)
        self.assertEqual(payload["mode"], "OFFLINE_REFERENCE_SNAPSHOT_NO_GDK_NO_MOTION")


if __name__ == "__main__":
    unittest.main(verbosity=2)
