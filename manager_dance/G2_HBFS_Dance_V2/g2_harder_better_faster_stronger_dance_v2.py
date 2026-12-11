#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
G2 30-second dance + music for GDK SDK 4.1.5.

Design goals
------------
* Music: play a user-supplied/licensed 30 s WAV chorus clip through G2.
* Motion: beat-synchronised arm/head/waist trajectory plus chassis turns.
* Safety: dry-run by default through an explicit subcommand; robot execution
  requires two acknowledgement flags, validates robot state/joints/limits, and
  always sends a zero chassis command during cleanup.

The choreography uses the 22 documented motion joints:
5 waist + 3 head + 7 left arm + 7 right arm.

IMPORTANT: Joint axes and collision margins must be verified on the actual G2.
Start with --amplitude 0.20 at low volume in a cleared test area.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, Iterable, List, Mapping, MutableMapping, Sequence, Tuple


DURATION_S = 30.0
DEFAULT_BPM = 123.0

WAIST_JOINTS = [f"idx0{i}_body_joint{i}" for i in range(1, 6)]
HEAD_JOINTS = ["idx11_head_joint1", "idx12_head_joint2", "idx13_head_joint3"]
LEFT_ARM_JOINTS = [f"idx2{i}_arm_l_joint{i}" for i in range(1, 8)]
RIGHT_ARM_JOINTS = [f"idx6{i}_arm_r_joint{i}" for i in range(1, 8)]
ALL_JOINTS = WAIST_JOINTS + HEAD_JOINTS + LEFT_ARM_JOINTS + RIGHT_ARM_JOINTS

# Maximum offset from the captured starting posture at amplitude=1.0.
# Values are intentionally conservative and still require real-robot validation.
MAX_OFFSET_RAD: Dict[str, float] = {
    **{name: 0.16 for name in WAIST_JOINTS},
    **{name: 0.18 for name in HEAD_JOINTS},
    **{name: 0.30 for name in LEFT_ARM_JOINTS + RIGHT_ARM_JOINTS},
}


@dataclass(frozen=True)
class DanceConfig:
    duration_s: float = DURATION_S
    bpm: float = DEFAULT_BPM
    amplitude: float = 0.45
    motion_delay_s: float = 0.15
    countdown_s: float = 3.0
    volume: int = 65
    limit_margin_rad: float = 0.05
    chassis_rate_hz: float = 20.0

    @property
    def beat_s(self) -> float:
        return 60.0 / self.bpm


@dataclass
class RuntimeState:
    stop_event: threading.Event
    errors: List[str]
    lock: threading.Lock

    def fail(self, where: str, exc: BaseException) -> None:
        with self.lock:
            self.errors.append(f"{where}: {type(exc).__name__}: {exc}")
        self.stop_event.set()


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def _smoothstep(x: float) -> float:
    x = _clamp(x, 0.0, 1.0)
    return x * x * (3.0 - 2.0 * x)


def _phase_name(t: float) -> str:
    if t < 10.0:
        return "front_1"
    if t < 15.0:
        return "turn_left_dance"
    if t < 20.0:
        return "turn_right_dance"
    if t < 27.0:
        return "front_2_climax"
    return "final_pose"


def _offsets_at(t: float, cfg: DanceConfig) -> Dict[str, float]:
    """Return joint offsets (radians) from the captured starting posture."""
    beat = 2.0 * math.pi * t / cfg.beat_s
    groove = math.sin(beat)
    counter = math.sin(beat + math.pi)
    half = math.sin(beat / 2.0)
    quarter = math.sin(beat / 4.0)
    phase = _phase_name(t)

    # Phase intensity keeps the climax more energetic while remaining bounded.
    intensity = {
        "front_1": 0.72,
        "turn_left_dance": 0.78,
        "turn_right_dance": 0.78,
        "front_2_climax": 1.00,
        "final_pose": 0.0,
    }[phase]

    # Greeting/extension builds during the first two seconds then blends out.
    greeting = 0.0
    if t < 2.0:
        greeting = _smoothstep(t / 1.2)
    elif t < 4.0:
        greeting = 1.0 - _smoothstep((t - 2.0) / 2.0)

    # Final pose ramps in at 27 s and holds through the end of the music.
    finish = _smoothstep((t - 27.0) / 1.4) if t >= 27.0 else 0.0

    # Direction emphasis follows the audience-facing phase.
    side = 0.0
    if phase == "turn_left_dance":
        side = 1.0
    elif phase == "turn_right_dance":
        side = -1.0

    raw: Dict[str, float] = {}

    # Waist: restrained rhythmic sway/twist; all five joints participate.
    waist_wave = [0.18 * half, 0.12 * groove, 0.20 * quarter + 0.18 * side,
                  0.10 * counter, 0.12 * half]
    for name, value in zip(WAIST_JOINTS, waist_wave):
        raw[name] = intensity * value * (1.0 - finish)

    # Head: small nod and audience tracking.
    head_wave = [0.12 * groove, 0.11 * counter, 0.22 * side + 0.08 * half]
    for name, value in zip(HEAD_JOINTS, head_wave):
        raw[name] = intensity * value * (1.0 - finish)

    # Mirrored arm pattern.  Signs are configurable in code and MUST be checked
    # against the actual robot's joint-axis convention before full amplitude.
    left = [
        0.30 * greeting + 0.28 * groove,
        0.42 * greeting + 0.30 * half,
        0.18 * counter,
        -0.36 * greeting - 0.30 * groove,
        0.20 * half,
        0.16 * counter,
        0.22 * groove,
    ]
    right = [
        -0.30 * greeting - 0.28 * groove,
        -0.42 * greeting - 0.30 * half,
        -0.18 * counter,
        0.36 * greeting + 0.30 * groove,
        -0.20 * half,
        -0.16 * counter,
        -0.22 * groove,
    ]

    # Side-facing sections continue dancing rather than freezing the arms.
    left[0] += 0.12 * side
    left[2] += 0.10 * side
    right[0] += 0.12 * side
    right[2] += 0.10 * side

    # Strong final pose: arms lifted/open, head centred, torso upright.
    final_left = [0.55, 0.60, -0.20, -0.45, 0.20, 0.10, 0.15]
    final_right = [-0.55, -0.60, 0.20, 0.45, -0.20, -0.10, -0.15]
    for i in range(7):
        left[i] = intensity * left[i] * (1.0 - finish) + final_left[i] * finish
        right[i] = intensity * right[i] * (1.0 - finish) + final_right[i] * finish

    for name, value in zip(LEFT_ARM_JOINTS, left):
        raw[name] = value
    for name, value in zip(RIGHT_ARM_JOINTS, right):
        raw[name] = value

    # Convert normalized patterns into bounded offsets.
    return {
        name: raw[name] * MAX_OFFSET_RAD[name] * cfg.amplitude
        for name in ALL_JOINTS
    }


def _frame_times(cfg: DanceConfig) -> List[float]:
    # One trajectory point per musical beat, plus an exact end point.
    count = max(2, int(math.ceil(cfg.duration_s / cfg.beat_s)) + 1)
    return [cfg.duration_s * i / (count - 1) for i in range(count)]


def build_trajectory(
    baseline: Mapping[str, float],
    limits: Mapping[str, Mapping[str, float]],
    cfg: DanceConfig,
) -> Tuple[Dict[str, Any], List[Dict[str, Any]]]:
    missing = [name for name in ALL_JOINTS if name not in baseline]
    if missing:
        raise RuntimeError(f"机器人未返回以下关节状态: {missing}")

    times = _frame_times(cfg)
    frames: List[Dict[str, Any]] = []
    clipped: Dict[str, int] = {name: 0 for name in ALL_JOINTS}

    def target(name: str, offset: float) -> float:
        value = float(baseline[name]) + offset
        if name in limits:
            low = float(limits[name]["min"]) + cfg.limit_margin_rad
            high = float(limits[name]["max"]) - cfg.limit_margin_rad
            if low > high:
                raise RuntimeError(f"关节 {name} 的限位/安全裕量无效: {low} > {high}")
            bounded = _clamp(value, low, high)
            if not math.isclose(value, bounded, abs_tol=1e-9):
                clipped[name] += 1
            return bounded
        return value

    for t in times:
        offsets = _offsets_at(t, cfg)
        positions = {name: target(name, offsets[name]) for name in ALL_JOINTS}
        frames.append({
            "time_s": round(t, 4),
            "phase": _phase_name(t),
            "positions": positions,
            "offsets": offsets,
        })

    action = {
        "trajectory_reference_time": cfg.duration_s,
        "left_arm": {
            "kind": "JOINT_ABS",
            "values": [[f["positions"][name] for name in LEFT_ARM_JOINTS] for f in frames],
        },
        "right_arm": {
            "kind": "JOINT_ABS",
            "values": [[f["positions"][name] for name in RIGHT_ARM_JOINTS] for f in frames],
        },
        "head": [[f["positions"][name] for name in HEAD_JOINTS] for f in frames],
        "waist": {
            "kind": "ABS_JOINT",
            "values": [[f["positions"][name] for name in WAIST_JOINTS] for f in frames],
        },
        "frame_id": "base_link",
    }

    clipped_nonzero = {name: n for name, n in clipped.items() if n}
    if clipped_nonzero:
        print(f"[WARN] 部分轨迹点被关节限位裁剪: {clipped_nonzero}", file=sys.stderr)
    return action, frames


def chassis_angular_z(t: float) -> float:
    """Open-loop turn profile, rad/s; integrates to approximately zero."""
    # 10.00-11.25 s: +20 degrees (left)
    # 15.00-17.50 s: -40 degrees (left -> right)
    # 20.00-21.25 s: +20 degrees (right -> front)
    speed = math.radians(16.0)  # 0.2793 rad/s
    if 10.00 <= t < 11.25:
        return speed
    if 15.00 <= t < 17.50:
        return -speed
    if 20.00 <= t < 21.25:
        return speed
    return 0.0


def _wait_until(target: float, stop_event: threading.Event) -> bool:
    while not stop_event.is_set():
        remaining = target - time.monotonic()
        if remaining <= 0:
            return True
        stop_event.wait(min(remaining, 0.05))
    return False


def _extract_baseline(joint_states: Mapping[str, Any]) -> Dict[str, float]:
    result: Dict[str, float] = {}
    for state in joint_states.get("states", []):
        name = state.get("name")
        if name in ALL_JOINTS:
            # SDK 4.1.5 explicitly instructs clients to use motor_position.
            result[name] = float(state["motor_position"])
    return result


def _check_status(status: Mapping[str, Any]) -> None:
    error_fields = [
        "right_arm_error", "left_arm_error", "waist_error",
        "neck_error", "chassis_error",
    ]
    bad = {key: status.get(key) for key in error_fields if status.get(key, 0) != 0}
    if bad:
        raise RuntimeError(f"机器人存在非零错误码: {bad}")
    if status.get("right_arm_estop") or status.get("left_arm_estop"):
        raise RuntimeError("机械臂处于急停状态")


def _zero_chassis(pnc: Any, gdk: Any, repeats: int = 5) -> None:
    for _ in range(repeats):
        try:
            twist = gdk.Twist()
            twist.linear.x = 0.0
            twist.linear.y = 0.0
            twist.linear.z = 0.0
            twist.angular.x = 0.0
            twist.angular.y = 0.0
            twist.angular.z = 0.0
            pnc.move_chassis(twist)
        except Exception as exc:  # best-effort cleanup
            print(f"[WARN] 发送底盘停止指令失败: {exc}", file=sys.stderr)
        time.sleep(0.05)


def _baseline_action(baseline: Mapping[str, float], seconds: float = 2.0) -> Dict[str, Any]:
    return {
        "trajectory_reference_time": seconds,
        "left_arm": {"kind": "JOINT_ABS", "values": [[baseline[n] for n in LEFT_ARM_JOINTS]]},
        "right_arm": {"kind": "JOINT_ABS", "values": [[baseline[n] for n in RIGHT_ARM_JOINTS]]},
        "head": [[baseline[n] for n in HEAD_JOINTS]],
        "waist": {"kind": "ABS_JOINT", "values": [[baseline[n] for n in WAIST_JOINTS]]},
        "frame_id": "base_link",
    }


def prepare_audio(source: Path, start_s: float, output: Path, duration_s: float) -> None:
    """Extract a PCM WAV clip from a user-supplied/licensed source file."""
    ffmpeg = shutil.which("ffmpeg")
    if not ffmpeg:
        raise RuntimeError("未找到 ffmpeg；请先安装 ffmpeg，或手动准备 30 秒 WAV 文件")
    if not source.is_file():
        raise FileNotFoundError(f"找不到源音频: {source}")
    if start_s < 0 or duration_s <= 0:
        raise ValueError("start 必须 >= 0，duration 必须 > 0")
    output.parent.mkdir(parents=True, exist_ok=True)
    command = [
        ffmpeg, "-hide_banner", "-loglevel", "error", "-y",
        "-ss", f"{start_s:.3f}", "-i", str(source),
        "-t", f"{duration_s:.3f}",
        "-ar", "48000", "-ac", "2", "-c:a", "pcm_s16le", str(output),
    ]
    subprocess.run(command, check=True)
    print(f"已生成 WAV 高潮片段: {output}")


def dry_run(cfg: DanceConfig, output: Path | None) -> None:
    baseline = {name: 0.0 for name in ALL_JOINTS}
    # Wide synthetic limits for offline construction only.
    limits = {name: {"min": -math.pi, "max": math.pi} for name in ALL_JOINTS}
    action, frames = build_trajectory(baseline, limits, cfg)

    report = {
        "title": "G2 Harder Better Faster Stronger - 30s chorus choreography",
        "sdk": "GDK 4.1.5",
        "duration_s": cfg.duration_s,
        "bpm": cfg.bpm,
        "beat_s": cfg.beat_s,
        "amplitude": cfg.amplitude,
        "documented_motion_joint_count": len(ALL_JOINTS),
        "trajectory_frame_count": len(frames),
        "timeline": [
            {"start_s": 0.0, "end_s": 10.0, "phase": "front dance + greeting"},
            {"start_s": 10.0, "end_s": 15.0, "phase": "left turn + dance"},
            {"start_s": 15.0, "end_s": 20.0, "phase": "right turn + dance"},
            {"start_s": 20.0, "end_s": 27.0, "phase": "front climax dance"},
            {"start_s": 27.0, "end_s": 30.0, "phase": "final pose"},
        ],
        "chassis_profile": [
            {"start_s": 10.0, "end_s": 11.25, "angular_z_rad_s": chassis_angular_z(10.5)},
            {"start_s": 15.0, "end_s": 17.5, "angular_z_rad_s": chassis_angular_z(16.0)},
            {"start_s": 20.0, "end_s": 21.25, "angular_z_rad_s": chassis_angular_z(20.5)},
        ],
        "action_shape": {
            "left_arm_points": len(action["left_arm"]["values"]),
            "right_arm_points": len(action["right_arm"]["values"]),
            "head_points": len(action["head"]),
            "waist_points": len(action["waist"]["values"]),
        },
        "peak_abs_offset_rad": {
            name: max(abs(f["offsets"][name]) for f in frames) for name in ALL_JOINTS
        },
    }
    text = json.dumps(report, ensure_ascii=False, indent=2)
    print(text)
    if output:
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(text + "\n", encoding="utf-8")
        print(f"离线报告已保存: {output}")


def run_robot(audio_path: Path, cfg: DanceConfig) -> None:
    if not audio_path.is_file():
        raise FileNotFoundError(
            f"机器人端找不到音频: {audio_path}\n"
            "请先用官方 data_push/运维工具把已获授权的 30 秒 WAV 放到机器人媒体目录。"
        )
    if audio_path.suffix.lower() != ".wav":
        print("[WARN] SDK 示例使用 WAV；建议转换为 48 kHz PCM WAV。", file=sys.stderr)

    try:
        import agibot_gdk as gdk  # type: ignore
    except ImportError as exc:
        raise RuntimeError(
            "无法导入 agibot_gdk。请先 source ~/.cache/agibot/app/env.sh，并在 GDK 4.1.5 环境运行。"
        ) from exc

    runtime = RuntimeState(threading.Event(), [], threading.Lock())
    interrupted = {"value": False}

    def handle_signal(signum: int, _frame: Any) -> None:
        interrupted["value"] = True
        runtime.stop_event.set()
        print(f"\n收到信号 {signum}，正在停止底盘；必要时立即按物理急停！", file=sys.stderr)

    old_sigint = signal.signal(signal.SIGINT, handle_signal)
    old_sigterm = signal.signal(signal.SIGTERM, handle_signal)

    initialized = False
    interaction = robot = env = pnc = None
    try:
        if gdk.gdk_init() != gdk.GDKRes.kSuccess:
            raise RuntimeError("GDK 初始化失败")
        initialized = True

        interaction = gdk.Interaction()
        robot = gdk.Robot()
        env = gdk.Env()
        pnc = gdk.Pnc()
        time.sleep(1.0)

        status = robot.get_whole_body_status()
        _check_status(status)
        joint_states = robot.get_joint_states()
        baseline = _extract_baseline(joint_states)
        limits = robot.get_joint_limits()
        action, frames = build_trajectory(baseline, limits, cfg)

        print(f"已读取 {len(baseline)}/{len(ALL_JOINTS)} 个目标关节；轨迹点: {len(frames)}")
        pnc.request_chassis_control(0)
        time.sleep(0.5)
        _zero_chassis(pnc, gdk)

        start_at = time.monotonic() + cfg.countdown_s
        motion_at = start_at + cfg.motion_delay_s
        print(f"{cfg.countdown_s:.1f} 秒后开始：音乐 30 秒，动作延迟 {cfg.motion_delay_s:.2f} 秒")

        def audio_worker() -> None:
            try:
                if not _wait_until(start_at, runtime.stop_event):
                    return
                interaction.set_audio_switch(True)
                interaction.set_volume(cfg.volume)
                interaction.play_audio(str(audio_path))
            except BaseException as exc:
                runtime.fail("audio", exc)

        def motion_worker() -> None:
            try:
                if not _wait_until(motion_at, runtime.stop_event):
                    return
                env.execute_trajectory(action)
            except BaseException as exc:
                runtime.fail("trajectory", exc)

        def chassis_worker() -> None:
            try:
                if not _wait_until(motion_at, runtime.stop_event):
                    return
                period = 1.0 / cfg.chassis_rate_hz
                next_tick = motion_at
                while not runtime.stop_event.is_set():
                    now = time.monotonic()
                    t = now - motion_at
                    if t >= cfg.duration_s:
                        break
                    twist = gdk.Twist()
                    twist.linear.x = 0.0
                    twist.linear.y = 0.0
                    twist.linear.z = 0.0
                    twist.angular.x = 0.0
                    twist.angular.y = 0.0
                    twist.angular.z = chassis_angular_z(t)
                    pnc.move_chassis(twist)
                    next_tick += period
                    if not _wait_until(next_tick, runtime.stop_event):
                        break
            except BaseException as exc:
                runtime.fail("chassis", exc)
            finally:
                _zero_chassis(pnc, gdk)

        threads = [
            threading.Thread(target=audio_worker, name="audio", daemon=True),
            threading.Thread(target=motion_worker, name="motion", daemon=True),
            threading.Thread(target=chassis_worker, name="chassis", daemon=True),
        ]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join(cfg.countdown_s + cfg.duration_s + 15.0)
            if thread.is_alive():
                runtime.fail(thread.name, TimeoutError("线程未在预期时间内结束"))

        _zero_chassis(pnc, gdk)
        if runtime.errors:
            # Best-effort stop of current audio, then restore audio function.
            try:
                interaction.set_audio_switch(False)
                time.sleep(0.2)
                interaction.set_audio_switch(True)
            except Exception:
                pass
            raise RuntimeError("; ".join(runtime.errors))

        if not interrupted["value"]:
            print("音乐/舞蹈已结束；用 2 秒返回起始姿态。")
            env.execute_trajectory(_baseline_action(baseline, seconds=2.0))
            print("执行完成。")
    finally:
        runtime.stop_event.set()
        if pnc is not None:
            _zero_chassis(pnc, gdk)
        if initialized:
            try:
                gdk.gdk_release()
            except Exception as exc:
                print(f"[WARN] GDK 释放失败: {exc}", file=sys.stderr)
        signal.signal(signal.SIGINT, old_sigint)
        signal.signal(signal.SIGTERM, old_sigterm)


def _add_common(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--bpm", type=float, default=DEFAULT_BPM, help="节拍 BPM，默认 123")
    parser.add_argument("--amplitude", type=float, default=0.45,
                        help="动作幅度 0.05-1.0；首次真机建议 0.20")
    parser.add_argument("--motion-delay", type=float, default=0.15,
                        help="相对音乐启动的动作延迟秒数，用于校准扬声器延迟")


def _config_from_args(args: argparse.Namespace) -> DanceConfig:
    if not (30.0 <= args.bpm <= 240.0):
        raise ValueError("bpm 必须在 30-240 之间")
    if not (0.05 <= args.amplitude <= 1.0):
        raise ValueError("amplitude 必须在 0.05-1.0 之间")
    return DanceConfig(
        bpm=args.bpm,
        amplitude=args.amplitude,
        motion_delay_s=args.motion_delay,
        countdown_s=getattr(args, "countdown", 3.0),
        volume=getattr(args, "volume", 65),
    )


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="G2 SDK 4.1.5: 30 秒 Harder, Better, Faster, Stronger 高潮舞蹈+音乐"
    )
    sub = parser.add_subparsers(dest="command", required=True)

    prep = sub.add_parser("prepare-audio", help="从已获授权的音源截取 30 秒 PCM WAV")
    prep.add_argument("--source", type=Path, required=True, help="本地合法音源")
    prep.add_argument("--start", type=float, required=True, help="高潮起始秒数（必须自行确认）")
    prep.add_argument("--duration", type=float, default=DURATION_S, help="默认 30 秒")
    prep.add_argument("--output", type=Path, required=True, help="输出 WAV 路径")

    dry = sub.add_parser("dry-run", help="离线生成/校验时间轴，不连接机器人")
    _add_common(dry)
    dry.add_argument("--output", type=Path, help="可选：保存 JSON 离线报告")

    run = sub.add_parser("run", help="连接 G2 并执行音乐+舞蹈")
    _add_common(run)
    run.add_argument("--audio", type=Path, required=True,
                     help="机器人端已通过官方工具配置的 30 秒 WAV 绝对路径")
    run.add_argument("--volume", type=int, default=65, choices=range(0, 101), metavar="0-100")
    run.add_argument("--countdown", type=float, default=3.0, help="开始前倒计时秒数")
    run.add_argument("--i-understand-safety", action="store_true",
                     help="确认现场清场、急停可用、平整地面且有安全员")
    run.add_argument("--i-verified-joint-directions", action="store_true",
                     help="确认已在低幅度下逐关节验证方向、限位和无自碰撞")
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        if args.command == "prepare-audio":
            prepare_audio(args.source, args.start, args.output, args.duration)
            return 0

        cfg = _config_from_args(args)
        if args.command == "dry-run":
            dry_run(cfg, args.output)
            return 0

        if not args.i_understand_safety or not args.i_verified_joint_directions:
            raise RuntimeError(
                "真机运行被阻止：必须同时提供 --i-understand-safety 和 "
                "--i-verified-joint-directions。"
            )
        run_robot(args.audio, cfg)
        return 0
    except KeyboardInterrupt:
        print("已取消。必要时立即按物理急停。", file=sys.stderr)
        return 130
    except Exception as exc:
        print(f"错误: {type(exc).__name__}: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
