#!/usr/bin/python3.10
# -*- coding: utf-8 -*-
"""
G2《Harder, Better, Faster, Stronger》30 秒高潮舞蹈 + 音乐 V3.3
适用：智元精灵 G2 / GDK SDK 4.1.5 / Python 3.10
状态：LARGER_MOTION / SAFETY_HARDENED / DRY_RUN_READY（默认禁止真机运动）

V3 相比 V2 的核心变化：
1. 使用 2026-12-11 真机只读 Probe 的 22 关节 motor_position 与限位做离线基准。
2. 真机启动时重新读取当前位置、错误码和限位，不把历史姿态当作实时姿态。
3. 不再一次性提交不可中断的 30 秒 Env.execute_trajectory；改用文档规定的
   Robot.joint_servo_control() 普通模式（100 Hz，enable_low_latency=False）。
4. 对每个轨迹点执行限位裕量、最大速度、最大加速度和调度超时检查。
5. 音乐、上半身和底盘共用 monotonic 时钟；底盘转速使用平滑正弦包络。
6. 异常时立即停止后续关节指令并连续发送底盘零速；只在正常结束后回起始姿态。
7. 所有模式自动保存 JSON 报告到 reports/runtime_logs/。
8. 内置 dry-run、只读 preflight、分组 micro-test、chassis-test 和完整 show。

V3.3 大幅动作与音频链路重构：
1. 清空位置参数后再 source env.sh，避免把 Python 文件路径误当成 SDK 根目录。
2. micro-test 只发送被测分组的关节，不再向全部 22 个关节发送保持目标。
3. 兼容 GDKRes 枚举、整数 0 和布尔返回值，并拒绝未知返回类型。
4. 运动中周期读取真实位置和错误码，记录跟踪误差；连续超限立即中止。
5. 异常时尽力发送“保持当前位置”短序列；无法确认安全停止时明确要求物理急停。
6. 真机授权改为总闸 + 独立模式白名单，启用 arms 不会同时启用腰、头、底盘或整舞。
7. 默认舞蹈幅度从 0.20 提升到 0.55，并重新编排腰、头、双臂动作；离线峰值约为
   V3.1 的 4-5 倍，但仍保留实时限位、速度、加速度和反馈保护。
8. 本地 WAV 检查路径与机器人端播放路径彻底分离；play_audio 只接收
   /home/agi/gdk_resources 下由 media_manager 确认的远端绝对路径。
9. Interaction 创建后等待 1 秒，再按 set_audio_switch -> set_volume -> play_audio
   的 SDK 4.1.5 官方示例顺序执行；不再用音频开关冒充 stop_audio。
10. 完整表演不再从工作线程调用 Interaction，避免跨线程使用非线程安全模块对象。
11. 音频报告区分“SDK 调用未抛异常”和“现场确认听到声音”，不再把前者误报为播放成功。
12. 新增不导入 GDK 的 quick-self-test，缩短每次修改后的回归测试时间。

重要：关节限位通过不等于姿态无自碰撞。双手伸出、腋下、肘部、底盘旋转方向
仍必须按 micro-test / chassis-test 分阶段在无观众现场验证。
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
import wave
from dataclasses import asdict, dataclass
from datetime import datetime
from pathlib import Path, PurePosixPath
from typing import Any, Dict, List, Mapping, MutableMapping, Sequence, Tuple


PROGRAM_NAME = "G2_HBFS_DANCE_V3_3"
PROGRAM_VERSION = "3.4.1-readonly-teach"
PROGRAM_STATUS = "LARGER_MOTION / SAFETY_HARDENED / DRY_RUN_READY"
SDK_VERSION = "GDK 4.1.5"
DURATION_S = 30.0
DEFAULT_BPM = 123.0
PACKAGE_DIR = Path(__file__).resolve().parent
DEFAULT_LOCAL_AUDIO_PATH = str(PACKAGE_DIR / "media" / "hbfs_chorus_30s.wav")
DEFAULT_REMOTE_AUDIO_PATH = "/home/agi/gdk_resources/hbfs_chorus_30s.wav"
MEDIA_MANAGER_PATH = Path.home() / ".cache" / "agibot" / "app" / "gdk" / "tools" / "media_manager"
REPORT_DIR = Path(__file__).resolve().parent / "reports" / "runtime_logs"
DEFAULT_AMPLITUDE = 0.55
MIN_AMPLITUDE = 0.20
MAX_AMPLITUDE = 0.60

# 两级安全授权：默认两者均关闭。仅在现场逐项验收后，才可同时打开总闸并把
# 单个模式加入白名单。合法模式：arms / waist / head / chassis-left /
# chassis-right / show。启用 arms 不会隐式启用其他动作。
ENABLE_REAL_MOTION = False
ENABLED_MOTION_MODES: frozenset[str] = frozenset({"arms","waist","head","chassis-left","chassis-right"})

# 动作与调度参数。V3.3 默认动作明显增大；真机必须重新执行分组验证，不能沿用
# V3.1 小幅动作的验收结论。
SERVO_RATE_HZ = 100.0
SERVO_DT_S = 1.0 / SERVO_RATE_HZ
SERVO_CONTROL_PERIOD_S = 0.012  # SDK 建议略大于控制周期
CHASSIS_RATE_HZ = 20.0
LIMIT_MARGIN_RAD = 0.05
MAX_LATE_TICK_S = 0.08
MAX_CONSECUTIVE_LATE_TICKS = 3
NORMAL_RETURN_S = 3.0
FEEDBACK_INTERVAL_S = 0.10
FEEDBACK_GRACE_S = 0.35
MAX_TRACKING_ERROR_RAD = 0.08
MAX_CONSECUTIVE_TRACKING_ERRORS = 3
SAFE_HOLD_DURATION_S = 0.40
SAFE_HOLD_RATE_HZ = 20.0
INTERACTION_INIT_SETTLE_S = 1.0
AUDIO_CONFIG_SETTLE_S = 0.20

WAIST_JOINTS = [f"idx0{i}_body_joint{i}" for i in range(1, 6)]
HEAD_JOINTS = ["idx11_head_joint1", "idx12_head_joint2", "idx13_head_joint3"]
LEFT_ARM_JOINTS = [f"idx2{i}_arm_l_joint{i}" for i in range(1, 8)]
RIGHT_ARM_JOINTS = [f"idx6{i}_arm_r_joint{i}" for i in range(1, 8)]
ARM_JOINTS = LEFT_ARM_JOINTS + RIGHT_ARM_JOINTS
ALL_JOINTS = WAIST_JOINTS + HEAD_JOINTS + ARM_JOINTS

# 速度/加速度上限是 V3 的软件保护上限，不替代机器人控制器自身保护。
MAX_VEL_RAD_S: Dict[str, float] = {
    **{name: 0.18 for name in WAIST_JOINTS},
    **{name: 0.18 for name in HEAD_JOINTS},
    **{name: 0.35 for name in ARM_JOINTS},
}
MAX_ACC_RAD_S2: Dict[str, float] = {
    **{name: 1.00 for name in WAIST_JOINTS},
    **{name: 1.20 for name in HEAD_JOINTS},
    **{name: 2.50 for name in ARM_JOINTS},
}

# 2026-12-11 GDK 4.1.5 真机只读 Probe；仅用于离线构建和回归检查。
# 真机模式每次都会重新读取，不使用这里的历史 motor_position 控制机器人。
REFERENCE_BASELINE: Dict[str, float] = {
    "idx01_body_joint1": -0.6979205994214123,
    "idx02_body_joint2": 1.5705353614162052,
    "idx03_body_joint3": -0.8721384574707024,
    "idx04_body_joint4": 0.0,
    "idx05_body_joint5": 0.0,
    "idx11_head_joint1": 0.0010352732932523575,
    "idx12_head_joint2": 0.0,
    "idx13_head_joint3": 0.43376033814508497,
    "idx21_arm_l_joint1": 1.4955905717580924,
    "idx22_arm_l_joint2": -1.5604355149557818,
    "idx23_arm_l_joint3": -1.6636815000308514,
    "idx24_arm_l_joint4": -1.6058980017004367,
    "idx25_arm_l_joint5": -0.0014328339296844318,
    "idx26_arm_l_joint6": -0.010196418233975478,
    "idx27_arm_l_joint7": 0.05056659809240868,
    "idx61_arm_r_joint1": -1.5707231730887035,
    "idx62_arm_r_joint2": -1.569735772825043,
    "idx63_arm_r_joint3": 1.5705349508497108,
    "idx64_arm_r_joint4": -1.5716008278127933,
    "idx65_arm_r_joint5": 0.00014093448488699327,
    "idx66_arm_r_joint6": -0.0052222458447581796,
    "idx67_arm_r_joint7": 0.0009326123821348484,
}
REFERENCE_LIMITS: Dict[str, Dict[str, float]] = {
    "idx01_body_joint1": {"min": -1.0822, "max": 0.0001},
    "idx02_body_joint2": {"min": -0.0001, "max": 2.653},
    "idx03_body_joint3": {"min": -1.907, "max": 1.039},
    "idx04_body_joint4": {"min": -0.4364, "max": 0.4364},
    "idx05_body_joint5": {"min": -3.0456, "max": 3.0456},
    "idx11_head_joint1": {"min": -0.781, "max": 0.781},
    "idx12_head_joint2": {"min": -0.151, "max": 0.151},
    "idx13_head_joint3": {"min": -0.0181, "max": 0.5231},
    "idx21_arm_l_joint1": {"min": -3.0718, "max": 3.0718},
    "idx22_arm_l_joint2": {"min": -2.0595, "max": 2.0595},
    "idx23_arm_l_joint3": {"min": -3.0718, "max": 3.0718},
    "idx24_arm_l_joint4": {"min": -2.4959, "max": 1.0123},
    "idx25_arm_l_joint5": {"min": -3.0718, "max": 3.0718},
    "idx26_arm_l_joint6": {"min": -1.0123, "max": 1.0123},
    "idx27_arm_l_joint7": {"min": -1.5359, "max": 1.5359},
    "idx61_arm_r_joint1": {"min": -3.0718, "max": 3.0718},
    "idx62_arm_r_joint2": {"min": -2.0595, "max": 2.0595},
    "idx63_arm_r_joint3": {"min": -3.0718, "max": 3.0718},
    "idx64_arm_r_joint4": {"min": -2.4959, "max": 1.0123},
    "idx65_arm_r_joint5": {"min": -3.0718, "max": 3.0718},
    "idx66_arm_r_joint6": {"min": -1.0123, "max": 1.0123},
    "idx67_arm_r_joint7": {"min": -1.5359, "max": 1.5359},
}


@dataclass(frozen=True)
class DanceConfig:
    duration_s: float = DURATION_S
    bpm: float = DEFAULT_BPM
    amplitude: float = DEFAULT_AMPLITUDE
    motion_delay_s: float = 0.15
    countdown_s: float = 5.0
    volume: int = 35
    limit_margin_rad: float = LIMIT_MARGIN_RAD
    servo_rate_hz: float = SERVO_RATE_HZ

    @property
    def dt(self) -> float:
        return 1.0 / self.servo_rate_hz

    @property
    def beat_s(self) -> float:
        return 60.0 / self.bpm


@dataclass
class Plan:
    times: List[float]
    positions: List[List[float]]
    phases: List[str]
    summary: Dict[str, Any]


@dataclass(frozen=True)
class FeedbackPolicy:
    """在线反馈保护；只监控本次实际受控的关节。"""

    joint_names: Tuple[str, ...]
    max_tracking_error_rad: float = MAX_TRACKING_ERROR_RAD
    interval_s: float = FEEDBACK_INTERVAL_S
    grace_s: float = FEEDBACK_GRACE_S
    max_consecutive_errors: int = MAX_CONSECUTIVE_TRACKING_ERRORS


class StopState:
    def __init__(self) -> None:
        self.event = threading.Event()
        self.errors: List[str] = []
        self.lock = threading.Lock()

    def fail(self, where: str, exc: BaseException) -> None:
        with self.lock:
            self.errors.append(f"{where}: {type(exc).__name__}: {exc}")
        self.event.set()


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def smoothstep5(x: float) -> float:
    """五次平滑阶跃：端点速度和加速度均为 0。"""
    x = clamp(x, 0.0, 1.0)
    return x * x * x * (10.0 + x * (-15.0 + 6.0 * x))


def blend(a: float, b: float, x: float) -> float:
    return a + (b - a) * smoothstep5(x)


def phase_name(t: float) -> str:
    if t < 5.0:
        return "PREPARE_GREETING"
    if t < 11.0:
        return "GREETING_LEFT_TO_RIGHT"
    if t < 17.0:
        return "GREETING_RIGHT_TO_LEFT"
    if t < 23.0:
        return "GREETING_ALTERNATING"
    if t < 25.0:
        return "FACE_FRONT"
    if t < 28.0:
        return "RAISE_ARMS_FOR_HEART"
    return "FINAL_POSE"


def side_facing(t: float) -> float:
    """0=正面，+1=左侧，-1=右侧；与底盘转向时间线同步。"""
    if t < 10.0:
        return 0.0
    if t < 12.5:
        return blend(0.0, 1.0, (t - 10.0) / 2.5)
    if t < 15.0:
        return 1.0
    if t < 18.5:
        return blend(1.0, -1.0, (t - 15.0) / 3.5)
    if t < 20.0:
        return -1.0
    if t < 22.5:
        return blend(-1.0, 0.0, (t - 20.0) / 2.5)
    return 0.0


def greeting_envelope(t: float) -> float:
    if t < 0.4 or t >= 4.2:
        return 0.0
    if t < 1.6:
        return smoothstep5((t - 0.4) / 1.2)
    if t < 3.0:
        return 1.0
    return 1.0 - smoothstep5((t - 3.0) / 1.2)


def final_envelope(t: float) -> float:
    return smoothstep5((t - 27.0) / 1.5) if t >= 27.0 else 0.0


# V3.4 choreography tuning. All values are relative joint offsets in radians.
# O10 fingers remain in their existing closed-fist state; no hand commands are sent.
GREETING_ARM_SCALE = 0.55
GREETING_WAIST_SCALE = 0.55
GREETING_BOW_SCALE = 0.55
HEART_ARM_SCALE = 0.40
HEAD_FOLLOW_SCALE = 0.45


def _pose_mix(t, frames):
    if t <= frames[0][0]:
        return frames[0][1]
    for (t0, p0), (t1, p1) in zip(frames, frames[1:]):
        if t <= t1:
            w = smoothstep5((t - t0) / (t1 - t0))
            return {k: p0.get(k, 0.0) * (1-w) + p1.get(k, 0.0) * w
                    for k in set(p0) | set(p1)}
    return frames[-1][1]


def desired_offsets(t: float, cfg: DanceConfig) -> Dict[str, float]:
    # Keyframe joint offsets are deliberately conservative pending pose clearance review.
    # Left/right gesture alternation is performed with waist rotation, not chassis yaw.
    def pose(arm=0, waist=0, bow=0, heart=0):
        out = {n: 0.0 for n in ALL_JOINTS}
        for side, sign in (('left', 1), ('right', -1)):
            names = LEFT_ARM_JOINTS if side == 'left' else RIGHT_ARM_JOINTS
            vals = [sign*0.13, 0.19, -sign*0.07, 0.14, 0, 0, 0]
            heart_vals = [sign*0.20, 0.22, -sign*0.08, 0.19, 0, 0, 0]
            for n, v, h in zip(names, vals, heart_vals):
                out[n] = GREETING_ARM_SCALE * arm * v + HEART_ARM_SCALE * heart * h
            out[names[1]] += GREETING_BOW_SCALE * bow * 0.035
        out[WAIST_JOINTS[4]] = GREETING_WAIST_SCALE * waist * 0.10
        out[HEAD_JOINTS[0]] = HEAD_FOLLOW_SCALE * waist * 0.06
        return out
    frames = [
        (0, pose()), (3, pose(arm=.55)), (5, pose(arm=1)),
        (8, pose(arm=1, waist=-1, bow=1)),
        (11, pose(arm=1, waist=1, bow=-1)),
        (14, pose(arm=1, waist=-1, bow=1)),
        (17, pose(arm=1, waist=1, bow=-1)),
        (20, pose(arm=1, waist=-1, bow=1)),
        (23, pose(arm=1, waist=1, bow=-1)),
        (25, pose(arm=1, waist=0)),
        (28, pose(heart=1)), (30, pose(heart=1)),
    ]
    return _pose_mix(t, frames)


def chassis_angular_z(t: float) -> float:
    """底盘开环平滑转速；理论净积分为 0。必须实机标定方向和实际转角。"""
    segments = [
        (10.0, 12.5, math.radians(20.0)),
        (15.0, 18.5, math.radians(-40.0)),
        (20.0, 22.5, math.radians(20.0)),
    ]
    for start, end, delta_angle in segments:
        if start <= t < end:
            duration = end - start
            peak = delta_angle * math.pi / (2.0 * duration)
            return peak * math.sin(math.pi * (t - start) / duration)
    return 0.0


def validate_sources(baseline: Mapping[str, float], limits: Mapping[str, Mapping[str, float]]) -> None:
    missing_state = [name for name in ALL_JOINTS if name not in baseline]
    missing_limit = [name for name in ALL_JOINTS if name not in limits]
    if missing_state or missing_limit:
        raise RuntimeError(f"缺少关节状态={missing_state}；缺少关节限位={missing_limit}")
    for name in ALL_JOINTS:
        value = float(baseline[name])
        low = float(limits[name]["min"])
        high = float(limits[name]["max"])
        if not (low <= value <= high):
            raise RuntimeError(f"启动姿态越限: {name}={value:.6f}, limit=[{low:.6f},{high:.6f}]")


def build_plan(
    baseline: Mapping[str, float],
    limits: Mapping[str, Mapping[str, float]],
    cfg: DanceConfig,
) -> Plan:
    """预生成 100 Hz 轨迹并应用速度/加速度限制；越限直接失败，不静默裁剪。"""
    validate_sources(baseline, limits)
    steps = int(round(cfg.duration_s * cfg.servo_rate_hz)) + 1
    times = [i * cfg.dt for i in range(steps)]
    positions: List[List[float]] = []
    phases: List[str] = []
    previous = {name: float(baseline[name]) for name in ALL_JOINTS}
    previous_vel = {name: 0.0 for name in ALL_JOINTS}
    peak_offset = {name: 0.0 for name in ALL_JOINTS}
    peak_vel = {name: 0.0 for name in ALL_JOINTS}
    peak_acc = {name: 0.0 for name in ALL_JOINTS}
    minimum_margin = {name: float("inf") for name in ALL_JOINTS}

    for t in times:
        offsets = desired_offsets(t, cfg)
        current: Dict[str, float] = {}
        for name in ALL_JOINTS:
            low = float(limits[name]["min"]) + cfg.limit_margin_rad
            high = float(limits[name]["max"]) - cfg.limit_margin_rad
            if low >= high:
                raise RuntimeError(f"{name} 限位小于两侧安全裕量")
            desired = float(baseline[name]) + float(offsets[name])
            if desired < low or desired > high:
                raise RuntimeError(
                    f"轨迹越过安全裕量: t={t:.3f}s {name}={desired:.6f}, safe=[{low:.6f},{high:.6f}]"
                )

            distance = desired - previous[name]
            # 以剩余距离计算可刹停速度，再按最大加速度逼近该速度。
            # 这样在目标反向时会先减速，避免单纯限速产生明显过冲。
            if abs(distance) < 1e-12:
                target_vel = 0.0
            else:
                stopping_speed = math.sqrt(2.0 * MAX_ACC_RAD_S2[name] * abs(distance))
                target_vel = math.copysign(
                    min(MAX_VEL_RAD_S[name], stopping_speed), distance
                )
            dv = MAX_ACC_RAD_S2[name] * cfg.dt
            velocity = clamp(target_vel, previous_vel[name] - dv, previous_vel[name] + dv)
            velocity = clamp(velocity, -MAX_VEL_RAD_S[name], MAX_VEL_RAD_S[name])
            value = previous[name] + velocity * cfg.dt
            acceleration = abs(velocity - previous_vel[name]) / cfg.dt
            if acceleration > MAX_ACC_RAD_S2[name] + 1e-6:
                raise RuntimeError(
                    f"轨迹加速度越限: t={t:.3f}s {name}={acceleration:.6f} rad/s^2"
                )
            if value < low or value > high:
                raise RuntimeError(f"限速后轨迹越限: t={t:.3f}s {name}={value:.6f}")

            current[name] = value
            previous[name] = value
            previous_vel[name] = velocity
            peak_offset[name] = max(peak_offset[name], abs(value - float(baseline[name])))
            peak_vel[name] = max(peak_vel[name], abs(velocity))
            peak_acc[name] = max(peak_acc[name], acceleration)
            minimum_margin[name] = min(minimum_margin[name], value - low, high - value)

        positions.append([current[name] for name in ALL_JOINTS])
        phases.append(phase_name(t))

    # 底盘理论积分，用于离线报告；不是闭环角度保证。
    chassis_integral = 0.0
    sample_every = max(1, int(round(0.5 / cfg.dt)))
    keyframes = []
    for i in range(0, len(times), sample_every):
        keyframes.append({
            "t": round(times[i], 3),
            "phase": phases[i],
            "positions": {name: round(positions[i][j], 6) for j, name in enumerate(ALL_JOINTS)},
        })
    if keyframes[-1]["t"] != round(times[-1], 3):
        i = len(times) - 1
        keyframes.append({
            "t": round(times[i], 3),
            "phase": phases[i],
            "positions": {name: round(positions[i][j], 6) for j, name in enumerate(ALL_JOINTS)},
        })

    summary = {
        "program": PROGRAM_NAME,
        "version": PROGRAM_VERSION,
        "status": PROGRAM_STATUS,
        "sdk": SDK_VERSION,
        "mode": "PLAN_ONLY_NO_MOTION",
        "config": asdict(cfg),
        "joint_count": len(ALL_JOINTS),
        "trajectory_points": len(times),
        "timeline": [
            {"start_s": 0, "end_s": 5, "phase": "双臂抬起，准备拜年"},
            {"start_s": 5, "end_s": 11, "phase": "握拳拜年，从左向右"},
            {"start_s": 11, "end_s": 17, "phase": "从右向左，继续拜年"},
            {"start_s": 17, "end_s": 23, "phase": "左右交替，突出恭喜发财"},
            {"start_s": 23, "end_s": 25, "phase": "回到正面"},
            {"start_s": 25, "end_s": 28, "phase": "双臂上举，准备比心"},
            {"start_s": 28, "end_s": 30, "phase": "保持结束造型"},
        ],
        "peak_abs_offset_rad": {k: round(v, 6) for k, v in peak_offset.items()},
        "peak_velocity_rad_s": {k: round(v, 6) for k, v in peak_vel.items()},
        "peak_acceleration_rad_s2": {k: round(v, 6) for k, v in peak_acc.items()},
        "minimum_limit_margin_after_reserved_margin_rad": {
            k: round(v, 6) for k, v in minimum_margin.items()
        },
        "chassis_theoretical_net_angle_rad": round(chassis_integral, 6),
        "chassis_theoretical_net_angle_deg": round(math.degrees(chassis_integral), 4),
        "keyframes_0_5s": keyframes,
        "warnings": [
            "V3.3 默认动作峰值明显高于 V3.1；必须重新完成 arms/waist/head 分组真机验证。",
            "关节限位检查不能证明无自碰撞。",
            "底盘为开环角速度控制，方向和实际转角必须真机标定。",
            "动作意图不等于末端位姿；双手伸出效果必须现场确认。",
            "完整表演前必须完成分组 micro-test 和 chassis-test。",
        ],
    }
    return Plan(times=times, positions=positions, phases=phases, summary=summary)


def timestamp() -> str:
    return datetime.now().astimezone().strftime("%Y%m%d_%H%M%S")


def write_report(name: str, payload: Mapping[str, Any], explicit: Path | None = None) -> Path:
    path = explicit or (REPORT_DIR / f"{name}_{timestamp()}.json")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"报告已保存: {path}")
    return path


def make_config(args: argparse.Namespace) -> DanceConfig:
    if not (60.0 <= args.bpm <= 180.0):
        raise ValueError("bpm 必须在 60-180 之间")
    if not (MIN_AMPLITUDE <= args.amplitude <= MAX_AMPLITUDE):
        raise ValueError(
            f"amplitude 必须在 {MIN_AMPLITUDE:.2f}-{MAX_AMPLITUDE:.2f} 之间；"
            f"V3.3 默认 {DEFAULT_AMPLITUDE:.2f}，首次真机只做分组验证"
        )
    if not (0.0 <= args.motion_delay <= 0.50):
        raise ValueError("motion-delay 必须在 0.00-0.50 秒之间")
    return DanceConfig(
        bpm=args.bpm,
        amplitude=args.amplitude,
        motion_delay_s=args.motion_delay,
        countdown_s=getattr(args, "countdown", 5.0),
        volume=getattr(args, "volume", 35),
    )


def inspect_audio_file(path: Path, expected_duration_s: float = DURATION_S) -> Dict[str, Any]:
    """在调用 GDK 前验证本地 WAV，避免文件缺失触发整舞启动后中止。"""
    resolved = path.expanduser().resolve()
    if not resolved.is_file():
        raise FileNotFoundError(
            f"找不到音乐文件: {resolved}。请先准备已获合法使用权的音源，"
            "再用 prepare-audio 生成程序包内的 30 秒 WAV。"
        )
    try:
        with wave.open(str(resolved), "rb") as wav:
            channels = wav.getnchannels()
            sample_width = wav.getsampwidth()
            frame_rate = wav.getframerate()
            frame_count = wav.getnframes()
            compression = wav.getcomptype()
    except (wave.Error, EOFError) as exc:
        raise ValueError(f"不是有效的 PCM WAV: {resolved}: {exc}") from exc
    duration = frame_count / float(frame_rate) if frame_rate else 0.0
    problems = []
    if channels != 2:
        problems.append(f"声道={channels}，要求 2")
    if sample_width != 2:
        problems.append(f"位深={sample_width * 8}bit，要求 16bit")
    if frame_rate != 48000:
        problems.append(f"采样率={frame_rate}Hz，要求 48000Hz")
    if compression != "NONE":
        problems.append(f"压缩类型={compression}，要求 PCM")
    if abs(duration - expected_duration_s) > 0.50:
        problems.append(f"时长={duration:.3f}s，要求约 {expected_duration_s:.1f}s")
    if problems:
        raise ValueError("WAV 格式不符合要求: " + "；".join(problems))
    return {
        "path": str(resolved),
        "size_bytes": resolved.stat().st_size,
        "channels": channels,
        "sample_width_bytes": sample_width,
        "frame_rate_hz": frame_rate,
        "frame_count": frame_count,
        "duration_s": round(duration, 6),
        "compression": compression,
        "valid": True,
    }


def validate_remote_audio_path(audio_path: str) -> str:
    """验证传给 GDK 的是交互板媒体目录中的规范绝对路径。"""
    if not isinstance(audio_path, str) or not audio_path.strip():
        raise ValueError("remote-audio 不能为空")
    raw = audio_path.strip()
    remote = PurePosixPath(raw)
    root = PurePosixPath("/home/agi/gdk_resources")
    if not remote.is_absolute():
        raise ValueError("remote-audio 必须是机器人端绝对路径")
    if ".." in remote.parts:
        raise ValueError("remote-audio 不允许包含 '..'")
    normalized = PurePosixPath(*remote.parts)
    if normalized == root or root not in normalized.parents:
        raise ValueError("remote-audio 必须位于 /home/agi/gdk_resources/ 下")
    if normalized.suffix.lower() not in {".wav", ".mp3"}:
        raise ValueError("remote-audio 仅允许 .wav 或 .mp3")
    return str(normalized)


def verify_remote_media_path(audio_path: str) -> Dict[str, Any]:
    """通过 SDK 自带 media_manager 只读确认远端资源存在。"""
    remote = validate_remote_audio_path(audio_path)
    if not MEDIA_MANAGER_PATH.is_file():
        raise FileNotFoundError(f"找不到 SDK media_manager: {MEDIA_MANAGER_PATH}")
    completed = subprocess.run(
        [str(MEDIA_MANAGER_PATH), "ls", remote],
        check=False,
        text=True,
        capture_output=True,
        timeout=15.0,
    )
    stdout_lines = [line.strip() for line in completed.stdout.splitlines() if line.strip()]
    if completed.returncode != 0:
        raise RuntimeError(
            f"media_manager ls 失败，退出码 {completed.returncode}: {completed.stderr.strip()}"
        )
    if remote not in stdout_lines:
        raise FileNotFoundError(
            f"机器人端未确认到资源 {remote}；请先用 media_manager put 上传，并用 ls 核对"
        )
    return {
        "tool": str(MEDIA_MANAGER_PATH),
        "remote_path": remote,
        "listed": True,
        "stdout_lines": stdout_lines,
    }


def prepare_audio(source: Path, start_s: float, output: Path, duration_s: float) -> Dict[str, Any]:
    ffmpeg = shutil.which("ffmpeg")
    if not ffmpeg:
        raise RuntimeError("未找到 ffmpeg；请先安装或手动准备 30 秒 WAV")
    if not source.is_file():
        raise FileNotFoundError(f"找不到已获合法使用权的音源: {source}")
    if start_s < 0 or duration_s <= 0:
        raise ValueError("start 必须 >= 0，duration 必须 > 0")
    output.parent.mkdir(parents=True, exist_ok=True)
    command = [
        ffmpeg, "-hide_banner", "-loglevel", "error", "-y",
        "-ss", f"{start_s:.3f}", "-i", str(source), "-t", f"{duration_s:.3f}",
        "-ar", "48000", "-ac", "2", "-c:a", "pcm_s16le", str(output),
    ]
    subprocess.run(command, check=True)
    metadata = inspect_audio_file(output, duration_s)
    print(f"已生成并验证 48 kHz 双声道 PCM WAV: {output}")
    return metadata


def build_gdk_relaunch(argv: Sequence[str]) -> Tuple[List[str], Dict[str, str]]:
    """构造 GDK 重启命令；source env.sh 时不暴露程序路径位置参数。"""
    script = str(Path(__file__).resolve())
    shell = r'''
script=$1
shift
saved_args=("$@")
# env.sh 在部分版本中读取 $1；必须先清空，避免把 .py 路径当 SDK 根目录。
set --
source "$HOME/.cache/agibot/app/env.sh"
export LD_PRELOAD=/lib/x86_64-linux-gnu/libexpat.so.1
export LD_LIBRARY_PATH="$HOME/gdk_compat_test:${LD_LIBRARY_PATH:-}"
exec /usr/bin/python3.10 "$script" "${saved_args[@]}"
'''.strip()
    args = ["/bin/bash", "-c", shell, "g2-dance-v3.3", script, *argv]
    env = os.environ.copy()
    env["G2_DANCE_V3_RUNTIME_READY"] = "1"
    return args, env


def ensure_gdk_runtime(argv: Sequence[str]) -> None:
    """为 PyCharm/终端自动加载已验证的 GDK 4.1.5 兼容环境。"""
    if os.environ.get("G2_DANCE_V3_RUNTIME_READY") == "1":
        return
    home = Path.home()
    env_sh = home / ".cache" / "agibot" / "app" / "env.sh"
    compat = home / "gdk_compat_test" / "libgdk_adapter.so.SOVERSION"
    expat = Path("/lib/x86_64-linux-gnu/libexpat.so.1")
    missing = [str(p) for p in (env_sh, compat, expat) if not p.exists()]
    if missing:
        raise RuntimeError(
            "GDK 兼容环境缺少文件，不能继续：" + ", ".join(missing) +
            "。请先恢复已验证的 env.sh、adapter 兼容链接和系统 Expat。"
        )
    args, env = build_gdk_relaunch(argv)
    os.execvpe("/bin/bash", args, env)


def import_gdk() -> Any:
    try:
        import agibot_gdk as gdk  # type: ignore
        return gdk
    except Exception as exc:
        raise RuntimeError(f"导入 agibot_gdk 失败: {exc}") from exc


def extract_live_state(joint_states: Mapping[str, Any]) -> Tuple[Dict[str, float], Dict[str, int]]:
    baseline: Dict[str, float] = {}
    errors: Dict[str, int] = {}
    for state in joint_states.get("states", []):
        name = state.get("name")
        if name in ALL_JOINTS:
            baseline[name] = float(state["motor_position"])
            errors[name] = int(state.get("error_code", 0))
    missing = [name for name in ALL_JOINTS if name not in baseline]
    if missing:
        raise RuntimeError(f"get_joint_states 缺少 22 运动关节中的: {missing}")
    bad = {name: code for name, code in errors.items() if code != 0}
    if bad:
        raise RuntimeError(f"存在非零关节错误码: {bad}")
    return baseline, errors


def extract_named_state(
    joint_states: Mapping[str, Any], joint_names: Sequence[str]
) -> Tuple[Dict[str, float], Dict[str, int]]:
    """提取指定关节反馈，拒绝缺失、非有限值和非零错误码。"""
    wanted = set(joint_names)
    positions: Dict[str, float] = {}
    errors: Dict[str, int] = {}
    for state in joint_states.get("states", []):
        name = state.get("name")
        if name not in wanted:
            continue
        value = float(state["motor_position"])
        if not math.isfinite(value):
            raise RuntimeError(f"关节反馈不是有限值: {name}={value}")
        positions[name] = value
        errors[name] = int(state.get("error_code", 0))
    missing = [name for name in joint_names if name not in positions]
    if missing:
        raise RuntimeError(f"实时反馈缺少受控关节: {missing}")
    bad = {name: errors[name] for name in joint_names if errors[name] != 0}
    if bad:
        raise RuntimeError(f"受控关节出现非零错误码: {bad}")
    return positions, errors


def check_whole_body_status(robot: Any) -> Dict[str, Any]:
    if not hasattr(robot, "get_whole_body_status"):
        return {"available": False}
    status = robot.get_whole_body_status()
    error_fields = ["right_arm_error", "left_arm_error", "waist_error", "neck_error", "chassis_error"]
    bad = {key: status.get(key) for key in error_fields if status.get(key, 0) != 0}
    if bad:
        raise RuntimeError(f"全身状态存在非零错误码: {bad}")
    if status.get("right_arm_estop") or status.get("left_arm_estop"):
        raise RuntimeError("机械臂处于急停状态")
    return dict(status)


def live_preflight(robot: Any, cfg: DanceConfig) -> Tuple[Dict[str, float], Dict[str, Dict[str, float]], Plan, Dict[str, Any]]:
    whole_body = check_whole_body_status(robot)
    joint_states = robot.get_joint_states()
    baseline, errors = extract_live_state(joint_states)
    raw_limits = robot.get_joint_limits()
    limits = {name: {"min": float(raw_limits[name]["min"]), "max": float(raw_limits[name]["max"])} for name in ALL_JOINTS if name in raw_limits}
    plan = build_plan(baseline, limits, cfg)
    report = dict(plan.summary)
    report.update({
        "mode": "LIVE_PREFLIGHT_READ_ONLY_NO_MOTION",
        "joint_state_nums": joint_states.get("nums"),
        "joint_error_codes": errors,
        "baseline_motor_position": baseline,
        "limits": limits,
        "whole_body_status": whole_body,
    })
    return baseline, limits, plan, report


def with_gdk_session(callback: Any) -> Any:
    gdk = import_gdk()
    initialized = False
    try:
        result = gdk.gdk_init()
        require_gdk_success("gdk_init", result, gdk)
        initialized = True
        return callback(gdk)
    finally:
        if initialized:
            try:
                result = gdk.gdk_release()
                print(f"GDK release: {result}")
            except Exception as exc:
                print(f"[WARN] GDK 释放异常: {exc}", file=sys.stderr)


def preflight_command(cfg: DanceConfig, output: Path | None) -> None:
    def task(gdk: Any) -> None:
        robot = gdk.Robot()
        _, _, _, report = live_preflight(robot, cfg)
        write_report("g2_dance_v3_3_preflight", report, output)
        print("PRECHECK PASS：未发送任何关节、底盘或音频指令。")
    with_gdk_session(task)


def require_motion_gate(mode: str, token: str) -> None:
    if not ENABLE_REAL_MOTION:
        raise RuntimeError(
            "真机运动总闸 ENABLE_REAL_MOTION=False。先完成 dry-run 与 preflight，"
            "审查报告后再按单个模式授权。"
        )
    if mode not in ENABLED_MOTION_MODES:
        raise RuntimeError(
            f"真机模式 {mode!r} 未加入 ENABLED_MOTION_MODES。"
            "只授权本次要验证的单个模式，不要一次启用全部动作。"
        )
    print("\n真机运动前确认：")
    print("- 无观众、平整地面、机器人周围至少 1 米净空；")
    print("- 物理急停和无线终端软急停已测试；")
    print("- 一名操作员专门负责急停；")
    print("- 腋下、肘内侧和轮子附近无人、无物。")
    typed = input(f"请输入精确口令 {token}: ").strip()
    if typed != token:
        raise RuntimeError("确认口令不匹配，未发送运动指令")


def gdk_result_is_success(result: Any, gdk: Any) -> bool:
    """兼容 GDKRes、整数和布尔绑定；未知类型按失败处理。"""
    # bool 是 int 的子类；必须先处理，否则 False 会与枚举值 0 误判为相等。
    if isinstance(result, bool):
        return result
    success = getattr(getattr(gdk, "GDKRes", object()), "kSuccess", object())
    try:
        if result == success:
            return True
    except Exception:
        pass
    value = getattr(result, "value", result)
    if isinstance(value, bool):
        return value
    if isinstance(value, int):
        return value == 0
    return False


def require_gdk_success(action: str, result: Any, gdk: Any) -> None:
    if not gdk_result_is_success(result, gdk):
        raise RuntimeError(f"{action} 返回失败或未知结果: {result!r}")


def require_optional_gdk_success(action: str, result: Any, gdk: Any) -> None:
    """部分 GDK Python 接口成功时返回 None、失败时直接抛异常。"""
    if result is not None:
        require_gdk_success(action, result, gdk)


def request_chassis_control_checked(pnc: Any, gdk: Any) -> None:
    try:
        result = pnc.request_chassis_control(0)
    except BaseException as exc:
        raise RuntimeError(
            "RequestChassisControl failed：PNC 任务可能未处于 IDLE/FAIL/SUCCESS/CANCELED，"
            "请先在控制终端正常结束导航或其他底盘任务"
        ) from exc
    require_optional_gdk_success("request_chassis_control", result, gdk)


def configure_audio(interaction: Any, gdk: Any, volume: int) -> None:
    """按 SDK 4.1.5 的 Interaction 顺序配置音频；不改变关闭状态。"""
    require_optional_gdk_success(
        "set_audio_switch(True)", interaction.set_audio_switch(True), gdk
    )
    require_optional_gdk_success("set_volume", interaction.set_volume(volume), gdk)
    time.sleep(AUDIO_CONFIG_SETTLE_S)


def play_remote_audio(interaction: Any, gdk: Any, remote_audio_path: str) -> None:
    """播放 media_manager 已上传的远端资源；成功时 Python API 返回 None。"""
    remote = validate_remote_audio_path(remote_audio_path)
    result = interaction.play_audio(remote)
    require_optional_gdk_success("play_audio", result, gdk)


def audio_test_command(
    local_audio_path: str,
    remote_audio_path: str,
    volume: int,
    test_seconds: float,
    output: Path | None = None,
) -> None:
    """仅测试音频链路，不发送任何关节或底盘指令。"""
    local_metadata = inspect_audio_file(Path(local_audio_path))
    remote = validate_remote_audio_path(remote_audio_path)
    remote_media_check = verify_remote_media_path(remote)
    if not (1.0 <= test_seconds <= 60.0):
        raise ValueError("audio-test-seconds 必须在 1-60 秒之间")
    print("\n音频测试不会控制关节或底盘，但会从机器人扬声器播放音乐。")
    print(f"本地校验文件: {local_metadata['path']}")
    print(f"机器人播放路径: {remote}")
    typed = input("请输入精确口令 PLAY_AUDIO_ONLY_V3_3: ").strip()
    if typed != "PLAY_AUDIO_ONLY_V3_3":
        raise RuntimeError("确认口令不匹配，未播放音频")

    def task(gdk: Any) -> None:
        report: Dict[str, Any] = {
            "program": PROGRAM_NAME,
            "version": PROGRAM_VERSION,
            "mode": "AUDIO_LINK_TEST_NO_MOTION",
            "local_audio_validation": local_metadata,
            "remote_audio_path": remote,
            "remote_media_check": remote_media_check,
            "volume": volume,
            "requested_observation_seconds": test_seconds,
            "interaction_settle_seconds": INTERACTION_INIT_SETTLE_S,
            "play_audio_returned_without_exception": False,
            "audible_output_confirmed": None,
        }
        try:
            interaction = gdk.Interaction()
            time.sleep(INTERACTION_INIT_SETTLE_S)
            configure_audio(interaction, gdk, volume)
            play_remote_audio(interaction, gdk, remote)
            report["play_audio_returned_without_exception"] = True
            time.sleep(test_seconds)
            print(
                "AUDIO CALL ACCEPTED：SDK 调用未抛异常；请以现场是否听到音乐作为最终结果。"
            )
        except BaseException as exc:
            report["error"] = f"{type(exc).__name__}: {exc}"
            raise
        finally:
            # SDK 4.1.5 未提供 stop_audio；切换 audio switch 会改变全局音频状态并产生咔哒声。
            # 保持开启，交由 gdk_release 在观察窗口结束后释放会话。
            write_report("g2_dance_v3_3_audio_link_test", report, output)

    with_gdk_session(task)


def send_servo(
    robot: Any,
    gdk: Any,
    joint_names: Sequence[str],
    positions: Sequence[float],
) -> None:
    if len(joint_names) != len(positions) or not joint_names:
        raise ValueError("joint_names 与 positions 必须非空且长度一致")
    if len(set(joint_names)) != len(joint_names):
        raise ValueError("joint_names 不允许重复")
    if any(not math.isfinite(float(value)) for value in positions):
        raise ValueError("joint_positions 包含非有限值")
    req = gdk.JointServoControlReq()
    req.control_period = SERVO_CONTROL_PERIOD_S
    req.joint_names = list(joint_names)
    req.joint_positions = list(positions)
    req.joint_velocities = []
    result = robot.joint_servo_control(req, enable_low_latency=False)
    require_gdk_success("joint_servo_control", result, gdk)


def make_twist(gdk: Any, angular_z: float = 0.0) -> Any:
    twist = gdk.Twist()
    twist.linear.x = 0.0
    twist.linear.y = 0.0
    twist.linear.z = 0.0
    twist.angular.x = 0.0
    twist.angular.y = 0.0
    twist.angular.z = float(angular_z)
    return twist


def zero_chassis(pnc: Any, gdk: Any, repeats: int = 8) -> None:
    for _ in range(repeats):
        try:
            pnc.move_chassis(make_twist(gdk, 0.0))
        except Exception as exc:
            print(f"[WARN] 底盘零速指令失败: {exc}", file=sys.stderr)
        time.sleep(0.05)


def sleep_until(target: float, stop_event: threading.Event | None = None) -> bool:
    while True:
        if stop_event is not None and stop_event.is_set():
            return False
        remaining = target - time.monotonic()
        if remaining <= 0:
            return True
        time.sleep(min(remaining, 0.002))


def execute_position_sequence(
    robot: Any,
    gdk: Any,
    joint_names: Sequence[str],
    positions: Sequence[Sequence[float]],
    rate_hz: float,
    stop: StopState,
    pnc: Any | None = None,
    chassis_profile: Any | None = None,
    feedback_policy: FeedbackPolicy | None = None,
) -> Dict[str, Any]:
    if not positions:
        raise ValueError("positions 不能为空")
    if any(len(pose) != len(joint_names) for pose in positions):
        raise ValueError("每个 pose 必须与 joint_names 长度一致")
    if feedback_policy is not None:
        unknown = [name for name in feedback_policy.joint_names if name not in joint_names]
        if unknown:
            raise ValueError(f"反馈策略包含非受控关节: {unknown}")
    command_index = {name: i for i, name in enumerate(joint_names)}
    dt = 1.0 / rate_hz
    start = time.monotonic()
    next_chassis = start
    next_feedback = start
    consecutive_late = 0
    consecutive_tracking_errors = 0
    max_lateness = 0.0
    feedback_samples = 0
    max_tracking_error = 0.0
    max_tracking_error_by_joint = {
        name: 0.0 for name in (feedback_policy.joint_names if feedback_policy else ())
    }
    sent = 0
    for index, pose in enumerate(positions):
        if stop.event.is_set():
            break
        target_time = start + index * dt
        if not sleep_until(target_time, stop.event):
            break
        lateness = time.monotonic() - target_time
        max_lateness = max(max_lateness, lateness)
        if lateness > MAX_LATE_TICK_S:
            consecutive_late += 1
        else:
            consecutive_late = 0
        if consecutive_late >= MAX_CONSECUTIVE_LATE_TICKS:
            raise RuntimeError(f"100 Hz 调度连续超时，最大延迟 {max_lateness:.4f}s")
        send_servo(robot, gdk, joint_names, pose)
        sent += 1

        now = time.monotonic()
        if feedback_policy is not None and now >= next_feedback:
            live, _ = extract_named_state(robot.get_joint_states(), feedback_policy.joint_names)
            feedback_samples += 1
            sample_max = 0.0
            for name in feedback_policy.joint_names:
                error = abs(live[name] - float(pose[command_index[name]]))
                sample_max = max(sample_max, error)
                max_tracking_error_by_joint[name] = max(max_tracking_error_by_joint[name], error)
            max_tracking_error = max(max_tracking_error, sample_max)
            if now - start >= feedback_policy.grace_s and sample_max > feedback_policy.max_tracking_error_rad:
                consecutive_tracking_errors += 1
            else:
                consecutive_tracking_errors = 0
            if consecutive_tracking_errors >= feedback_policy.max_consecutive_errors:
                raise RuntimeError(
                    "关节跟踪误差连续超限: "
                    f"{sample_max:.4f} rad > {feedback_policy.max_tracking_error_rad:.4f} rad"
                )
            next_feedback = now + feedback_policy.interval_s

        if pnc is not None and chassis_profile is not None and now >= next_chassis:
            choreography_t = index * dt
            pnc.move_chassis(make_twist(gdk, chassis_profile(choreography_t)))
            next_chassis += 1.0 / CHASSIS_RATE_HZ
    return {
        "sent_servo_points": sent,
        "max_lateness_s": round(max_lateness, 6),
        "feedback_samples": feedback_samples,
        "max_tracking_error_rad": round(max_tracking_error, 6),
        "max_tracking_error_by_joint_rad": {
            name: round(value, 6) for name, value in max_tracking_error_by_joint.items()
        },
    }


def safe_hold_current_position(
    robot: Any,
    gdk: Any,
    joint_names: Sequence[str],
    duration_s: float = SAFE_HOLD_DURATION_S,
) -> Dict[str, Any]:
    """异常后的尽力保持。失败时不得把结果描述为已安全停止。"""
    report: Dict[str, Any] = {
        "attempted": True,
        "confirmed": False,
        "physical_estop_required_if_motion_or_risk_remains": True,
    }
    try:
        live, errors = extract_named_state(robot.get_joint_states(), joint_names)
        hold = [live[name] for name in joint_names]
        repeats = max(1, int(round(duration_s * SAFE_HOLD_RATE_HZ)))
        for _ in range(repeats):
            send_servo(robot, gdk, joint_names, hold)
            time.sleep(1.0 / SAFE_HOLD_RATE_HZ)
        after, after_errors = extract_named_state(robot.get_joint_states(), joint_names)
        report.update({
            "confirmed": True,
            "sent_hold_points": repeats,
            "hold_positions": hold,
            "before_error_codes": errors,
            "after_error_codes": after_errors,
            "after_positions": after,
        })
    except BaseException as exc:
        report["error"] = f"{type(exc).__name__}: {exc}"
    return report


def return_to_baseline(robot: Any, gdk: Any, current: Sequence[float], baseline: Sequence[float], stop: StopState) -> Dict[str, Any]:
    steps = int(NORMAL_RETURN_S * SERVO_RATE_HZ) + 1
    sequence = []
    for i in range(steps):
        s = smoothstep5(i / (steps - 1))
        sequence.append([float(a) + (float(b) - float(a)) * s for a, b in zip(current, baseline)])
    return execute_position_sequence(
        robot, gdk, ALL_JOINTS, sequence, SERVO_RATE_HZ, stop,
        feedback_policy=FeedbackPolicy(tuple(ALL_JOINTS)),
    )


def motion_group_joints(group: str) -> List[str]:
    groups = {
        "arms": ARM_JOINTS,
        "waist": WAIST_JOINTS,
        "head": HEAD_JOINTS,
    }
    if group not in groups:
        raise ValueError(f"未知 micro-test group: {group}")
    return list(groups[group])


def micro_target(
    group: str,
    baseline: Mapping[str, float],
    limits: Mapping[str, Mapping[str, float]],
) -> Tuple[List[str], List[float]]:
    controlled = motion_group_joints(group)
    delta = {name: 0.0 for name in controlled}
    if group == "arms":
        # V3.3 代表性分组姿态约为 V3.1 micro-test 的 2-3 倍；仍小于完整舞蹈峰值。
        pattern = [0.060, 0.090, -0.050, 0.070, 0.030, 0.025, 0.030]
        for name, value in zip(LEFT_ARM_JOINTS, pattern):
            delta[name] = value
        for name, value in zip(RIGHT_ARM_JOINTS, [-pattern[0], pattern[1], -pattern[2], pattern[3], -pattern[4], pattern[5], -pattern[6]]):
            delta[name] = value
    elif group == "waist":
        for name, value in zip(WAIST_JOINTS, [0.020, 0.020, -0.030, 0.020, 0.040]):
            delta[name] = value
    elif group == "head":
        for name, value in zip(HEAD_JOINTS, [0.040, 0.020, -0.030]):
            delta[name] = value

    target = []
    for name in controlled:
        value = float(baseline[name]) + delta[name]
        low = float(limits[name]["min"]) + LIMIT_MARGIN_RAD
        high = float(limits[name]["max"]) - LIMIT_MARGIN_RAD
        if not (low <= value <= high):
            raise RuntimeError(f"micro-test 目标越限: {name}={value}")
        target.append(value)
    return controlled, target


def micro_group_preflight(robot: Any, group: str) -> Tuple[Dict[str, float], Dict[str, Dict[str, float]], Dict[str, Any]]:
    """Read-only group-specific gate. Full-body faults and physical limits remain mandatory.

    The 0.05 rad trajectory margin applies only to joints actually commanded.
    """
    whole_body = check_whole_body_status(robot)
    states = robot.get_joint_states()
    baseline, errors = extract_live_state(states)
    raw_limits = robot.get_joint_limits()
    limits = {
        name: {"min": float(raw_limits[name]["min"]), "max": float(raw_limits[name]["max"])}
        for name in ALL_JOINTS if name in raw_limits
    }
    validate_sources(baseline, limits)  # All 22 joints: physical limits, not dance margin.
    controlled = motion_group_joints(group)
    for name in controlled:
        low = limits[name]["min"] + LIMIT_MARGIN_RAD
        high = limits[name]["max"] - LIMIT_MARGIN_RAD
        value = baseline[name]
        if not (low <= value <= high):
            raise RuntimeError(
                f"受控关节启动姿态不满足安全裕量: {name}={value:.6f}, safe=[{low:.6f},{high:.6f}]"
            )
    report = {
        "program": PROGRAM_NAME, "version": PROGRAM_VERSION,
        "mode": "MICRO_GROUP_PREFLIGHT_READ_ONLY_NO_MOTION",
        "group": group, "controlled_joints": controlled,
        "full_dance_plan_generated": False,
        "joint_state_nums": states.get("nums"), "joint_error_codes": errors,
        "baseline_motor_position": baseline, "limits": limits,
        "whole_body_status": whole_body,
        "reset_vs_reference_rad": {
            name: round(baseline[name] - REFERENCE_BASELINE[name], 6)
            for name in ALL_JOINTS
        },
        "noncontrolled_joints_not_checked_against_dance_margin": True,
    }
    return baseline, limits, report


def micro_test_command(group: str, cfg: DanceConfig) -> None:
    require_motion_gate(group, "EXECUTE_V3_3_MICRO_TEST")

    def task(gdk: Any) -> None:
        robot = gdk.Robot()
        baseline, limits, report = micro_group_preflight(robot, group)
        controlled, target_pose = micro_target(group, baseline, limits)
        start_pose = [baseline[name] for name in controlled]
        half_steps = int(2.0 * SERVO_RATE_HZ) + 1
        outward = []
        inward = []
        for i in range(half_steps):
            s = smoothstep5(i / (half_steps - 1))
            outward.append([a + (b - a) * s for a, b in zip(start_pose, target_pose)])
            inward.append([b + (a - b) * s for a, b in zip(start_pose, target_pose)])
        stop = StopState()
        stats: Dict[str, Any] = {"controlled_joints": controlled}
        safe_stop: Dict[str, Any] | None = None
        try:
            policy = FeedbackPolicy(tuple(controlled), max_tracking_error_rad=0.06)
            stats["outward"] = execute_position_sequence(
                robot, gdk, controlled, outward, SERVO_RATE_HZ, stop,
                feedback_policy=policy,
            )
            time.sleep(0.10)
            peak, peak_errors = extract_named_state(robot.get_joint_states(), controlled)
            progress: Dict[str, float] = {}
            insufficient: Dict[str, Dict[str, float]] = {}
            for i, name in enumerate(controlled):
                intended = target_pose[i] - start_pose[i]
                actual = peak[name] - start_pose[i]
                progress[name] = actual
                minimum = max(0.004, abs(intended) * 0.20)
                if actual * intended <= 0.0 or abs(actual) < minimum:
                    insufficient[name] = {
                        "intended_delta_rad": intended,
                        "actual_delta_rad": actual,
                        "minimum_progress_rad": minimum,
                    }
            stats["peak_motor_position"] = peak
            stats["peak_error_codes"] = peak_errors
            stats["peak_progress_rad"] = progress
            if insufficient:
                raise RuntimeError(f"micro-test 方向或运动进度不符合预期: {insufficient}")

            stats["inward"] = execute_position_sequence(
                robot, gdk, controlled, inward[1:], SERVO_RATE_HZ, stop,
                feedback_policy=policy,
            )
            time.sleep(0.10)
            after_states = robot.get_joint_states()
            after, after_errors = extract_named_state(after_states, controlled)
            return_error = {
                name: abs(after[name] - baseline[name]) for name in controlled
            }
            if max(return_error.values(), default=0.0) > 0.05:
                raise RuntimeError(f"micro-test 返回起点误差过大: {return_error}")
            report.update({
                "mode": "REAL_MOTION_MICRO_TEST",
                "group": group,
                "controlled_joints": controlled,
                "execution": stats,
                "after_motor_position": after,
                "after_error_codes": after_errors,
                "return_error_rad": return_error,
            })
            print("MICRO TEST COMPLETE：反馈方向、运动进度和返回误差检查通过；仍需目视确认无碰撞。")
        except BaseException as exc:
            stop.fail("micro-test", exc)
            safe_stop = safe_hold_current_position(robot, gdk, controlled)
            report.update({
                "mode": "REAL_MOTION_MICRO_TEST_ABORTED",
                "group": group,
                "controlled_joints": controlled,
                "execution": stats,
                "errors": list(stop.errors),
                "safe_hold": safe_stop,
            })
            raise
        finally:
            stop.event.set()
            write_report(f"g2_dance_v3_3_micro_{group}", report)
    with_gdk_session(task)


def chassis_readonly_snapshot(robot: Any) -> Dict[str, Any]:
    """Chassis-specific gate: no dance trajectory and no joint motion."""
    whole = check_whole_body_status(robot)
    data = robot.get_joint_states()
    baseline, errors = extract_live_state(data)
    limits_raw = robot.get_joint_limits()
    limits = {name: {"min": float(limits_raw[name]["min"]),
                     "max": float(limits_raw[name]["max"])} for name in ALL_JOINTS}
    validate_sources(baseline, limits)  # physical limits only, NOT dance safety margin
    power = robot.get_chassis_power_state() if hasattr(robot, "get_chassis_power_state") else None
    return {"timestamp_ns": data.get("timestamp"), "joint_count": data.get("nums"),
            "joint_positions_rad": baseline, "joint_errors": errors,
            "joint_limits": limits, "whole_body_status": whole,
            "chassis_power_state": str(power) if power is not None else None}


def pnc_task_snapshot(pnc: Any) -> Dict[str, Any]:
    """Read-only PNC state; never cancel or forcibly override a task."""
    if not hasattr(pnc, "get_task_state"):
        return {"available": False}
    state = pnc.get_task_state()
    if isinstance(state, dict):
        return {"available": True, "state": str(state.get("state")),
                "task_id": str(state.get("id"))}
    return {"available": True, "state": str(getattr(state, "state", "UNKNOWN")),
            "task_id": str(getattr(state, "id", "UNKNOWN"))}


def chassis_test_command(direction: str) -> None:
    require_motion_gate(f"chassis-{direction}", "EXECUTE_V3_3_CHASSIS_TEST")
    def task(gdk: Any) -> None:
        robot = gdk.Robot()
        pnc = gdk.Pnc()
        report: Dict[str, Any] = {
            "program": PROGRAM_NAME, "version": PROGRAM_VERSION,
            "mode": "CHASSIS_TEST_NOT_STARTED", "direction_intent": direction,
            "no_joint_commands": True, "full_dance_plan_generated": False,
            "control_granted": False, "sent_chassis_points": 0,
            "zero_velocity_attempts": 0,
        }
        acquired = False
        try:
            before = chassis_readonly_snapshot(robot)
            report["before"] = before
            report["reset_vs_reference_rad"] = {
                n: round(before["joint_positions_rad"][n] - REFERENCE_BASELINE[n], 6)
                for n in ALL_JOINTS
            }
            report["pnc_before"] = pnc_task_snapshot(pnc)
            # GDK 4.1.5 requires PNC control; never bypass a denied request.
            request_chassis_control_checked(pnc, gdk)
            acquired = True
            report["control_granted"] = True
            time.sleep(0.5)
            sign = 1.0 if direction == "left" else -1.0
            duration = 1.0
            peak = 0.08 * sign
            report["peak_angular_z_rad_s"] = peak
            report["duration_s"] = duration
            zero_chassis(pnc, gdk)
            report["zero_velocity_attempts"] += 8
            start = time.monotonic()
            while time.monotonic() - start < duration:
                t = time.monotonic() - start
                omega = peak * math.sin(math.pi * t / duration)
                require_optional_gdk_success("move_chassis", pnc.move_chassis(make_twist(gdk, omega)), gdk)
                report["sent_chassis_points"] += 1
                sleep_until(start + report["sent_chassis_points"] / CHASSIS_RATE_HZ)
            report["mode"] = "CHASSIS_COMMANDS_SENT_DIRECTION_UNVERIFIED"
            print("底盘测试指令已发送；方向与实际转角仍需现场确认。")
        except BaseException as exc:
            report["mode"] = "CHASSIS_TEST_ABORTED"
            report["error"] = f"{type(exc).__name__}: {exc}"
            raise
        finally:
            if acquired:
                try:
                    zero_chassis(pnc, gdk)
                    report["zero_velocity_attempts"] += 8
                except BaseException as exc:
                    report["zero_velocity_error"] = str(exc)
                try:
                    report["pnc_after"] = pnc_task_snapshot(pnc)
                except BaseException as exc:
                    report["pnc_after_error"] = str(exc)
            try:
                after = chassis_readonly_snapshot(robot)
                report["after"] = after
                if "before" in report:
                    report["joint_delta_during_test_rad"] = {
                        n: round(after["joint_positions_rad"][n] - report["before"]["joint_positions_rad"][n], 6)
                        for n in ALL_JOINTS
                    }
            except BaseException as exc:
                report["after_read_error"] = str(exc)
            write_report(f"g2_dance_v3_3_chassis_{direction}_fixed", report)
    with_gdk_session(task)


def show_command(local_audio_path: str, remote_audio_path: str, cfg: DanceConfig) -> None:
    """V3.4 fixed-chassis choreography. No PNC, Interaction or O10 calls."""
    raise RuntimeError("未采集真实抱拳/比心姿态，禁止整舞")
    def task(gdk: Any) -> None:
        robot = gdk.Robot()
        baseline, _, plan, report = live_preflight(robot, cfg)
        stop = StopState()
        execution = {}
        complete = False
        def on_signal(signum, _frame):
            stop.event.set()
        old_int = signal.signal(signal.SIGINT, on_signal)
        old_term = signal.signal(signal.SIGTERM, on_signal)
        try:
            print("V3.4 fixed chassis, silent 30-second choreography; O10 fist unchanged")
            execution = execute_position_sequence(
                robot, gdk, ALL_JOINTS, plan.positions, cfg.servo_rate_hz, stop,
                feedback_policy=FeedbackPolicy(tuple(ALL_JOINTS)),
            )
            if stop.event.is_set() or stop.errors:
                raise RuntimeError("Motion interrupted: " + "; ".join(stop.errors))
            complete = True
            report.update({"mode": "V3_4_SILENT_FIXED_CHASSIS", "execution": execution,
                           "normal_complete": True, "o10": "unchanged_closed_fist"})
        except BaseException as exc:
            stop.fail("show_v34", exc)
            report.update({"mode": "V3_4_ABORTED", "execution": execution,
                           "normal_complete": False, "errors": list(stop.errors)})
            raise
        finally:
            stop.event.set()
            if not complete:
                report["safe_hold"] = safe_hold_current_position(robot, gdk, ALL_JOINTS)
            signal.signal(signal.SIGINT, old_int)
            signal.signal(signal.SIGTERM, old_term)
            write_report("g2_dance_v3_4_show", report)
    with_gdk_session(task)


def quick_self_test_command(output: Path | None = None) -> Dict[str, Any]:
    """无需 GDK/机器人/真实时钟的快速回归测试。"""
    started = time.perf_counter()
    checks: List[Dict[str, Any]] = []

    def check(name: str, condition: bool, detail: Any = None) -> None:
        checks.append({"name": name, "pass": bool(condition), "detail": detail})
        if not condition:
            raise AssertionError(f"quick-self-test 失败: {name}: {detail}")

    plan = build_plan(REFERENCE_BASELINE, REFERENCE_LIMITS, DanceConfig())
    check("default_plan_points", len(plan.positions) == 3001, len(plan.positions))
    check("default_plan_joint_count", all(len(p) == 22 for p in plan.positions))
    check(
        "default_plan_finite",
        all(math.isfinite(value) for pose in plan.positions for value in pose),
    )
    check("larger_motion_default_amplitude", DanceConfig().amplitude == 0.55)
    peaks = plan.summary["peak_abs_offset_rad"]
    check("v34_arm_peak", max(peaks[name] for name in ARM_JOINTS) > 0.03)
    check("v34_waist_peak", max(peaks[name] for name in WAIST_JOINTS) > 0.02)
    check("v34_head_peak", max(peaks[name] for name in HEAD_JOINTS) > 0.01)
    check("portable_local_audio_path", str(PACKAGE_DIR / "media") in DEFAULT_LOCAL_AUDIO_PATH)
    check(
        "remote_audio_under_gdk_resources",
        validate_remote_audio_path(DEFAULT_REMOTE_AUDIO_PATH) == DEFAULT_REMOTE_AUDIO_PATH,
    )
    invalid_remote_paths_rejected = True
    for rejected in (
        "hbfs_chorus_30s.wav",
        "/tmp/hbfs_chorus_30s.wav",
        "/home/agi/gdk_resources/../outside.wav",
    ):
        try:
            validate_remote_audio_path(rejected)
        except ValueError:
            pass
        else:
            invalid_remote_paths_rejected = False
    check("reject_invalid_remote_audio_paths", invalid_remote_paths_rejected)

    expected_groups = {"arms": 14, "waist": 5, "head": 3}
    for group, expected_count in expected_groups.items():
        names, target = micro_target(group, REFERENCE_BASELINE, REFERENCE_LIMITS)
        check(f"{group}_controlled_count", len(names) == expected_count, names)
        check(f"{group}_target_count", len(target) == expected_count)
        check(f"{group}_does_not_control_other_joints", set(names) == set(motion_group_joints(group)))

    class FakeReq:
        pass

    class FakeRes:
        kSuccess = 0

    class FakeGdk:
        GDKRes = FakeRes
        JointServoControlReq = FakeReq

    class FakeRobot:
        def __init__(self) -> None:
            self.request: Any | None = None

        def joint_servo_control(self, request: Any, enable_low_latency: bool = False) -> int:
            self.request = request
            return 0

    fake = FakeRobot()
    arm_names, arm_target = micro_target("arms", REFERENCE_BASELINE, REFERENCE_LIMITS)
    send_servo(fake, FakeGdk, arm_names, arm_target)
    check("servo_request_arms_only", fake.request.joint_names == arm_names, fake.request.joint_names)
    check("gdk_enum_or_zero_success", gdk_result_is_success(0, FakeGdk))
    check("gdk_bool_success", gdk_result_is_success(True, FakeGdk))
    check("gdk_unknown_rejected", not gdk_result_is_success("success", FakeGdk))

    launch, relaunch_env = build_gdk_relaunch(["preflight"])
    shell = launch[2]
    check("runtime_clears_positional_args_before_env", "set --\nsource" in shell)
    check("runtime_preserves_requested_command", launch[-1] == "preflight", launch)
    check("runtime_loop_guard", relaunch_env.get("G2_DANCE_V3_RUNTIME_READY") == "1")

    elapsed = time.perf_counter() - started
    report = {
        "program": PROGRAM_NAME,
        "version": PROGRAM_VERSION,
        "mode": "QUICK_SELF_TEST_NO_GDK_NO_MOTION",
        "checks": checks,
        "passed": sum(1 for item in checks if item["pass"]),
        "total": len(checks),
        "elapsed_s": round(elapsed, 6),
    }
    write_report("g2_dance_v3_3_quick_self_test", report, output)
    print(f"QUICK SELF-TEST PASS: {report['passed']}/{report['total']}，{elapsed:.3f}s")
    return report


def add_common(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--bpm", type=float, default=DEFAULT_BPM)
    parser.add_argument(
        "--amplitude", type=float, default=DEFAULT_AMPLITUDE,
        help=f"{MIN_AMPLITUDE:.2f}-{MAX_AMPLITUDE:.2f}；V3.3 默认 {DEFAULT_AMPLITUDE:.2f}",
    )
    parser.add_argument("--motion-delay", type=float, default=0.15,
                        help="音乐开始后动作延迟，0.00-0.50s")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="G2 / GDK 4.1.5 / 30 秒 HBFS 高潮舞蹈 + 音乐 V3.3"
    )
    sub = parser.add_subparsers(dest="command", required=True)

    self_test = sub.add_parser("self-test", help="快速离线回归；不导入 GDK，不运动")
    self_test.add_argument("--output", type=Path)

    audio_check = sub.add_parser("audio-check", help="离线检查 30 秒 WAV；不导入 GDK，不运动")
    audio_check.add_argument("--audio", default=DEFAULT_LOCAL_AUDIO_PATH)
    audio_check.add_argument("--output", type=Path)

    audio_test = sub.add_parser("audio-test", help="GDK 独立播放链路测试；不发送运动指令")
    audio_test.add_argument("--local-audio", default=DEFAULT_LOCAL_AUDIO_PATH,
                            help="开发机上的 WAV，仅用于格式校验")
    audio_test.add_argument("--remote-audio", default=DEFAULT_REMOTE_AUDIO_PATH,
                            help="media_manager ls 返回的机器人端绝对路径")
    audio_test.add_argument("--volume", type=int, default=35, choices=range(0, 101), metavar="0-100")
    audio_test.add_argument("--seconds", type=float, default=10.0)
    audio_test.add_argument("--output", type=Path)

    dry = sub.add_parser("dry-run", help="离线校验参考真机姿态；不导入 GDK，不运动")
    add_common(dry)
    dry.add_argument("--output", type=Path)

    pre = sub.add_parser("preflight", help="连接 G2，只读状态/限位并构建轨迹；不运动")
    add_common(pre)
    pre.add_argument("--output", type=Path)

    micro = sub.add_parser("micro-test", help="单组小幅运动；默认总闸关闭")
    add_common(micro)
    micro.add_argument("--group", choices=["arms", "waist", "head"], required=True)

    chassis = sub.add_parser("chassis-test", help="底盘约 1 秒低速方向测试；默认总闸关闭")
    chassis.add_argument("--direction", choices=["left", "right"], required=True)

    show = sub.add_parser("show", help="完整 30 秒音乐+舞蹈；默认总闸关闭")
    add_common(show)
    show.add_argument("--local-audio", default=DEFAULT_LOCAL_AUDIO_PATH,
                      help="开发机上的 30 秒 WAV，仅用于启动前校验")
    show.add_argument("--remote-audio", default=DEFAULT_REMOTE_AUDIO_PATH,
                      help="机器人端实际播放路径")
    show.add_argument("--volume", type=int, default=35, choices=range(0, 101), metavar="0-100")
    show.add_argument("--countdown", type=float, default=5.0)

    prep = sub.add_parser("prepare-audio", help="从合法音源截取 30 秒 PCM WAV")
    prep.add_argument("--source", type=Path, required=True)
    prep.add_argument("--start", type=float, required=True)
    prep.add_argument("--duration", type=float, default=DURATION_S)
    prep.add_argument("--output", type=Path, default=Path(DEFAULT_LOCAL_AUDIO_PATH))
    return parser


def capture_pose(label: str) -> None:
    # Read-only capture. No robot movement, no drag-mode changes.
    def run(gdk):
        robot = gdk.Robot()
        time.sleep(1.0)
        raw = robot.get_joint_states()
        by_name = {x.get("name"): x for x in raw.get("states", [])}
        names = ARM_JOINTS + WAIST_JOINTS + HEAD_JOINTS
        missing = [n for n in names if n not in by_name]
        if missing: raise RuntimeError(f"Missing joints: {missing}")
        limits = robot.get_joint_limits()
        joints = {}
        for n in names:
            v = by_name[n]
            pos = float(v["motor_position"])
            vel = float(v.get("motor_velocity", 0.0))
            code = int(v.get("error_code", 0))
            if not math.isfinite(pos) or not math.isfinite(vel) or code != 0:
                raise RuntimeError(f"Invalid joint state: {n}, error={code}")
            if not float(limits[n]["min"]) <= pos <= float(limits[n]["max"]):
                raise RuntimeError(f"Joint beyond physical limit: {n}")
            joints[n] = {"motor_position": pos, "motor_velocity": vel, "error_code": code}
        time.sleep(0.35)
        second = {x.get("name"): x for x in robot.get_joint_states().get("states", [])}
        if any(n not in second for n in names): raise RuntimeError("Second sample incomplete")
        drift = max(abs(float(second[n]["motor_position"]) - joints[n]["motor_position"]) for n in names)
        if drift > 0.008: raise RuntimeError(f"Robot still moving: drift={drift:.6f} rad")
        report = {"version": PROGRAM_VERSION, "mode": "READ_ONLY_MANUAL_TEACH",
                  "pose": label, "timestamp_ns": raw.get("timestamp"),
                  "joint_states": joints, "max_drift_rad": drift,
                  "left_arm_rad": [joints[n]["motor_position"] for n in LEFT_ARM_JOINTS],
                  "right_arm_rad": [joints[n]["motor_position"] for n in RIGHT_ARM_JOINTS],
                  "waist_rad": [joints[n]["motor_position"] for n in WAIST_JOINTS],
                  "head_rad": [joints[n]["motor_position"] for n in HEAD_JOINTS],
                  "visual_clearance_verified": False}
        write_report(f"g2_dance_v3_4_pose_{label}", report)
        for group in (LEFT_ARM_JOINTS, RIGHT_ARM_JOINTS):
            print(" ".join(f"{n}={joints[n]['motor_position']:.6f}" for n in group))
        print("CAPTURE PASS: 22 joints, no motion command")
    with_gdk_session(run)



# V3.5: full-body, read-only beat teaching. No PNC, audio, finger commands or playback.
BEAT_LABELS = [
    "01_ready", "02_greeting_left", "03_greeting_center", "04_greeting_right",
    "05_greeting_center", "06_greeting_left", "07_greeting_right",
    "08_front", "09_arms_raise", "10_heart_final",
]
BEAT_SECONDS = [3, 4, 3, 4, 3, 3, 3, 2, 3, 2]  # total 30 seconds
BEAT_STORE = Path(__file__).resolve().parent / "reports" / "dance_keyframes" / "g2_v3_5_beats.json"


def load_beats():
    if not BEAT_STORE.exists():
        return {"schema": 1, "version": "3.5", "joint_names": list(ALL_JOINTS),
                "beats": {}, "durations_s": BEAT_SECONDS}
    data = json.loads(BEAT_STORE.read_text(encoding="utf-8"))
    if data.get("joint_names") != list(ALL_JOINTS) or data.get("schema") != 1:
        raise RuntimeError("Keyframe file joint order/schema mismatch")
    return data


def save_beats(data):
    BEAT_STORE.parent.mkdir(parents=True, exist_ok=True)
    import os
    import tempfile
    fd, temp = tempfile.mkstemp(prefix=".beats_", suffix=".tmp", dir=str(BEAT_STORE.parent))
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            json.dump(data, f, ensure_ascii=False, indent=2)
            f.flush(); os.fsync(f.fileno())
        os.replace(temp, BEAT_STORE)
    finally:
        if os.path.exists(temp): os.unlink(temp)


def capture_beat(index):
    if not 1 <= index <= len(BEAT_LABELS): raise ValueError("Beat must be 1..10")
    def run(gdk):
        robot = gdk.Robot()
        time.sleep(1.0)
        raw = robot.get_joint_states()
        states = {v.get("name"): v for v in raw.get("states", [])}
        limits = robot.get_joint_limits()
        positions = {}
        for n in ALL_JOINTS:
            if n not in states or n not in limits: raise RuntimeError("Missing state/limit: " + n)
            v = states[n]
            pos = float(v["motor_position"])
            vel = float(v.get("motor_velocity", 0.0))
            if not math.isfinite(pos) or not math.isfinite(vel) or int(v.get("error_code", 0)) != 0:
                raise RuntimeError("Invalid joint state: " + n)
            if not float(limits[n]["min"]) <= pos <= float(limits[n]["max"]):
                raise RuntimeError("Joint outside physical limits: " + n)
            positions[n] = pos
        time.sleep(0.35)
        later = {v.get("name"): v for v in robot.get_joint_states().get("states", [])}
        if any(n not in later for n in ALL_JOINTS): raise RuntimeError("Incomplete second reading")
        drift = max(abs(float(later[n]["motor_position"]) - positions[n]) for n in ALL_JOINTS)
        if drift > 0.008: raise RuntimeError("Pose not stable: %.6f rad" % drift)
        data = load_beats()
        key = str(index)
        data["beats"][key] = {"label": BEAT_LABELS[index-1], "positions_rad": positions,
                              "max_drift_rad": drift, "captured_at": datetime.now().isoformat(),
                              "clearance_approved": False}
        save_beats(data)
        write_report("g2_v3_5_capture_beat_%02d" % index,
                     {"mode": "READ_ONLY", "beat": index, "label": BEAT_LABELS[index-1],
                      "joint_states_rad": positions, "max_drift_rad": drift})
        print("CAPTURE PASS: beat %d, 22/22 joints, drift %.6f rad" % (index, drift))
        print("Saved:", BEAT_STORE)
    with_gdk_session(run)


def inspect_beats():
    data = load_beats()
    for i, label in enumerate(BEAT_LABELS, 1):
        entry = data["beats"].get(str(i))
        print("%02d %-24s %2ds %s" % (i, label, data["durations_s"][i-1],
                                      "CAPTURED" if entry else "MISSING"))
    print("Total:", sum(data["durations_s"]), "seconds")
    print("File:", BEAT_STORE)


def validate_beats():
    data = load_beats()
    if len(data["beats"]) != len(BEAT_LABELS):
        raise RuntimeError("Not all 10 beats captured")
    if len(data["durations_s"]) != len(BEAT_LABELS) or abs(sum(data["durations_s"]) - 30) > 1e-6:
        raise RuntimeError("Durations must sum to 30s")
    max_speed_ratio = 0.0
    for i in range(1, 11):
        entry = data["beats"][str(i)]
        positions = entry["positions_rad"]
        if set(positions) != set(ALL_JOINTS) or any(not math.isfinite(float(x)) for x in positions.values()):
            raise RuntimeError("Invalid beat %d" % i)
        if i > 1:
            prev = data["beats"][str(i-1)]["positions_rad"]
            duration = float(data["durations_s"][i-1])
            for n in ALL_JOINTS:
                # Quintic smoothstep peak velocity factor = 1.875.
                ratio = 1.875 * abs(positions[n] - prev[n]) / duration / MAX_VEL_RAD_S[n]
                max_speed_ratio = max(max_speed_ratio, ratio)
    result = {"mode": "OFFLINE_KEYFRAME_CHECK", "complete": True,
              "total_duration_s": sum(data["durations_s"]),
              "max_velocity_limit_ratio": max_speed_ratio,
              "physical_limits_checked_at_capture": True,
              "intermediate_collision_checked": False,
              "playback_authorized": False}
    write_report("g2_v3_5_beats_check", result)
    print(json.dumps(result, ensure_ascii=False, indent=2))
    if max_speed_ratio > 1.0: raise RuntimeError("Transition exceeds configured velocity limit")
    print("OFFLINE PASS (not collision clearance; playback remains locked)")


def main(argv=None):
    try:
        args = list(argv) if argv is not None else sys.argv[1:]
        print("G2 V3.5 | 22-joint beat teaching | fixed chassis | no music | GDK 4.1.5")
        print("0 = list taught beats (offline)")
        print("1 = capture/overwrite one beat (read only)")
        print("2 = validate complete sequence (offline)")
        print("8 = playback (LOCKED pending transition/collision review)")
        print("Q = exit")
        choice = args[0] if args else (input("Select [0]: ").strip() or "0")
        if choice.lower() == "q": return 0
        if choice == "0": inspect_beats()
        elif choice == "1":
            index = int(args[1]) if len(args) > 1 else int(input("Beat number 1-10: ").strip())
            ensure_gdk_runtime(["2"])
            capture_beat(index)
        elif choice == "2": validate_beats()
        elif choice == "8": raise RuntimeError("Playback locked: taught transitions and collision clearance not verified")
        else: raise ValueError("Invalid menu choice")
        return 0
    except KeyboardInterrupt: return 130
    except Exception as exc:
        print("ERROR: %s: %s" % (type(exc).__name__, exc), file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
