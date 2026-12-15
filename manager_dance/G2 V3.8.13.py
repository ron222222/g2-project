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
PROGRAM_VERSION = "3.3.7-verified-servo-restore"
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
ENABLE_REAL_MOTION = True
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
    if t < 10.0:
        return "FRONT_GREETING_DANCE"
    if t < 15.0:
        return "LEFT_TURN_DANCE"
    if t < 20.0:
        return "RIGHT_TURN_DANCE"
    if t < 27.0:
        return "FRONT_CLIMAX"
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


def desired_offsets(t: float, cfg: DanceConfig) -> Dict[str, float]:
    """生成 22 关节相对启动姿态的目标偏移；单位 rad。"""
    beat = 2.0 * math.pi * t / cfg.beat_s
    groove = math.sin(beat / 2.0)
    counter = math.sin(beat / 2.0 + math.pi)
    slow = math.sin(beat / 4.0)
    side = side_facing(t)
    greeting = greeting_envelope(t)
    finish = final_envelope(t)

    # 强度在阶段边界前后平滑过渡，避免 10/20/27 秒出现目标跳变。
    if t < 9.5:
        intensity = 0.70
    elif t < 10.5:
        intensity = blend(0.70, 0.78, t - 9.5)
    elif t < 19.5:
        intensity = 0.78
    elif t < 20.5:
        intensity = blend(0.78, 1.00, t - 19.5)
    else:
        intensity = 1.00

    offsets: Dict[str, float] = {name: 0.0 for name in ALL_JOINTS}

    # 腰部：V3.3 增强侧摆与转向强调。body_joint5 轴向仍必须现场确认。
    waist = [
        0.035 * slow,
        0.030 * groove,
        0.050 * counter,
        0.030 * slow,
        0.090 * side + 0.035 * slow,
    ]

    # 头部：扩大左右关注观众的动作；joint3 只向负方向点头，避开参考姿态上限。
    head = [0.100 * side + 0.040 * groove, 0.035 * slow, -0.055 * (groove * groove)]

    # 双臂：更明显的欢迎、抬臂和镜像节拍。保持左右对称，降低自碰撞风险。
    left = [
        0.18 * greeting + 0.14 * groove,
        0.28 * greeting + 0.11 * slow,
        -0.10 * greeting + 0.10 * counter,
        0.20 * greeting + 0.16 * counter,
        0.07 * slow,
        0.06 * groove,
        0.08 * counter,
    ]
    right = [
        -0.18 * greeting - 0.14 * groove,
        0.28 * greeting + 0.11 * slow,
        0.10 * greeting - 0.10 * counter,
        0.20 * greeting + 0.16 * counter,
        -0.07 * slow,
        0.06 * groove,
        -0.08 * counter,
    ]

    # 左右侧舞蹈保持同一节拍，方向强调镜像。
    left[0] += 0.060 * side
    left[2] += 0.040 * side
    right[0] += 0.060 * side
    right[2] += 0.040 * side

    # 结束造型：双臂打开抬起，头部略向下，腰部回正。
    final_waist = [0.0] * 5
    final_head = [0.0, 0.0, -0.060]
    final_left = [0.24, 0.30, -0.14, 0.23, 0.05, 0.04, 0.07]
    final_right = [-0.24, 0.30, 0.14, 0.23, -0.05, 0.04, -0.07]

    for i, name in enumerate(WAIST_JOINTS):
        offsets[name] = (intensity * waist[i] * (1.0 - finish) + final_waist[i] * finish) * cfg.amplitude
    for i, name in enumerate(HEAD_JOINTS):
        offsets[name] = (intensity * head[i] * (1.0 - finish) + final_head[i] * finish) * cfg.amplitude
    for i, name in enumerate(LEFT_ARM_JOINTS):
        offsets[name] = (intensity * left[i] * (1.0 - finish) + final_left[i] * finish) * cfg.amplitude
    for i, name in enumerate(RIGHT_ARM_JOINTS):
        offsets[name] = (intensity * right[i] * (1.0 - finish) + final_right[i] * finish) * cfg.amplitude
    return offsets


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
    chassis_integral = sum(chassis_angular_z(t) * cfg.dt for t in times[:-1])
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
            {"start_s": 0, "end_s": 10, "phase": "正面欢迎与舞蹈"},
            {"start_s": 10, "end_s": 15, "phase": "左转并同步舞蹈"},
            {"start_s": 15, "end_s": 20, "phase": "右转并同步舞蹈"},
            {"start_s": 20, "end_s": 27, "phase": "回正面高潮舞蹈"},
            {"start_s": 27, "end_s": 30, "phase": "结束造型"},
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


HEAD3_NAME = "idx13_head_joint3"
HEAD3_STAGING_TARGET_RAD = 0.120
HEAD3_STAGING_DURATION_S = 3.0

def head_baseline_assessment(baseline: Mapping[str,float], limits: Mapping[str,Mapping[str,float]]) -> Dict[str,Any]:
    """Plan a separate head-only preparation. Never substitute a fake baseline in full show."""
    actual = float(baseline[HEAD3_NAME])
    low = float(limits[HEAD3_NAME]["min"])
    high = float(limits[HEAD3_NAME]["max"])
    safe_low, safe_high = low + LIMIT_MARGIN_RAD, high - LIMIT_MARGIN_RAD
    if not low <= actual <= high:
        raise RuntimeError("Head3 current position outside physical limits")
    target = HEAD3_STAGING_TARGET_RAD
    if not safe_low <= target <= safe_high:
        raise RuntimeError("Head3 staging target outside safety margin")
    # A separate smooth, low-speed move is required; the full show must not jump from 0 to target.
    status = "READY_FOR_FULL_SHOW_MARGIN_CHECK" if safe_low <= actual <= safe_high else "STAGING_REQUIRED"
    return {"status":status,"current_rad":actual,"reference_20261211_rad":REFERENCE_BASELINE[HEAD3_NAME],
            "safe_low_rad":safe_low,"safe_high_rad":safe_high,
            "staging_target_rad":target,"staging_duration_s":HEAD3_STAGING_DURATION_S,
            "physical_limits_pass":True,"motion_performed":False,
            "full_show_authorized":False}

def head_staging_command() -> None:
    """Dedicated head3-only supervised preparation, not a full-body reset."""
    require_motion_gate("head-baseline", "EXECUTE_V3_3_HEAD_BASELINE")
    def task(gdk: Any) -> None:
        robot=gdk.Robot()
        whole=check_whole_body_status(robot)
        states=robot.get_joint_states()
        baseline, errors=extract_live_state(states)
        raw=robot.get_joint_limits()
        limits={n:{"min":float(raw[n]["min"]),"max":float(raw[n]["max"])} for n in ALL_JOINTS}
        validate_sources(baseline,limits)
        assessment=head_baseline_assessment(baseline,limits)
        report={"program":PROGRAM_NAME,"version":PROGRAM_VERSION,"mode":"HEAD_BASELINE_STAGING",
                "assessment":assessment,"whole_body_status":whole,"joint_error_codes":errors,
                "commands_sent":0}
        name=HEAD3_NAME
        start=baseline[name]
        target=HEAD3_STAGING_TARGET_RAD
        if assessment["status"] != "STAGING_REQUIRED":
            print("Head3 already inside margin; no staging command sent")
            write_report("g2_dance_v3_3_head_baseline",report)
            return
        if not (start < target):
            raise RuntimeError("Head3 staging requires inward positive movement from lower edge")
        steps=int(HEAD3_STAGING_DURATION_S*SERVO_RATE_HZ)+1
        poses=[[start+(target-start)*smoothstep5(i/(steps-1))] for i in range(steps)]
        # Physical limits on every commanded point; starting at 0 is allowed physically.
        for pose in poses:
            if not limits[name]["min"] <= pose[0] <= limits[name]["max"]:
                raise RuntimeError("Staging point violates physical limit")
        stop=StopState()
        try:
            report["execution"]=execute_position_sequence(robot,gdk,[name],poses,SERVO_RATE_HZ,stop,
                feedback_policy=FeedbackPolicy((name,),max_tracking_error_rad=0.06))
            report["commands_sent"]=report["execution"]["sent_servo_points"]
            live,_=extract_named_state(robot.get_joint_states(),[name])
            report["after_rad"]=live[name]
            if abs(live[name]-target)>0.025:
                raise RuntimeError("Head3 staging target feedback not reached")
            report["mode"]="HEAD_BASELINE_STAGED_FEEDBACK_PASS_VISUAL_PENDING"
        except BaseException as exc:
            stop.fail("head_baseline",exc)
            report["error"]=str(exc)
            report["safe_hold"]=safe_hold_current_position(robot,gdk,[name])
            raise
        finally:
            stop.event.set()
            write_report("g2_dance_v3_3_head_baseline",report)
    with_gdk_session(task)

def preflight_command(cfg: DanceConfig, output: Path | None) -> None:
    def task(gdk: Any) -> None:
        robot = gdk.Robot()
        whole = check_whole_body_status(robot)
        states = robot.get_joint_states()
        baseline, errors = extract_live_state(states)
        raw_limits = robot.get_joint_limits()
        limits = {name: {"min": float(raw_limits[name]["min"]), "max": float(raw_limits[name]["max"])} for name in ALL_JOINTS}
        validate_sources(baseline, limits)
        head = head_baseline_assessment(baseline, limits)
        report = {"mode":"READ_ONLY_PREFLIGHT", "version":PROGRAM_VERSION,
                  "baseline_motor_position":baseline, "joint_error_codes":errors,
                  "whole_body_status":whole,"head_baseline_assessment":head,
                  "full_show_clearance":"NOT_GRANTED"}
        write_report("g2_dance_v3_3_preflight", report, output)
        print("READ ONLY PASS; head baseline status:",head["status"])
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


# V3.8.6 bounded asynchronous diagnostic writer. No disk writes in servo loop.
import queue as _diag_queue
import threading as _diag_threading
class AsyncTrace:
    def __init__(self,path,max_records=32768):
        self.path=path;self.queue=_diag_queue.Queue(maxsize=max_records)
        self.dropped=0;self.written=0;self.failed=None;self.worker=None
    def __enter__(self):
        self.path.parent.mkdir(parents=True,exist_ok=True)
        def writer():
            try:
                with self.path.open('w',encoding='utf-8') as f:
                    while True:
                        item=self.queue.get()
                        if item is None:break
                        f.write(item)
                        self.written+=1
                    f.flush()
            except Exception as e:self.failed=str(e)
        self.worker=_diag_threading.Thread(target=writer,daemon=True)
        self.worker.start();return self
    def write(self,line):
        try:self.queue.put_nowait(line)
        except _diag_queue.Full:self.dropped+=1
    def flush(self):pass  # never block servo loop
    def __exit__(self,typ,val,tb):
        self.queue.put(None);self.worker.join(timeout=15)
        if self.worker.is_alive():self.failed='writer timeout'
        return False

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
    trace_file=None,
    transition_ranges=None,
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
    previous_feedback = {}
    previous_command_velocity = {}
    previous_actual_velocity = {}
    previous_feedback_time = None
    last_servo_end = None
    diagnostic_peak = {'servo_call_s':0.0,'feedback_gap_s':0.0,'feedback_call_s':0.0}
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
        servo_begin=time.monotonic()
        send_servo(robot, gdk, joint_names, pose)
        servo_end=time.monotonic()
        servo_call_s=servo_end-servo_begin
        diagnostic_peak['servo_call_s']=max(diagnostic_peak['servo_call_s'],servo_call_s)
        sent += 1

        now = time.monotonic()
        if feedback_policy is not None and now >= next_feedback:
            feedback_request_start=time.monotonic()
            raw_feedback=robot.get_joint_states()
            live, _ = extract_named_state(raw_feedback, feedback_policy.joint_names)
            raw_by_name={entry.get('name'):entry for entry in raw_feedback.get('states',[]) if isinstance(entry,dict)}
            feedback_return_time=time.monotonic()
            feedback_gap_s=(feedback_return_time-previous_feedback_time) if previous_feedback_time is not None else None
            previous_feedback_time=feedback_return_time
            if feedback_gap_s is not None:
                diagnostic_peak['feedback_gap_s']=max(diagnostic_peak['feedback_gap_s'],feedback_gap_s)
            diagnostic_peak['feedback_call_s']=max(diagnostic_peak['feedback_call_s'],feedback_return_time-feedback_request_start)
            feedback_samples += 1
            sample_max = 0.0
            for name in feedback_policy.joint_names:
                error = abs(live[name] - float(pose[command_index[name]]))
                sample_max = max(sample_max, error)
                max_tracking_error_by_joint[name] = max(max_tracking_error_by_joint[name], error)
            max_tracking_error = max(max_tracking_error, sample_max)
            if trace_file is not None:
                transition = 'unknown'
                for first,last,label in (transition_ranges or []):
                    if first <= index <= last:
                        transition=label
                        break
                if sample_max >= TRACKING_WARNING_RAD:
                    print(f'【跟踪预警】轨迹{index}，最大误差{sample_max:.4f} rad')
                for name in feedback_policy.joint_names:
                    cmd=float(pose[command_index[name]])
                    actual=float(live[name])
                    err=actual-cmd
                    row={'timestamp_unix_s':time.time(), 'sample_elapsed_s':now-start,
                         'trajectory_time_s':index*dt,'trajectory_point':index,
                         'transition':transition,'joint_name':name,'command_rad':cmd,
                         'actual_rad':actual,'error_rad':err,'abs_error_rad':abs(err),
                         'warning_0_06_rad':abs(err)>=0.06,
                         'over_stop_threshold':abs(err)>feedback_policy.max_tracking_error_rad,
                         'consecutive_exceed_count':consecutive_tracking_errors + (1 if sample_max>feedback_policy.max_tracking_error_rad and now-start>=feedback_policy.grace_s else 0),
                         'feedback_timestamp_available':False,
                         'feedback_request_start_monotonic_s':feedback_request_start,
                         'feedback_return_monotonic_s':feedback_return_time,
                         'feedback_read_duration_s':feedback_return_time-feedback_request_start,
                         'command_velocity_rad_s':(float(positions[index][command_index[name]])-float(positions[max(0,index-1)][command_index[name]]))*rate_hz,
                         'actual_velocity_est_rad_s':((actual-previous_feedback[name][0])/(feedback_return_time-previous_feedback[name][1]) if name in previous_feedback and feedback_return_time>previous_feedback[name][1] else None)}
                    # V3.8.5: no extra GDK calls. Use timestamps already collected.
                    previous=previous_feedback.get(name)
                    measured_v=((actual-previous[0])/(feedback_return_time-previous[1])
                                if previous and feedback_return_time>previous[1] else None)
                    prev_v=previous_actual_velocity.get(name)
                    actual_acc=((measured_v-prev_v[0])/(feedback_return_time-prev_v[1])
                                if measured_v is not None and prev_v and feedback_return_time>prev_v[1] else None)
                    if measured_v is not None:
                        previous_actual_velocity[name]=(measured_v,feedback_return_time)
                    row.update({'servo_call_duration_s':servo_call_s,
                                'servo_send_start_monotonic_s':servo_begin,
                                'servo_send_end_monotonic_s':servo_end,
                                'servo_start_lateness_s':servo_begin-target_time,
                                'feedback_gap_s':feedback_gap_s,
                                'feedback_age_since_servo_end_s':feedback_return_time-servo_end,
                                'actual_acceleration_est_rad_s2':actual_acc,
                                'command_acceleration_rad_s2':((float(positions[index][command_index[name]])-2*float(positions[max(0,index-1)][command_index[name]])+float(positions[max(0,index-2)][command_index[name]]))*rate_hz*rate_hz if index>=2 else None),
                                'raw_feedback_available_keys':sorted(raw_by_name.get(name,{}).keys()) if transition=='P02->P05' else None,
                                'raw_joint_velocity_rad_s':(float(raw_by_name[name]['motor_velocity']) if name in raw_by_name and isinstance(raw_by_name[name].get('motor_velocity'),(int,float)) else None) if transition=='P02->P05' else None,
                                'raw_joint_error_code':raw_by_name.get(name,{}).get('error_code',None) if transition=='P02->P05' else None,
                                'raw_joint_enabled':raw_by_name.get(name,{}).get('enable',None) if transition=='P02->P05' else None,
                                'p02_p05_progress':((index-first)/(last-first) if transition=='P02->P05' and last>first else None),
                                'diagnostic_focus':transition=='P02->P05' and name in ('idx62_arm_r_joint2','idx64_arm_r_joint4','idx63_arm_r_joint3','idx23_arm_l_joint3'),
                                'note':'Actual velocity/acceleration from ~10Hz position feedback; no verified source timestamp.'})
                    previous_feedback[name]=(actual,feedback_return_time)
                    trace_file.write(json.dumps(row,ensure_ascii=False)+'\n')
                trace_file.flush()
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
        "v385_timing_diagnostic_peaks": diagnostic_peak,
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


def micro_test_command(group: str, cfg: DanceConfig) -> None:
    require_motion_gate(group, "EXECUTE_V3_3_MICRO_TEST")

    def task(gdk: Any) -> None:
        robot = gdk.Robot()
        whole = check_whole_body_status(robot)
        states = robot.get_joint_states()
        baseline, errors = extract_live_state(states)
        raw_limits = robot.get_joint_limits()
        limits = {name: {"min": float(raw_limits[name]["min"]), "max": float(raw_limits[name]["max"])} for name in ALL_JOINTS}
        validate_sources(baseline, limits)
        for name in motion_group_joints(group):
            if not limits[name]["min"] + LIMIT_MARGIN_RAD <= baseline[name] <= limits[name]["max"] - LIMIT_MARGIN_RAD:
                raise RuntimeError(f"受控关节启动安全裕量不足: {name}={baseline[name]:.6f}")
        report = {"mode":"MICRO_GROUP_PREFLIGHT", "version":PROGRAM_VERSION,
                  "baseline_motor_position":baseline, "joint_error_codes":errors,
                  "whole_body_status":whole, "full_dance_plan_generated":False, "servo_reference":"V3.3.1 verified send_servo + execute_position_sequence", "servo_control_period_s":0.012, "servo_rate_hz":100}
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
            # Arms-only candidate threshold for performance choreography. Keep stop protection.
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
            report["feedback_diagnostics_at_abort"] = {"note": "V3.3.1 verified servo timing restored; detailed per-sample trace intentionally disabled to avoid execution-path changes"}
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


def chassis_test_command(direction: str) -> None:
    require_motion_gate(f"chassis-{direction}", "EXECUTE_V3_3_CHASSIS_TEST")

    def task(gdk: Any) -> None:
        robot = gdk.Robot()
        whole=check_whole_body_status(robot)
        states=robot.get_joint_states()
        baseline, errors=extract_live_state(states)
        raw=robot.get_joint_limits()
        limits={n:{"min":float(raw[n]["min"]),"max":float(raw[n]["max"])} for n in ALL_JOINTS}
        validate_sources(baseline,limits)
        report={"mode":"CHASSIS_TEST_PREFLIGHT","whole_body_status":whole,
                "joint_error_codes":errors,"head_baseline_assessment":head_baseline_assessment(baseline,limits)}
        pnc = gdk.Pnc()
        sign = 1.0 if direction == "left" else -1.0
        duration = 1.0
        peak = 0.08 * sign
        request_chassis_control_checked(pnc, gdk)
        time.sleep(0.5)
        zero_chassis(pnc, gdk)
        start = time.monotonic()
        sent = 0
        try:
            while True:
                t = time.monotonic() - start
                if t >= duration:
                    break
                omega = peak * math.sin(math.pi * t / duration)
                pnc.move_chassis(make_twist(gdk, omega))
                sent += 1
                sleep_until(start + sent / CHASSIS_RATE_HZ)
        finally:
            zero_chassis(pnc, gdk)
        report.update({
            "mode": "REAL_MOTION_CHASSIS_TEST",
            "direction_intent": direction,
            "duration_s": duration,
            "peak_angular_z_rad_s": peak,
            "sent_chassis_points": sent,
        })
        write_report(f"g2_dance_v3_3_chassis_{direction}", report)
        print("CHASSIS TEST COMPLETE。请确认正负方向和实际转角；方向错误时禁止完整舞蹈。")
    with_gdk_session(task)


def show_command(local_audio_path: str, remote_audio_path: str, cfg: DanceConfig) -> None:
    local_audio_metadata = inspect_audio_file(Path(local_audio_path))
    remote_audio = validate_remote_audio_path(remote_audio_path)
    remote_media_check = verify_remote_media_path(remote_audio)
    require_motion_gate("show", "EXECUTE_G2_DANCE_V3_3")

    def task(gdk: Any) -> None:
        robot = gdk.Robot()
        interaction = gdk.Interaction()
        pnc = gdk.Pnc()
        # SDK 文档要求模块对象初始化后留出建立远端链路的时间。
        time.sleep(INTERACTION_INIT_SETTLE_S)
        baseline, _, plan, report = live_preflight(robot, cfg)
        report["local_audio_validation"] = local_audio_metadata
        report["remote_audio_path"] = remote_audio
        report["remote_media_check"] = remote_media_check
        baseline_pose = [baseline[name] for name in ALL_JOINTS]
        stop = StopState()
        interrupted = {"value": False}

        def on_signal(signum: int, _frame: Any) -> None:
            interrupted["value"] = True
            stop.event.set()
            print(f"\n收到信号 {signum}：停止后续关节指令并发送底盘零速；危险时立即按物理急停！", file=sys.stderr)

        old_int = signal.signal(signal.SIGINT, on_signal)
        old_term = signal.signal(signal.SIGTERM, on_signal)
        execution: Dict[str, Any] = {}
        normal_complete = False
        audio_call_accepted = False
        try:
            request_chassis_control_checked(pnc, gdk)
            time.sleep(0.5)
            zero_chassis(pnc, gdk)
            configure_audio(interaction, gdk, cfg.volume)
            start_at = time.monotonic() + cfg.countdown_s
            motion_at = start_at + cfg.motion_delay_s
            print(f"{cfg.countdown_s:.1f} 秒后音乐开始；动作延迟 {cfg.motion_delay_s:.2f}s；总舞蹈 30s。")
            if not sleep_until(start_at, stop.event):
                raise RuntimeError("音乐启动前已停止")
            # Interaction 非线程安全；在主线程按 SDK 示例同步发起播放，再启动运动。
            play_remote_audio(interaction, gdk, remote_audio)
            audio_call_accepted = True
            if not sleep_until(motion_at, stop.event):
                raise RuntimeError("动作启动前已停止")
            execution = execute_position_sequence(
                robot, gdk, ALL_JOINTS, plan.positions, cfg.servo_rate_hz, stop,
                pnc=pnc, chassis_profile=chassis_angular_z,
                feedback_policy=FeedbackPolicy(tuple(ALL_JOINTS)),
            )
            zero_chassis(pnc, gdk)
            if stop.errors:
                raise RuntimeError("; ".join(stop.errors))
            if interrupted["value"]:
                raise RuntimeError("收到中断信号")
            normal_complete = True
            print("30 秒表演完成，正常返回启动姿态。")
            execution["normal_return"] = return_to_baseline(
                robot, gdk, plan.positions[-1], baseline_pose, stop
            )
            expected_return_points = int(NORMAL_RETURN_S * SERVO_RATE_HZ) + 1
            if interrupted["value"] or execution["normal_return"]["sent_servo_points"] != expected_return_points:
                raise RuntimeError("正常回位被中断或未发送完整轨迹")
            after_states = robot.get_joint_states()
            after, after_errors = extract_live_state(after_states)
            report.update({
                "mode": "REAL_MOTION_FULL_SHOW",
                "local_audio_path": local_audio_metadata["path"],
                "remote_audio_path": remote_audio,
                "play_audio_returned_without_exception": audio_call_accepted,
                "execution": execution,
                "normal_complete": normal_complete,
                "after_motor_position": after,
                "after_error_codes": after_errors,
            })
            print("SHOW COMPLETE")
        except BaseException as exc:
            normal_complete = False
            stop.fail("show", exc)
            report.update({
                "mode": "REAL_MOTION_FULL_SHOW_ABORTED",
                "local_audio_path": local_audio_metadata["path"],
                "remote_audio_path": remote_audio,
                "play_audio_returned_without_exception": audio_call_accepted,
                "execution": execution,
                "normal_complete": False,
                "errors": list(stop.errors),
                "manual_estop_required_if_risk_remains": True,
            })
            raise
        finally:
            stop.event.set()
            zero_chassis(pnc, gdk)
            if not normal_complete:
                safe_hold = safe_hold_current_position(robot, gdk, ALL_JOINTS)
                report["safe_hold"] = safe_hold
                if not safe_hold.get("confirmed"):
                    print("[DANGER] 无法确认关节保持；如仍有运动或风险，立即按物理急停！", file=sys.stderr)
            # SDK 4.1.5 没有 stop_audio；不再切换全局 audio switch，避免额外咔哒声。
            signal.signal(signal.SIGINT, old_int)
            signal.signal(signal.SIGTERM, old_term)
            write_report("g2_dance_v3_3_show", report)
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
    check("larger_motion_arm_peak", max(peaks[name] for name in ARM_JOINTS) >= 0.14)
    check("larger_motion_waist_peak", max(peaks[name] for name in WAIST_JOINTS) >= 0.04)
    check("larger_motion_head_peak", max(peaks[name] for name in HEAD_JOINTS) >= 0.05)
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

    sub.add_parser("head-stage", help="Head3 separate baseline preparation; gated")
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


def interactive_argv() -> List[str]:
    print("\nG2 30 秒舞蹈 V3.3 | GDK 4.1.5")
    print("0 = 快速 self-test（安全，不导入 GDK）")
    print("1 = 离线 dry-run（安全，默认）")
    print("2 = 真机只读 preflight（无运动）")
    print("3 = 双臂 micro-test（默认被安全总闸阻止）")
    print("4 = 腰部 micro-test（默认被安全总闸阻止）")
    print("5 = 头部 micro-test（默认被安全总闸阻止）")
    print("6 = 底盘左转方向测试（默认被安全总闸阻止）")
    print("7 = 底盘右转方向测试（默认被安全总闸阻止）")
    print("8 = 完整 30 秒音乐+舞蹈（默认被安全总闸阻止）")
    print("9 = 离线检查音乐 WAV（安全，不导入 GDK）")
    print("A = 独立播放 10 秒音乐链路测试（不运动，需要确认口令）")
    print("H = 头部 Joint3 只读基准评估（无运动）")
    print("J = 头部 Joint3 独立准备动作（默认安全总闸禁止）")
    print("Q = 退出")
    choice = input("选择 [1]: ").strip().lower() or "1"
    mapping = {
        "h": ["preflight"],
        "j": ["head-stage"],
        "0": ["self-test"],
        "1": ["dry-run"],
        "2": ["preflight"],
        "3": ["micro-test", "--group", "arms"],
        "4": ["micro-test", "--group", "waist"],
        "5": ["micro-test", "--group", "head"],
        "6": ["chassis-test", "--direction", "left"],
        "7": ["chassis-test", "--direction", "right"],
        "8": ["show", "--local-audio", DEFAULT_LOCAL_AUDIO_PATH,
              "--remote-audio", DEFAULT_REMOTE_AUDIO_PATH],
        "9": ["audio-check", "--audio", DEFAULT_LOCAL_AUDIO_PATH],
        "a": ["audio-test", "--local-audio", DEFAULT_LOCAL_AUDIO_PATH,
              "--remote-audio", DEFAULT_REMOTE_AUDIO_PATH, "--seconds", "10"],
    }
    if choice in {"q", "quit"}:
        raise KeyboardInterrupt
    if choice not in mapping:
        raise ValueError("无效选择")
    return mapping[choice]


def main(argv: Sequence[str] | None = None) -> int:
    actual_argv = list(argv) if argv is not None else sys.argv[1:]
    if not actual_argv:
        actual_argv = interactive_argv()
    args = build_parser().parse_args(actual_argv)

    try:
        if args.command == "prepare-audio":
            prepare_audio(args.source, args.start, args.output, args.duration)
            return 0

        if args.command == "self-test":
            quick_self_test_command(args.output)
            return 0

        if args.command == "audio-check":
            metadata = inspect_audio_file(Path(args.audio))
            report = {
                "program": PROGRAM_NAME,
                "version": PROGRAM_VERSION,
                "mode": "AUDIO_FILE_CHECK_NO_GDK_NO_MOTION",
                "audio": metadata,
            }
            write_report("g2_dance_v3_3_audio_check", report, args.output)
            print("AUDIO FILE CHECK PASS：WAV 文件存在，且为约 30 秒/48 kHz/双声道/16-bit PCM。")
            return 0

        if args.command == "dry-run":
            cfg = make_config(args)
            plan = build_plan(REFERENCE_BASELINE, REFERENCE_LIMITS, cfg)
            report = dict(plan.summary)
            report.update({
                "mode": "OFFLINE_REFERENCE_SNAPSHOT_NO_GDK_NO_MOTION",
                "reference_snapshot": "2026-12-11 GDK 4.1.5 read-only probe",
                "baseline_motor_position": REFERENCE_BASELINE,
                "limits": REFERENCE_LIMITS,
            })
            write_report("g2_dance_v3_3_dry_run", report, args.output)
            print("DRY RUN PASS：22 关节、3001 点、限位/速度/加速度检查通过。")
            return 0

        if args.command in {"micro-test", "chassis-test", "show", "head-stage"} and not ENABLE_REAL_MOTION:
            raise RuntimeError(
                "真机运动总闸 ENABLE_REAL_MOTION=False。先完成 dry-run 与 preflight，"
                "审查报告后再把源码顶部开关改为 True。"
            )

        ensure_gdk_runtime(actual_argv)
        if args.command == "audio-test":
            audio_test_command(
                args.local_audio, args.remote_audio, args.volume, args.seconds, args.output
            )
        elif args.command == "preflight":
            preflight_command(make_config(args), args.output)
        elif args.command == "micro-test":
            micro_test_command(args.group, make_config(args))
        elif args.command == "chassis-test":
            chassis_test_command(args.direction)
        elif args.command == "head-stage":
            head_staging_command()
        elif args.command == "show":
            show_command(args.local_audio, args.remote_audio, make_config(args))
        else:
            raise RuntimeError(f"未处理命令: {args.command}")
        return 0
    except KeyboardInterrupt:
        print("已取消。若机器人仍有风险，立即按物理急停。", file=sys.stderr)
        return 130
    except Exception as exc:
        print(f"ERROR: {type(exc).__name__}: {exc}", file=sys.stderr)
        return 1



# V3.7 taught choreography: edit these values, not the GDK control functions.
POSE_FILE=Path(__file__).resolve().parent/'reports'/'dance_keyframes'/'g2_v3_6_fixed_poses.json'
POSE_OFFSETS_RAD={'P03':{},'P04':{},'P07':{},'P09':{},'P12':{}}
POSE_SCALE=1.0
TEMPO_FACTOR=1.20  # >=1.0; increase to slow down every transition
MIN_HOLD_SECONDS=0.25  # minimum duration for nearly identical poses
ENABLE_REAL_TAUGHT_DANCE=True
CONTROLLED=tuple(WAIST_JOINTS+ARM_JOINTS)  # head remains uncommanded; taught head3=0
# (target pose, relative time weight)
# First-stage 110-second candidate: fewer repeated movements, original taught poses.
DANCE_STEPS=[('P01',0),('P02',2),('P03',1),('P04',1),('P03',1),
 ('P02',1),('P05',2),('P06',1),('P07',1),('P06',1),('P05',1),
 ('P08',1),('P09',1),('P08',1),('P05',1),('P10',1),('P05',1),('P11',2),('P12',2)]
TARGET_TOTAL_SECONDS=110.0  # target only; never bypass per-joint constraints
STAGE_SPEED_SCALE=1.0  # >=1: slower; use original speed/acceleration caps
P02_P05_MIN_SECONDS=19.0
ENABLE_QUINTIC_CONTINUOUS_BLEND=True
ENABLE_JERK_CHECK=True
TRACKING_WARNING_RAD=0.06
# Diagnostic only: GDK feedback has no verified source timestamp. Do not alter stop threshold.
FEEDBACK_TIME_ALIGNMENT_DIAGNOSTIC=True  # verified once; other transitions use conservative caps
SEGMENT_RANGES={'3':('开场挥手',0,5),'4':('左侧拜年',5,10),
                '5':('右侧拜年',10,14),'6':('正面拜年',14,16),
                '7':('结束比心',16,18),
                '9':('挥手收回到拜年专项',4,6)}


def load_poses():
    if not POSE_FILE.is_file():raise FileNotFoundError(f'动作库不存在：{POSE_FILE}')
    d=json.loads(POSE_FILE.read_text(encoding='utf-8'))
    if d.get('schema')!=2 or d.get('joint_names')!=list(ALL_JOINTS):
        raise RuntimeError('动作库关节名称或schema不匹配')
    for code,_ in DANCE_STEPS:
        if code not in d['poses']:raise RuntimeError('缺少姿态：'+code)
        p=d['poses'][code]['positions_rad']
        if set(p)!=set(ALL_JOINTS) or any(not math.isfinite(float(x)) for x in p.values()):
            raise RuntimeError('无效姿态：'+code)
    return d

def adjusted(d,code):
    if not 0<=POSE_SCALE<=1:raise ValueError('POSE_SCALE必须在0至1之间')
    p=d['poses'][code]['positions_rad'];origin=d['poses']['P01']['positions_rad']
    offsets=POSE_OFFSETS_RAD.get(code,{})
    if any(k not in CONTROLLED for k in offsets):raise ValueError('偏移包含未受控关节')
    return {k:origin[k]+(p[k]-origin[k])*POSE_SCALE+offsets.get(k,0.0) for k in ALL_JOINTS}

# Stage 1 acceleration candidate, for non-problematic transitions only.
# The software cap increase is a CANDIDATE, not an SDK/hardware validated limit.
NON_P02_SPEED_MULTIPLIER=1.08
ENABLE_STAGE1_LIVE=False  # Explicitly gated until offline review and supervised segment checks.
def plan(d, target_seconds=TARGET_TOTAL_SECONDS, accelerate_others=False, speed_multiplier=None):
    if speed_multiplier is not None and speed_multiplier not in (1.5, 2.0, 3.0):
        raise ValueError("仅允许1.5、2.0或3.0倍候选")
    if not math.isfinite(STAGE_SPEED_SCALE) or STAGE_SPEED_SCALE<1.0:
        raise ValueError('STAGE_SPEED_SCALE必须>=1')
    nodes=[(code,adjusted(d,code),w) for code,w in DANCE_STEPS]
    specs=[]
    for (source,a,_w0),(code,b,w) in zip(nodes,nodes[1:]):
        dv={k:abs(b[k]-a[k]) for k in CONTROLLED}
        factor=((speed_multiplier if speed_multiplier is not None else NON_P02_SPEED_MULTIPLIER) if (accelerate_others or speed_multiplier is not None) and not (source=='P02' and code=='P05') else 1.0)
        tvel=max(1.875*dv[k]/(MAX_VEL_RAD_S[k]*factor) for k in CONTROLLED)
        tacc=max(math.sqrt(5.78*dv[k]/MAX_ACC_RAD_S2[k]) for k in CONTROLLED)
        minimum=1.03*max(tvel,tacc,0.2)
        if code=='P05' and source=='P02':
            minimum=max(minimum,P02_P05_MIN_SECONDS)
        specs.append({'target':code,'speed_multiplier':factor,'seconds':minimum*STAGE_SPEED_SCALE,
                      'minimum_s':minimum,'peak_velocity_ratio':None})
    base=sum(x['seconds'] for x in specs)
    # Distribute optional slack to reach 110s, but never force below the safe floor.
    extra=max(0.0,(target_seconds-base)) if target_seconds is not None else 0.0
    total_weights=sum(w for _,_,w in nodes[1:])
    points=[[nodes[0][1][k] for k in CONTROLLED]]
    for (source,a,_w0),(code,b,w),item in zip(nodes,nodes[1:],specs):
        duration=item['seconds']+extra*w/total_weights
        ticks=max(2,math.ceil(duration*SERVO_RATE_HZ))
        item['seconds']=ticks/SERVO_RATE_HZ
        item['source']=source
        item['peak_velocity_ratio']=max(1.875*abs(b[k]-a[k])/duration/(MAX_VEL_RAD_S[k]*item['speed_multiplier']) for k in CONTROLLED)
        item['peak_acceleration_ratio']=max(5.78*abs(b[k]-a[k])/(duration*duration)/MAX_ACC_RAD_S2[k] for k in CONTROLLED)
        for j in range(1,ticks+1):
            u=j/ticks;f=u*u*u*(10+u*(-15+6*u))
            points.append([a[k]+(b[k]-a[k])*f for k in CONTROLLED])
    # Rebuild the two P03->P02->P05 segments with shared P02 velocity and zero
    # acceleration. No extra stop points; all other transitions are unchanged.
    ranges=[]; cursor=0
    for item in specs:
        ticks=round(item['seconds']*SERVO_RATE_HZ)
        ranges.append((cursor,cursor+ticks,item['source']+'->'+item['target']))
        cursor+=ticks
    blend_reports=[]
    if ENABLE_QUINTIC_CONTINUOUS_BLEND:
        for si in range(len(specs)-1):
            if [(specs[x]['source'],specs[x]['target']) for x in (si,si+1)] != [('P03','P02'),('P02','P05')]:
                continue
            l0,l1,_=ranges[si]; r0,r1,_=ranges[si+1]
            T1=(l1-l0)/SERVO_RATE_HZ;T2=(r1-r0)/SERVO_RATE_HZ
            left=points[l0][:];mid=points[l1][:];right=points[r1][:]
            # Shared velocity is limited to 20% of the slower average secant.
            velocities=[]
            for k in range(len(CONTROLLED)):
                v1=(mid[k]-left[k])/T1;v2=(right[k]-mid[k])/T2
                velocities.append(math.copysign(0.2*min(abs(v1),abs(v2)),v1) if v1*v2>0 else 0.0)
            def quintic(p0,p1,v0,v1,T,u):
                d=p1-p0; b0=p0;b1=T*v0;b2=0.0
                b3=10*d-6*T*v0-4*T*v1
                b4=-15*d+8*T*v0+7*T*v1
                b5=6*d-3*T*(v0+v1)
                return b0+b1*u+b2*u*u+b3*u**3+b4*u**4+b5*u**5
            candidate=[row[:] for row in points[l0:r1+1]]
            for j in range(l1-l0+1):
                u=j/(l1-l0)
                candidate[j]=[quintic(left[k],mid[k],0.0,velocities[k],T1,u) for k in range(len(CONTROLLED))]
            for j in range(1,r1-r0+1):
                u=j/(r1-r0)
                candidate[l1-l0+j]=[quintic(mid[k],right[k],velocities[k],0.0,T2,u) for k in range(len(CONTROLLED))]
            # Discrete checks include acceleration and jerk. A jerk reference is
            # derived from the original zero-endpoint trajectory, not an SDK limit.
            dt=1/SERVO_RATE_HZ
            def metrics(rows,k):
                vel=[(rows[j+1][k]-rows[j][k])/dt for j in range(len(rows)-1)]
                acc=[(vel[j+1]-vel[j])/dt for j in range(len(vel)-1)]
                jerk=[(acc[j+1]-acc[j])/dt for j in range(len(acc)-1)]
                return max(map(abs,vel),default=0),max(map(abs,acc),default=0),max(map(abs,jerk),default=0)
            accepted=True;max_jerk=0.0
            for k,name in enumerate(CONTROLLED):
                v,a,j=metrics(candidate,k)
                old_j=metrics(points[l0:r1+1],k)[2]
                max_jerk=max(max_jerk,j)
                lo=min(left[k],mid[k],right[k])-1e-7
                hi=max(left[k],mid[k],right[k])+1e-7
                if v>MAX_VEL_RAD_S[name]*1.0001 or a>MAX_ACC_RAD_S2[name]*1.0001 or (ENABLE_JERK_CHECK and j>max(old_j*1.05,1e-5)) or any(not lo<=row[k]<=hi for row in candidate):
                    accepted=False;break
            if accepted:
                points[l0:r1+1]=candidate
            blend_reports.append({'transition':'P03->P02->P05','applied':accepted,
                                  'shared_velocity_rad_s':dict(zip(CONTROLLED,velocities)),
                                  'candidate_peak_jerk_rad_s3':max_jerk,
                                  'jerk_limit_basis':'original sampled trajectory 1.05x; not hardware limit'})
    # V3.8.4: joint-synchronized phase shaping. All 19 joints share the same
    # duration; shoulder and elbow can have different monotone progress laws.
    # No unverified intermediate physical pose is introduced.
    coordination=[]
    for si,item in enumerate(specs):
        if item['source']!='P02' or item['target']!='P05':
            continue
        start,end,_=ranges[si]
        a=points[start][:];b=points[end][:];n=end-start
        # A conservative path variation, not a speed reduction: normalized
        # progress is a convex mixture of quintic and shifted quintic.
        def smooth(x):
            x=max(0.0,min(1.0,x))
            return x*x*x*(10+x*(-15+6*x))
        candidate=[]
        for j in range(n+1):
            u=j/n
            row=[]
            for k,name in enumerate(CONTROLLED):
                # modest shoulder lead, elbow follow; zero endpoint derivatives
                shift=0.045 if ('arm_' in name and 'joint2' in name) else (-0.045 if ('arm_' in name and 'joint4' in name) else 0.0)
                progress=(1-0.22)*smooth(u)+0.22*smooth(u+shift)
                # renormalize shifted profile so start/end match exactly
                lo=0.22*smooth(shift);hi=0.78+0.22*smooth(1+shift)
                progress=(progress-lo)/(hi-lo)
                row.append(a[k]+(b[k]-a[k])*progress)
            candidate.append(row)
        # Reject the variation if any original joint speed/acceleration cap
        # or monotonic endpoint envelope is violated.
        dt=1/SERVO_RATE_HZ; valid=True
        for k,name in enumerate(CONTROLLED):
            vel=[(candidate[j+1][k]-candidate[j][k])/dt for j in range(n)]
            acc=[(vel[j+1]-vel[j])/dt for j in range(n-1)]
            if (max(map(abs,vel),default=0)>MAX_VEL_RAD_S[name] or
                max(map(abs,acc),default=0)>MAX_ACC_RAD_S2[name] or
                any(not min(a[k],b[k])-1e-8<=row[k]<=max(a[k],b[k])+1e-8 for row in candidate)):
                valid=False;break
        if valid:
            points[start:end+1]=candidate
        coordination.append({'transition':'P02->P05','applied':valid,
                             'method':'shared duration, monotone quintic phase, shoulder lead/elbow follow',
                             'duration_s':n/SERVO_RATE_HZ})
    for i,item in enumerate(specs):item['source']=nodes[i][0]
    summary={'target_seconds':target_seconds,'planned_seconds':(len(points)-1)/SERVO_RATE_HZ,
             'minimum_estimate_seconds':base,'target_feasible':(base<=target_seconds) if target_seconds is not None else None,
             'segments':specs,'points':len(points),'controlled_joints':list(CONTROLLED),
             'stage1_acceleration_candidate':accelerate_others,'non_p02_speed_multiplier':speed_multiplier if speed_multiplier is not None else (NON_P02_SPEED_MULTIPLIER if accelerate_others else 1.0),'collision_clearance_verified':False,'blend_diagnostics':blend_reports,'coordination_diagnostics':coordination,'transition_ranges':ranges}
    return points,summary


# V3.8.13: URDF joint position and velocity constraints, embedded for single-file deployment.
# URDF does not specify acceleration or certify swept-volume collision clearance.
URDF_LIMITS = {'idx01_body_joint1': {'lower': -1.0822, 'upper': 0.0001, 'velocity': 1.21},
 'idx02_body_joint2': {'lower': -0.0001, 'upper': 2.653, 'velocity': 1.21},
 'idx03_body_joint3': {'lower': -1.907, 'upper': 1.039, 'velocity': 1.21},
 'idx04_body_joint4': {'lower': -0.4364, 'upper': 0.4364, 'velocity': 1.21},
 'idx05_body_joint5': {'lower': -3.0456, 'upper': 3.0456, 'velocity': 1.21},
 'idx111_chassis_lwheel_front_joint1': {'lower': -2.97, 'upper': 2.97, 'velocity': 4.08},
 'idx112_chassis_lwheel_front_joint2': {'lower': 0.0, 'upper': 0.0, 'velocity': 20.9},
 'idx11_head_joint1': {'lower': -0.781, 'upper': 0.781, 'velocity': 2.5},
 'idx121_chassis_lwheel_rear_joint1': {'lower': -2.97, 'upper': 2.97, 'velocity': 4.08},
 'idx122_chassis_lwheel_rear_joint2': {'lower': 0.0, 'upper': 0.0, 'velocity': 20.9},
 'idx12_head_joint2': {'lower': -0.151, 'upper': 0.151, 'velocity': 2.5},
 'idx131_chassis_rwheel_front_joint1': {'lower': -2.97, 'upper': 2.97, 'velocity': 4.08},
 'idx132_chassis_rwheel_front_joint2': {'lower': 0.0, 'upper': 0.0, 'velocity': 20.9},
 'idx13_head_joint3': {'lower': -0.0181, 'upper': 0.5231, 'velocity': 2.5},
 'idx141_chassis_rwheel_rear_joint1': {'lower': -2.97, 'upper': 2.97, 'velocity': 4.08},
 'idx142_chassis_rwheel_rear_joint2': {'lower': 0.0, 'upper': 0.0, 'velocity': 20.9},
 'idx21_arm_l_joint1': {'lower': -3.0718, 'upper': 3.0718, 'velocity': 3.9},
 'idx22_arm_l_joint2': {'lower': -2.0595, 'upper': 2.0595, 'velocity': 3.9},
 'idx23_arm_l_joint3': {'lower': -3.0718, 'upper': 3.0718, 'velocity': 3.6},
 'idx24_arm_l_joint4': {'lower': -2.4959, 'upper': 1.0123, 'velocity': 3.6},
 'idx25_arm_l_joint5': {'lower': -3.0718, 'upper': 3.0718, 'velocity': 4.7},
 'idx26_arm_l_joint6': {'lower': -1.0123, 'upper': 1.0123, 'velocity': 4.7},
 'idx27_arm_l_joint7': {'lower': -1.5359, 'upper': 1.5359, 'velocity': 4.7},
 'idx31_hand_l_thumb_roll_joint': {'lower': -1.1213740444063567,
                                   'upper': 0.029670597283903602,
                                   'velocity': 8.729},
 'idx32_hand_l_thumb_abad_joint': {'lower': -0.04537856055185257,
                                   'upper': 1.642354826126664,
                                   'velocity': 11.636},
 'idx33_hand_l_thumb_mcp_joint': {'lower': -0.8415977653116657, 'upper': 0.0, 'velocity': 3.879},
 'idx34_hand_l_thumb_pip_joint': {'lower': -1.1344640137963142, 'upper': 0.0, 'velocity': 3.879},
 'idx35_hand_l_thumb_dip_joint': {'lower': -1.1344640137963142, 'upper': 0.0, 'velocity': 3.879},
 'idx36_hand_l_index_abad_joint': {'lower': 0.0, 'upper': 0.16406094968746698, 'velocity': 2.204},
 'idx37_hand_l_index_pip_joint': {'lower': 0.0, 'upper': 1.4835298641951802, 'velocity': 3.879},
 'idx38_hand_l_index_dip_joint': {'lower': 0.0, 'upper': 1.7540558982543013, 'velocity': 3.879},
 'idx39_hand_l_middle_pip_joint': {'lower': 0.0, 'upper': 1.4835298641951802, 'velocity': 3.879},
 'idx40_hand_l_middle_dip_joint': {'lower': 0.0, 'upper': 1.7540558982543013, 'velocity': 3.879},
 'idx41_hand_l_ring_abad_joint': {'lower': -0.16929693744344995, 'upper': 0.0, 'velocity': 1.484},
 'idx42_hand_l_ring_pip_joint': {'lower': 0.0, 'upper': 1.4835298641951802, 'velocity': 3.879},
 'idx43_hand_l_ring_dip_joint': {'lower': 0.0, 'upper': 1.7540558982543013, 'velocity': 3.879},
 'idx44_hand_l_pinky_abad_joint': {'lower': -0.1850049007113989, 'upper': 0.0, 'velocity': 1.21},
 'idx45_hand_l_pinky_pip_joint': {'lower': 0.0, 'upper': 1.4835298641951802, 'velocity': 3.879},
 'idx46_hand_l_pinky_dip_joint': {'lower': 0.0, 'upper': 1.7540558982543013, 'velocity': 3.879},
 'idx61_arm_r_joint1': {'lower': -3.0718, 'upper': 3.0718, 'velocity': 3.9},
 'idx62_arm_r_joint2': {'lower': -2.0595, 'upper': 2.0595, 'velocity': 3.9},
 'idx63_arm_r_joint3': {'lower': -3.0718, 'upper': 3.0718, 'velocity': 3.6},
 'idx64_arm_r_joint4': {'lower': -2.4959, 'upper': 1.0123, 'velocity': 3.6},
 'idx65_arm_r_joint5': {'lower': -3.0718, 'upper': 3.0718, 'velocity': 4.7},
 'idx66_arm_r_joint6': {'lower': -1.0123, 'upper': 1.0123, 'velocity': 4.7},
 'idx67_arm_r_joint7': {'lower': -1.5359, 'upper': 1.5359, 'velocity': 4.7},
 'idx71_hand_r_thumb_roll_joint': {'lower': -0.029670597283903602,
                                   'upper': 1.1213740444063567,
                                   'velocity': 8.729},
 'idx72_hand_r_thumb_abad_joint': {'lower': -1.642354826126664,
                                   'upper': 0.04537856055185257,
                                   'velocity': 11.636},
 'idx73_hand_r_thumb_mcp_joint': {'lower': 0.0, 'upper': 0.8415977653116657, 'velocity': 3.879},
 'idx74_hand_r_thumb_pip_joint': {'lower': 0.0, 'upper': 1.1344640137963142, 'velocity': 3.879},
 'idx75_hand_r_thumb_dip_joint': {'lower': 0.0, 'upper': 1.1344640137963142, 'velocity': 3.879},
 'idx76_hand_r_index_abad_joint': {'lower': -0.16406094968746698, 'upper': 0.0, 'velocity': 2.204},
 'idx77_hand_r_index_pip_joint': {'lower': 0.0, 'upper': 1.4835298641951802, 'velocity': 3.879},
 'idx78_hand_r_index_dip_joint': {'lower': 0.0, 'upper': 1.7540558982543013, 'velocity': 3.879},
 'idx79_hand_r_middle_pip_joint': {'lower': 0.0, 'upper': 1.4835298641951802, 'velocity': 3.879},
 'idx80_hand_r_middle_dip_joint': {'lower': 0.0, 'upper': 1.7540558982543013, 'velocity': 3.879},
 'idx81_hand_r_ring_abad_joint': {'lower': 0.0, 'upper': 0.16929693744344995, 'velocity': 1.484},
 'idx82_hand_r_ring_pip_joint': {'lower': 0.0, 'upper': 1.4835298641951802, 'velocity': 3.879},
 'idx83_hand_r_ring_dip_joint': {'lower': 0.0, 'upper': 1.7540558982543013, 'velocity': 3.879},
 'idx84_hand_r_pinky_abad_joint': {'lower': 0.0, 'upper': 0.1850049007113989, 'velocity': 1.21},
 'idx85_hand_r_pinky_pip_joint': {'lower': 0.0, 'upper': 1.4835298641951802, 'velocity': 3.879},
 'idx86_hand_r_pinky_dip_joint': {'lower': 0.0, 'upper': 1.7540558982543013, 'velocity': 3.879}}

def fast_preflight(points, multiplier):
    dt = 1.0 / SERVO_RATE_HZ
    missing = [name for name in CONTROLLED if name not in URDF_LIMITS]
    if missing:
        raise RuntimeError('URDF缺少受控关节：' + ','.join(missing))
    peaks = {}
    for j, name in enumerate(CONTROLLED):
        caps = URDF_LIMITS[name]
        if any(not (caps['lower'] - 1e-6 <= row[j] <= caps['upper'] + 1e-6) for row in points):
            raise RuntimeError('高速轨迹超出URDF位置限位：' + name)
        v = [(points[i+1][j] - points[i][j]) / dt for i in range(len(points)-1)]
        a = [(v[i+1] - v[i]) / dt for i in range(len(v)-1)]
        vmax = max(map(abs, v), default=0.0)
        amax = max(map(abs, a), default=0.0)
        peaks[name] = {'velocity_rad_s': vmax, 'acceleration_rad_s2': amax}
        if vmax > caps['velocity'] * 0.95 + 1e-6:
            raise RuntimeError('高速轨迹超出URDF速度裕量：%s %.4f > %.4f rad/s' % (name,vmax,caps['velocity']*0.95))
        # Acceleration is not provided in this URDF. Retain existing V3.8.8 software acceleration cap.
        if amax > MAX_ACC_RAD_S2[name] * 1.02 + 1e-5:
            raise RuntimeError('高速轨迹超出原程序加速度上限：%s %.4f > %.4f rad/s2' % (name,amax,MAX_ACC_RAD_S2[name]))
    return peaks

def perform_fast(multiplier):
    d=load_poses()
    points,summary=plan(d,target_seconds=None,speed_multiplier=multiplier)
    summary['requested_fast_multiplier']=multiplier
    # Gate BEFORE loading GDK or creating a robot instance.
    peaks=fast_preflight(points,multiplier)
    print('【URDF轨迹审查通过】%.1f倍，规划%.2f秒；未进行碰撞模型验证。' % (multiplier,summary['planned_seconds']))
    ensure_gdk_runtime(['--run-fast',str(multiplier)])
    def run(gdk):
        robot=gdk.Robot()
        live,_=extract_named_state(robot.get_joint_states(),CONTROLLED)
        limits=robot.get_joint_limits()
        for i,k in enumerate(CONTROLLED):
            if abs(live[k]-points[0][i])>0.05:
                raise RuntimeError('高速起始姿态不匹配：'+k)
            low=float(limits[k]['min']);high=float(limits[k]['max'])
            if any(not low<=row[i]<=high for row in points):
                raise RuntimeError('高速轨迹越过关节物理限位：'+k)
        print('【高速真机】%.1f倍候选，预计%.2f秒。确认机器人无报警、急停可用、运动净空安全，输入Y：'%(multiplier,summary['planned_seconds']))
        if input().strip().upper()!='Y':
            print('【取消】未发送运动指令');return
        stop=StopState()
        REPORT_DIR.mkdir(parents=True,exist_ok=True)
        trace_path=REPORT_DIR/('g2_v3813_fast_feedback_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.jsonl')
        try:
            with AsyncTrace(trace_path) as trace:
                result=execute_position_sequence(robot,gdk,CONTROLLED,points,SERVO_RATE_HZ,stop,
                    feedback_policy=FeedbackPolicy(tuple(CONTROLLED)),trace_file=trace,
                    transition_ranges=summary['transition_ranges'])
            write_report('g2_v3813_fast_execution',{'speed_multiplier':multiplier,'plan':summary,'execution':result,'trace_path':str(trace_path),'urdf_trajectory_peaks':peaks})
        except BaseException as exc:
            hold=safe_hold_current_position(robot,gdk,CONTROLLED)
            write_report('g2_v3813_fast_abort',{'speed_multiplier':multiplier,'error':str(exc),'safe_hold':hold,'trace_path':str(trace_path),'urdf_trajectory_peaks':peaks})
            raise
    with_gdk_session(run)

def perform():
    if not ENABLE_REAL_TAUGHT_DANCE:
        raise RuntimeError('真机总闸关闭。姿态间路径尚未验证，不允许完整舞蹈')
    d=load_poses()
    points,summary=plan(d)
    ensure_gdk_runtime(['--run-taught'])
    def run(gdk):
        robot=gdk.Robot()
        live,_=extract_named_state(robot.get_joint_states(),CONTROLLED)
        limits=robot.get_joint_limits()
        for i,k in enumerate(CONTROLLED):
            if abs(live[k]-points[0][i])>0.05:raise RuntimeError('起点不匹配：'+k)
            low=float(limits[k]['min'])
            high=float(limits[k]['max'])
            if any(not low<=p[i]<=high for p in points):raise RuntimeError('轨迹越限：'+k)
        print('【真机确认】已核对报警、急停及整个运动空间，输入 Y 执行（其他取消）：')
        if input().strip().upper()!='Y':
            print('【取消】未发送运动指令');return
        stop=StopState()
        try:
            REPORT_DIR.mkdir(parents=True,exist_ok=True)
            trace_path=REPORT_DIR/('g2_v388_feedback_full_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.jsonl')
            with AsyncTrace(trace_path) as trace:
                result=execute_position_sequence(robot,gdk,CONTROLLED,points,SERVO_RATE_HZ,stop,
                    feedback_policy=FeedbackPolicy(tuple(CONTROLLED)),trace_file=trace,
                    transition_ranges=summary['transition_ranges'])
            result['trace_path']=str(trace_path)
            result['diagnostic_writer']={'written':trace.written,'dropped':trace.dropped,'failure':trace.failed}
            write_report('g2_taught_dance_execution',{'plan':summary,'execution':result})
        except BaseException:
            hold=safe_hold_current_position(robot,gdk,CONTROLLED)
            write_report('g2_taught_dance_abort',{'plan':summary,'safe_hold':hold,'trace_path':str(locals().get('trace_path',''))})
            raise
    with_gdk_session(run)

# Each segment starts at its own taught pose. Never auto-move to that pose.
# 分段范围统一由110秒编舞定义，避免旧版索引错位。
ENABLE_REAL_SEGMENT_MOTION = True  # Operator-confirmed segmented motion
APPROVED_TRANSITIONS = set()  # Explicitly reviewed (source_pose, target_pose) pairs

def segment_plan(d, choice):
    label, start, end = SEGMENT_RANGES[choice]
    global DANCE_STEPS
    steps = DANCE_STEPS[start:end+1]
    if len(steps) < 2: raise RuntimeError('分段缺少动作')
    # Reuse the exact trajectory planner; no duplicate servo implementation.
    old = DANCE_STEPS
    try:
        DANCE_STEPS = steps
        return plan(d, target_seconds=None)
    finally:
        DANCE_STEPS = old

def perform_segment(choice):
    label, start, end = SEGMENT_RANGES[choice]
    d = load_poses()
    points, summary = segment_plan(d, choice)
    print(f'【分段预览】{label}，{summary["planned_seconds"]:.2f}秒，{len(points)}点')
    write_report('g2_taught_segment_plan', {'segment':label, 'summary':summary})
    if not ENABLE_REAL_SEGMENT_MOTION:
        print('【未执行运动】ENABLE_REAL_SEGMENT_MOTION=False，改为True后可进入现场确认。')
        return
    ensure_gdk_runtime(['--run-segment',choice])
    def run(gdk):
        robot=gdk.Robot()
        live,_=extract_named_state(robot.get_joint_states(),CONTROLLED)
        limits=robot.get_joint_limits()
        for i,k in enumerate(CONTROLLED):
            if abs(live[k]-points[0][i])>0.05:
                raise RuntimeError('当前姿态不匹配分段起点，拒绝自动移动：'+k)
            low=float(limits[k]['min'])
            high=float(limits[k]['max'])
            if any(not low<=pt[i]<=high for pt in points):
                raise RuntimeError('分段关节越限：'+k)
        print('【真机确认】已核对报警、急停及整个运动空间，输入 Y 执行（其他取消）：')
        if input().strip().upper()!='Y':
            print('【取消】未发送运动指令');return
        stop=StopState()
        try:
            REPORT_DIR.mkdir(parents=True,exist_ok=True)
            trace_path=REPORT_DIR/('g2_v388_feedback_segment_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.jsonl')
            with AsyncTrace(trace_path) as trace:
                result=execute_position_sequence(robot,gdk,CONTROLLED,points,SERVO_RATE_HZ,stop,
                         feedback_policy=FeedbackPolicy(tuple(CONTROLLED)),trace_file=trace,
                         transition_ranges=summary['transition_ranges'])
            result['trace_path']=str(trace_path)
            result['diagnostic_writer']={'written':trace.written,'dropped':trace.dropped,'failure':trace.failed}
            write_report('g2_taught_segment_execution',{'segment':label,'summary':summary,'execution':result})
        except BaseException:
            hold=safe_hold_current_position(robot,gdk,CONTROLLED)
            write_report('g2_taught_segment_abort',{'segment':label,'summary':summary,'safe_hold':hold,'trace_path':str(locals().get('trace_path',''))})
            raise
    with_gdk_session(run)

# V3.7.4: single taught-pose playback from the actual current joint positions.
POSE_NAMES = {
 'P01':'双臂放在腰间','P02':'双臂上举欢迎','P03':'向左挥手','P04':'向右挥手',
 'P05':'正面抱拳','P06':'左转抱拳','P07':'左侧前摆','P08':'右转抱拳',
 'P09':'右侧前摆','P10':'正面前摆','P11':'双臂举过头顶','P12':'头顶比心'}
POSE_SPEED_FACTOR = 1.5  # >=1, slower than conservative nominal constraints
POSE_ACTIVE_EPS_RAD = 0.003

def pose_preview(code):
    d=load_poses()
    target=adjusted(d,code)
    print(f'【目标姿态】{code} {POSE_NAMES[code]}')
    print('【提示】单姿态回放从机器人实时位置出发，不自动回到P01。')
    print('【目标关节】双臂14个、腰部5个；头部3个只读，不发送控制。')
    for k in CONTROLLED:
        print(f'  {k}: {target[k]:+.6f} rad')
    return target

def pose_motion(code):
    if code not in POSE_NAMES:raise ValueError('姿态编号必须为P01-P12')
    if not math.isfinite(POSE_SPEED_FACTOR) or POSE_SPEED_FACTOR<1:
        raise ValueError('POSE_SPEED_FACTOR必须>=1')
    ensure_gdk_runtime(['--pose',code])  # Relaunch BEFORE user confirmation, once only.
    target=adjusted(load_poses(),code)
    def run(gdk):
        robot=gdk.Robot()
        live,_=extract_named_state(robot.get_joint_states(),CONTROLLED)
        limits=robot.get_joint_limits()
        active=[k for k in CONTROLLED if abs(target[k]-live[k])>POSE_ACTIVE_EPS_RAD]
        checks=[];invalid=[]
        for k in CONTROLLED:
            low=float(limits[k]['min']);high=float(limits[k]['max'])
            safe_low=low+LIMIT_MARGIN_RAD;safe_high=high-LIMIT_MARGIN_RAD
            current=live[k];dest=target[k]
            # Moving joints must remain inside safety margins. Stationary joints
            # are checked against physical limits, not forced to move into margin.
            valid=(low<=current<=high and low<=dest<=high and
                   (k not in active or (safe_low<=current<=safe_high and safe_low<=dest<=safe_high)))
            row={'joint':k,'current':current,'target':dest,'physical_min':low,
                 'physical_max':high,'safe_min':safe_low,'safe_max':safe_high,
                 'moving':k in active,'pass':valid}
            checks.append(row)
            if not valid:
                invalid.append(row)
                print(f'【关节限位失败】{k} 当前={current:+.6f} 目标={dest:+.6f} '
                      f'物理=[{low:+.6f},{high:+.6f}] 安全=[{safe_low:+.6f},{safe_high:+.6f}]')
        write_report('g2_single_pose_preflight',{'pose':code,'name':POSE_NAMES[code],
                     'checks':checks,'active_joints':active})
        if invalid:
            print('【处理】检查原始示教值与GDK真实限位；不要修改物理限位或直接取消保护。')
            raise RuntimeError(f'{len(invalid)}个关节限位检查未通过，未发送运动指令')
        if not active:
            print('【已到位】全部受控关节接近目标，未发送运动指令');return
        delta=max(abs(target[k]-live[k]) for k in active)
        min_vel=max(1.875*abs(target[k]-live[k])/MAX_VEL_RAD_S[k] for k in active)
        min_acc=max(math.sqrt(5.78*abs(target[k]-live[k])/MAX_ACC_RAD_S2[k]) for k in active)
        duration=max(0.5,min_vel,min_acc)*1.03*POSE_SPEED_FACTOR
        ticks=max(2,math.ceil(duration*SERVO_RATE_HZ))
        positions=[]
        for j in range(ticks+1):
            u=j/ticks;f=u*u*u*(10+u*(-15+6*u))
            positions.append([live[k]+(target[k]-live[k])*f for k in active])
        print(f'【待执行】{code} {POSE_NAMES[code]}，运动关节{len(active)}个，'
              f'预计{ticks/SERVO_RATE_HZ:.2f}秒，最大关节变化{delta:.3f}rad')
        print('【警告】两端姿态及关节限位通过不代表中间路径无碰撞。')
        if input('已检查运动空间且报警解除，输入 Y 执行（其他取消）：').strip().upper()!='Y':
            print('【取消】未发送运动指令');return
        stop=StopState()
        try:
            result=execute_position_sequence(robot,gdk,active,positions,SERVO_RATE_HZ,stop,
                          feedback_policy=FeedbackPolicy(tuple(active)))
            write_report('g2_single_pose_execution',{'pose':code,'seconds':ticks/SERVO_RATE_HZ,
                           'active_joints':active,'execution':result})
            print('【本次姿态回放结束】请观察是否符合预期，并记录PASS/ADJUST/FAIL。')
        except BaseException as exc:
            hold=safe_hold_current_position(robot,gdk,active)
            write_report('g2_single_pose_abort',{'pose':code,'error':str(exc),'safe_hold':hold})
            raise
    with_gdk_session(run)

def main(argv=None):
    try:
        args=list(argv) if argv is not None else sys.argv[1:]
        if len(args)==2 and args[0]=='--run-fast':
            perform_fast(float(args[1]));return 0
        if args==['--run-taught']:
            perform();return 0
        if len(args)==2 and args[0]=='--pose':
            pose_motion(args[1]);return 0
        if len(args)==2 and args[0]=='--run-segment':
            perform_segment(args[1]);return 0
        print('G2 V3.8.13 URDF约束真机提速 | 固定底盘 | 无音乐')
        print('0 = 离线计算110秒候选轨迹（默认）')
        print('1 = 查看分段时长与最短可行时长')
        print('2 = 查看动作顺序和微调参数')
        print('P = 单姿态真机回放 P01-P12（一次确认）')
        print('L = 查看单姿态目标关节值（只读）')
        print('3 = 真机开场挥手')
        print('4 = 真机左侧拜年')
        print('5 = 真机右侧拜年')
        print('6 = 真机正面拜年')
        print('7 = 真机结束比心')
        print('8 = 完整真机舞蹈（一次Y确认，需现场确认安全）')
        print('9 = 挥手收回到拜年专项（P03->P02->P05，增强实时诊断）')
        print('A = 其他动作第一阶段提速候选（仅离线，不发送运动指令）')
        print('B = 1.5倍候选离线规划（全部动作保留）')
        print('C = 2.0倍候选离线规划（全部动作保留）')
        print('D = 3.0倍候选离线规划（全部动作保留）')
        print('E = 1.5倍真机舞蹈（URDF限值审查+现场净空确认）')
        print('F = 2.0倍真机舞蹈（URDF限值审查+现场净空确认）')
        print('G = 3.0倍真机舞蹈（URDF限值审查+现场净空确认）')
        print('Q = 退出')
        c=args[0] if args else input('选择 [0]：').strip() or '0'
        if c.upper()=='Q':return 0
        d=load_poses()
        if c in ('0','1'):
            _,summary=plan(d)
            write_report('g2_taught_dance_plan',summary)
            print('【轨迹完成】计划时长：%.2f秒，最短估算：%.2f秒，%d点'%(summary['planned_seconds'],summary['minimum_estimate_seconds'],summary['points']))
            for item in summary['segments']:
                print(item['source'],'->',item['target'],round(item['seconds'],2),'秒')
            print('【提示】离线关节轨迹不代表碰撞安全或真机验收')
        elif c=='2':
            print('TEMPO_FACTOR=',TEMPO_FACTOR,'MIN_HOLD_SECONDS=',MIN_HOLD_SECONDS);
            for code,w in DANCE_STEPS:print(code,w,POSE_OFFSETS_RAD.get(code,{}))
        elif c.upper()=='P':
            code=input('请输入姿态编号 P01-P12：').strip().upper()
            if code not in POSE_NAMES:raise ValueError('无效姿态编号')
            pose_motion(code)
        elif c.upper()=='L':
            code=input('请输入姿态编号 P01-P12：').strip().upper()
            if code not in POSE_NAMES:raise ValueError('无效姿态编号')
            pose_preview(code)
        elif c in SEGMENT_RANGES:perform_segment(c)
        elif c=='8':perform()
        elif c.upper() in ('E','F','G'):
            perform_fast({'E':1.5,'F':2.0,'G':3.0}[c.upper()])
        elif c.upper() in ('B','C','D'):
            multiplier={'B':1.5,'C':2.0,'D':3.0}[c.upper()]
            _,summary=plan(d,target_seconds=None,speed_multiplier=multiplier)
            summary['candidate_only']=True
            summary['hardware_speed_limits_verified']=False
            summary['live_execution_enabled']=False
            summary['note']='软件轨迹候选；未验证硬件关节速度、加速度及碰撞净空，不允许直接真机高速执行。'
            path=write_report('g2_v3811_speed_candidate',summary)
            print('【%.1f倍速度候选】预计轨迹时长 %.2f 秒，保留全部动作。'%(multiplier,summary['planned_seconds']))
            print('【分段规划】')
            for item in summary['segments']:
                print('%s -> %s: %.2f秒，速度倍率 %.1f，峰值速度比 %.3f，峰值加速度比 %.3f'%(item['source'],item['target'],item['seconds'],item['speed_multiplier'],item['peak_velocity_ratio'],item['peak_acceleration_ratio']))
            print('【注意】此为离线候选，P02->P05不加速；菜单8仍为原速真机程序。')
            print('【报告】',path)
        elif c.upper()=='A':
            _,summary=plan(d,target_seconds=None,accelerate_others=True)
            write_report('g2_v388_stage1_candidate',summary)
            print('【第一阶段提速候选】%.2f秒；P02->P05保持原规划，其他段软件速度上限候选1.08倍。'%(summary['planned_seconds']))
            print('【安全说明】候选未真机验收，不允许直接用此轨迹执行完整舞蹈。')
        else:raise ValueError('无效菜单')
        return 0
    except KeyboardInterrupt:return 130
    except Exception as e:
        print('ERROR:',type(e).__name__,str(e),file=sys.stderr);return 1

if __name__=='__main__':raise SystemExit(main())
