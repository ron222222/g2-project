#!/usr/bin/python3.10
# -*- coding: utf-8 -*-
"""G2 product-vision right arm + right O10: four manual waypoints, read only.
GDK is initialized once per process and released once on exit.
No motion, servo, reset, or home commands are issued.
"""
from __future__ import annotations
import hashlib
import importlib
import json
import math
import os
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parent
REPORT_DIR = ROOT / 'reports' / '04_o10' / 'product_prepare'
ARM = tuple(f'idx{i}_arm_r_joint{i-60}' for i in range(61, 68))
HAND = (
    'idx71_hand_r_thumb_roll_joint', 'idx72_hand_r_thumb_abad_joint',
    'idx73_hand_r_thumb_mcp_joint', 'idx76_hand_r_index_abad_joint',
    'idx77_hand_r_index_pip_joint', 'idx79_hand_r_middle_pip_joint',
    'idx81_hand_r_ring_abad_joint', 'idx82_hand_r_ring_pip_joint',
    'idx84_hand_r_pinky_abad_joint', 'idx85_hand_r_pinky_pip_joint',
)
LABELS = tuple(f'WAYPOINT_{i:02d}' for i in range(1, 5))
BLOCKERS = (
    'O10_PRODUCT_PREPARE_TARGET_NOT_VERIFIED',
    'O10_GRASP_RELEASE_NOT_VERIFIED',
    'O10_TOOL_TCP_AND_APPROACH_CLEARANCE_NOT_VERIFIED',
    '90_TO_93_LIVE_DATA_HANDOFF_NOT_VALIDATED',
    'GDK_RIGHT_ARM_MOTION_PATH_NOT_VALIDATED',
    'O10_PINKY_ABAD_CURRENT_LIMIT_NOT_RESOLVED',
)
PINKY_ABAD_V4_MAX_RAD = 0.1850049007113989
STATIONARY_DELTA_RAD = 0.010
VELOCITY_GATE_RAD_S = 0.05
SAMPLE_GAP_S = 0.30


def attr(obj, key):
    return obj[key] if isinstance(obj, dict) else getattr(obj, key)


def finite(value, label):
    if isinstance(value, bool):
        raise ValueError(f'{label}: boolean is not numeric')
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f'{label}: nonfinite value')
    return result


def init_session():
    # Reuse existing GDK 4.1.5 PyCharm environment; never reinitialize after release.
    gdk = importlib.import_module('agibot_gdk')
    result = gdk.gdk_init()
    if result is not None and int(result) != 0:
        raise RuntimeError(f'gdk_init failed: {result}')
    robot = gdk.Robot()
    return gdk, robot


def sample(robot):
    start_ns = time.time_ns()
    arm_raw = robot.get_joint_states()
    states = list(attr(arm_raw, 'states'))
    by_name = {}
    for state in states:
        name = str(attr(state, 'name')).strip()
        if name in ARM:
            if name in by_name:
                raise ValueError(f'duplicate right arm joint {name}')
            by_name[name] = state
    if set(by_name) != set(ARM):
        raise ValueError(f'missing right arm joints: {sorted(set(ARM)-set(by_name))}')
    arm = []
    for name in ARM:
        state = by_name[name]
        arm.append({
            'name': name,
            'position_rad': finite(attr(state, 'motor_position'), name),
            'velocity_rad_s': finite(attr(state, 'motor_velocity'), name),
            'error_code': int(attr(state, 'error_code')),
            'position_source': 'motor_position',
        })
    hand_raw = robot.get_end_state()
    right = attr(hand_raw, 'right_end_state')
    names = [str(n).strip() for n in attr(right, 'names')]
    raw_names = [str(n) for n in attr(right, 'names')]
    states = list(attr(right, 'end_states'))
    if tuple(names) != HAND or len(states) != len(HAND):
        raise ValueError('right O10 joint names/order mismatch')
    hand = []
    for name, raw_name, state in zip(names, raw_names, states):
        hand.append({
            'name': name, 'raw_name': raw_name,
            'position_rad': finite(attr(state, 'position'), name),
            'velocity_rad_s': finite(attr(state, 'velocity'), name),
            'enabled': bool(attr(state, 'enable')),
            'error_code': int(attr(state, 'err_code')),
        })
    errors = [j['name'] for j in arm + hand if j['error_code'] != 0]
    disabled = [j['name'] for j in hand if not j['enabled']]
    moving = [j['name'] for j in arm + hand if abs(j['velocity_rad_s']) > VELOCITY_GATE_RAD_S]
    if errors or disabled or moving:
        raise ValueError(f'unsafe state: errors={errors}, disabled={disabled}, moving={moving}')
    return {
        'right_arm': {'joints': arm, 'source_timestamp_ns': int(attr(arm_raw, 'timestamp'))},
        'right_o10': {'joints': hand},
        'capture_start_ns': start_ns,
        'capture_end_ns': time.time_ns(),
    }


def stable_capture(robot):
    first = sample(robot)
    time.sleep(SAMPLE_GAP_S)
    second = sample(robot)
    differences = [abs(a['position_rad']-b['position_rad'])
                   for group in ('right_arm', 'right_o10')
                   for a, b in zip(first[group]['joints'], second[group]['joints'])]
    maximum = max(differences)
    if maximum > STATIONARY_DELTA_RAD:
        raise ValueError(f'joint state not stationary: max delta {maximum:.7f} rad')
    if second['right_arm']['source_timestamp_ns'] <= 0:
        raise ValueError('right arm timestamp missing')
    second['two_sample_max_delta_rad'] = maximum
    second['sample_interval_s'] = SAMPLE_GAP_S
    second['pinky_abad_above_v4_limit'] = (
        second['right_o10']['joints'][8]['position_rad'] > PINKY_ABAD_V4_MAX_RAD
    )
    return second


def save(label, pose, observation):
    REPORT_DIR.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now(timezone.utc).strftime('%Y%m%d_%H%M%S_%f')
    destination = REPORT_DIR / f'93_g2_o10_{label.lower()}_v4_{stamp}.json'
    payload = {
        'program': '93_g2_yolo_o10_manual_waypoint_capture_v4',
        'label': label,
        'capture_time_utc': datetime.now(timezone.utc).isoformat(),
        'verification': 'READ_ONLY_WAYPOINT_CAPTURE_CANDIDATE',
        'operator_observation': observation,
        'pose': pose,
        'approved_for_motion': False,
        'path_to_next_verified': False,
        'motion_commands_sent': 0,
        'blockers': list(BLOCKERS),
    }
    with destination.open('x', encoding='utf-8') as output:
        json.dump(payload, output, ensure_ascii=False, indent=2)
        output.write('\n')
    if json.loads(destination.read_text(encoding='utf-8')) != payload:
        raise RuntimeError('saved JSON readback mismatch')
    print('保存并回读成功:', destination)
    print('SHA256:', hashlib.sha256(destination.read_bytes()).hexdigest())


def run(robot):
    completed = set()
    while True:
        print('\n1 采集 WAYPOINT_01 | 2 采集 WAYPOINT_02 | 3 采集 WAYPOINT_03 | 4 采集 WAYPOINT_04 | 5 查看进度 | 0 退出')
        choice = input('请输入菜单编号: ').strip()
        if choice == '0':
            return
        if choice == '5':
            print('已采集:', sorted(completed), '待采集:', [n for n in LABELS if n not in completed])
            continue
        if choice not in ('1', '2', '3', '4'):
            print('无效菜单编号')
            continue
        label = LABELS[int(choice)-1]
        if label in completed:
            print('本次会话已保存此点，不重复覆盖')
            continue
        if input('确认手臂/灵巧手已停止且无控制权冲突，输入 READ: ').strip() != 'READ':
            print('已取消')
            continue
        try:
            pose = stable_capture(robot)
        except Exception as exc:
            print('采集失败:', type(exc).__name__, str(exc))
            print('GDK 会话可能异常；为避免重复初始化，程序现在退出，请检查环境后重新运行。')
            return
        print('右臂关节:', [(j['name'], round(j['position_rad'], 6)) for j in pose['right_arm']['joints']])
        print('右 O10 关节:', [(j['name'], round(j['position_rad'], 6)) for j in pose['right_o10']['joints']])
        if pose['pinky_abad_above_v4_limit']:
            print('警告：小指 ABAD 反馈超过 v4 上限。仅记录，不授权运动。')
        note = input('输入现场间隙/接触观察备注: ').strip()
        if input('确认保存该候选点请输入 SAVE: ').strip() != 'SAVE':
            print('本点未保存')
            continue
        save(label, pose, note)
        completed.add(label)
        if len(completed) == 4:
            print('四个 WAYPOINT 均已采集，仍需验证相邻路径；不会自动运动。')


def main():
    print('93 v4 | 右臂+右O10 四点只读采集 | GDK 单次初始化')
    gdk = None
    initialized = False
    try:
        gdk, robot = init_session()
        initialized = True
        run(robot)
    except Exception as exc:
        print('BLOCKED:', type(exc).__name__, str(exc))
        raise
    finally:
        if initialized:
            try:
                gdk.gdk_release()
                print('GDK 会话已释放')
            except Exception as exc:
                print('GDK 释放异常:', str(exc))
        print('EXIT WITHOUT MOTION')


if __name__ == '__main__':
    try:
        main()
    except (KeyboardInterrupt, EOFError):
        print('操作员终止；无运动命令')
    except Exception:
        sys.exit(1)
