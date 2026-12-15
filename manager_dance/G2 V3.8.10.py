#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""V3.8.10: retain the complete V3.8.8 GDK servo implementation, add guarded speed planning.
Requires the original V3.8.8 .py in the same directory. No new SDK API is introduced.
"""
import importlib.util
import sys
from pathlib import Path

BASE_FILE = Path(__file__).resolve().parent / 'G2_Dance_V3_8_8_Stage1_Speed_And_Diagnostics.py'
SPEED_OPTIONS = {'0': 1.0, '1': 1.08}


def load_base():
    if not BASE_FILE.is_file():
        raise FileNotFoundError('未找到原始V3.8.8程序，请将两个Python文件放在同一manager_dance目录：' + str(BASE_FILE))
    spec = importlib.util.spec_from_file_location('g2_v388_verified_base', str(BASE_FILE))
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return mod


def main():
    base = load_base()
    print('G2 V3.8.10 原编舞关节速度选择器')
    print('0 = 原速110秒基准（原V3.8.8真机控制）')
    print('1 = 非P02到P05动作1.08倍速度候选（只读，不执行真机）')
    print('2 = 只读对比两个速度规划')
    print('Q = 退出')
    choice = input('请选择：').strip().upper()
    if choice == 'Q':
        return 0
    if choice not in ('0', '1', '2'):
        raise ValueError('无效菜单')
    poses = base.load_poses()
    original_plan = base.plan

    def accelerated_plan(d, target_seconds=None):
        # Reuse the original planner. P02->P05 retains its original minimum duration.
        return original_plan(d, target_seconds=None, accelerate_others=True)

    if choice == '2':
        for label, kw in [('基准', {}), ('1.08倍候选', {'target_seconds': None, 'accelerate_others': True})]:
            _, summary = original_plan(poses, **kw)
            print('%s：%.2f秒' % (label, summary['planned_seconds']))
        return 0
    if choice == '0':
        return base.main(['8'])

    points, summary = accelerated_plan(poses)
    baseline_points, baseline = original_plan(poses)
    print('【离线候选】%.2f秒；基准%.2f秒；节省%.2f秒' %
          (summary['planned_seconds'], baseline['planned_seconds'],
           baseline['planned_seconds'] - summary['planned_seconds']))
    if summary['planned_seconds'] >= baseline['planned_seconds'] - 0.01:
        raise RuntimeError('提速候选没有实际缩短轨迹，拒绝真机执行')
    if not summary.get('stage1_acceleration_candidate'):
        raise RuntimeError('规划器未确认使用提速轨迹，拒绝真机执行')
    if any(s['source'] == 'P02' and s['target'] == 'P05' and s['seconds'] < 19.0
           for s in summary['segments']):
        raise RuntimeError('P02到P05保护时长异常，拒绝真机执行')
    # The original software velocity limits are not certified physical limits.
    # Do not silently bypass the original safety preflight or tracking stop.
    print('【提示】原版已观测到0.078389rad跟踪误差，接近0.08rad停止阈值。')
    print('此候选提高了其他关节段的软件速度上限，尚无真机速度能力验证。')
    print('【未执行】请先通过厂家确认速度范围、运动净空与分段跟踪能力。')
    base.write_report('g2_v3810_speed_candidate', summary)
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (Exception, KeyboardInterrupt) as exc:
        print('停止：%s' % exc, file=sys.stderr)
        sys.exit(1)
