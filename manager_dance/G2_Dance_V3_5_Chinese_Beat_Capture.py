#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""G2 GDK 4.1.5: 22-joint read-only beat capture, no motion commands."""
import json
import math
import os
import sys
import tempfile
import time
from datetime import datetime
from pathlib import Path

JOINTS = ([f"idx{i:02d}_waist_joint{i+1}" for i in range(5)] +
          [f"idx{i+10:02d}_head_joint{i+1}" for i in range(3)] +
          [f"idx{i+15:02d}_left_arm_joint{i+1}" for i in range(7)] +
          [f"idx{i+22:02d}_right_arm_joint{i+1}" for i in range(7)])
# Use the verified names from V3.3.1 rather than the numeric assumptions above.
JOINTS = ([f"idx{n:02d}_waist_joint{j}" for n,j in zip(range(0,5),range(1,6))] +
          [f"idx{n:02d}_head_joint{j}" for n,j in zip(range(11,14),range(1,4))] +
          [f"idx{n:02d}_left_arm_joint{j}" for n,j in zip(range(15,22),range(1,8))] +
          [f"idx{n:02d}_right_arm_joint{j}" for n,j in zip(range(22,29),range(1,8))])
# Resolve names by joint suffix against live GDK states, preserving actual names.
LABELS = ['双臂抬起，准备拜年','向左恭喜发财','拜年回中','向右恭喜发财',
          '拜年回中','再次向左拜年','再次向右拜年','正面拜年结束','双臂上举','头顶比心']
DURATIONS = [3,4,3,4,3,3,3,2,3,2]
ROOT = Path(__file__).resolve().parent
DATA = ROOT/'reports'/'dance_keyframes'/'g2_v3_5_beats.json'
LOGS = ROOT/'reports'/'runtime_logs'

def load():
    if DATA.exists():
        d=json.loads(DATA.read_text(encoding='utf-8'))
        if d.get('schema')!=1: raise RuntimeError('节拍数据格式不匹配')
        return d
    return {'schema':1,'version':'3.5','durations_s':DURATIONS,'beats':{}}

def save(d):
    DATA.parent.mkdir(parents=True,exist_ok=True)
    fd,tmp=tempfile.mkstemp(dir=str(DATA.parent),prefix='.beats_',suffix='.tmp')
    try:
        with os.fdopen(fd,'w',encoding='utf-8') as f:
            json.dump(d,f,ensure_ascii=False,indent=2)
            f.flush();os.fsync(f.fileno())
        os.replace(tmp,DATA)
    finally:
        if os.path.exists(tmp):os.unlink(tmp)

def capture(index):
    print(f'【准备记录】第{index:02d}拍：{LABELS[index-1]}')
    print('请使用官方拖拽示教模式调整双臂、腰部和头部，确认无碰撞并等待稳定。')
    input('调整完成后按回车开始采集；取消请按 Ctrl+C：')
    print('【开始采集】正在读取全部22个关节位置……')
    import agibot_gdk as gdk
    gdk.init()
    robot=None
    try:
        robot=gdk.Robot()
        time.sleep(1)
        states=robot.get_joint_states().get('states',[])
        limits=robot.get_joint_limits()
        # Exact joint names are obtained from live GDK rather than guessed indices.
        expected={'waist':5,'head':3,'left_arm':7,'right_arm':7}
        selected={}
        for group,count in expected.items():
            matches=[v for v in states if group in str(v.get('name','')) and 'joint' in str(v.get('name',''))]
            if len(matches)!=count:
                raise RuntimeError(f'{group}关节数量异常：{len(matches)}，预期{count}')
            for v in matches:
                name=v['name'];pos=float(v['motor_position']);vel=float(v.get('motor_velocity',0))
                if not math.isfinite(pos) or not math.isfinite(vel) or int(v.get('error_code',0))!=0:
                    raise RuntimeError(f'关节反馈异常：{name}')
                if name not in limits or not float(limits[name]['min'])<=pos<=float(limits[name]['max']):
                    raise RuntimeError(f'关节越过物理限位：{name}')
                selected[name]=pos
        time.sleep(.35)
        second={v['name']:v for v in robot.get_joint_states().get('states',[])}
        if not all(n in second for n in selected):raise RuntimeError('第二次采样不完整')
        drift=max(abs(float(second[n]['motor_position'])-p) for n,p in selected.items())
        if drift>.008:raise RuntimeError(f'姿态未稳定：{drift:.6f} rad')
        d=load();d['beats'][str(index)]={'label':LABELS[index-1],'positions_rad':selected,
            'captured_at':datetime.now().isoformat(),'max_drift_rad':drift,'clearance_approved':False}
        save(d)
        LOGS.mkdir(parents=True,exist_ok=True)
        stamp=datetime.now().strftime('%Y%m%d_%H%M%S')
        (LOGS/f'g2_v3_5_capture_beat_{index:02d}_{stamp}.json').write_text(
            json.dumps({'beat':index,'joint_count':len(selected),'positions_rad':selected,'max_drift_rad':drift},ensure_ascii=False,indent=2),encoding='utf-8')
        print(f'【采集完成】{len(selected)}/22个关节读取成功。')
        print(f'【保存成功】第{index:02d}拍关节数据已保存：{DATA}')
        print('【本次记录结束】可以继续采集下一拍。')
    finally:
        if robot is not None:
            try: robot.release()
            except Exception: pass
        try:gdk.release()
        except Exception:pass

def main():
    print('===== G2 V3.5 关节动作示教采集 =====')
    print('0 = 查看已记录动作\n1 = 开始记录指定节拍\n2 = 检查全部节拍\nQ = 退出')
    choice=input('请选择 [0]：').strip().upper() or '0'
    if choice=='Q':return
    if choice=='0':
        d=load()
        for i,label in enumerate(LABELS,1):
            print(f'{i:02d} {label}（{DURATIONS[i-1]}秒）：'+('已记录' if str(i) in d['beats'] else '未记录'))
    elif choice=='1':
        i=int(input('请输入节拍编号（1-10）：').strip())
        if not 1<=i<=10:raise ValueError('节拍编号必须是1到10')
        capture(i)
    elif choice=='2':
        d=load();missing=[i for i in range(1,11) if str(i) not in d['beats']]
        print('【检查完成】'+('全部10拍已记录；过渡碰撞仍需验证，不允许自动回放。' if not missing else f'尚未记录节拍：{missing}'))
    else:raise ValueError('无效菜单选项')

if __name__=='__main__':
    try:main()
    except KeyboardInterrupt:print('\n【已取消】未保存本次采集。')
    except Exception as e:
        print(f'【采集失败】{type(e).__name__}: {e}；未覆盖原有记录。',file=sys.stderr)
        sys.exit(1)
