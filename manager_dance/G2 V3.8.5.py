#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""G2 V3.8.5 read-only diagnostic companion for V3.8.4 JSONL.
No GDK import or robot control. Python 3.10 compatible.
"""
import json, math, statistics, sys
from pathlib import Path
from datetime import datetime
from collections import defaultdict

ROOT=Path(__file__).resolve().parent
LOGDIR=ROOT/'reports'/'runtime_logs'
TARGETS=('idx62_arm_r_joint2','idx64_arm_r_joint4','idx63_arm_r_joint3','idx23_arm_l_joint3')

def median(values):
    return statistics.median(values) if values else None

def quantile(values, fraction):
    if not values:return None
    a=sorted(values);return a[min(len(a)-1,max(0,round((len(a)-1)*fraction)))]

def load(path):
    groups=defaultdict(list);invalid=0;total=0
    with path.open(encoding='utf-8-sig') as f:
        for line in f:
            try:
                r=json.loads(line)
                if not all(k in r for k in ('joint_name','command_rad','actual_rad','trajectory_time_s','transition')):raise ValueError()
                if not all(math.isfinite(float(r[k])) for k in ('command_rad','actual_rad','trajectory_time_s')):raise ValueError()
                groups[(r['transition'],r['joint_name'])].append(r);total+=1
            except (ValueError,KeyError,TypeError,json.JSONDecodeError):invalid+=1
    for rows in groups.values():rows.sort(key=lambda x:float(x['trajectory_time_s']))
    return groups,total,invalid

def calc(rows):
    if len(rows)<5:return {'status':'INSUFFICIENT_SAMPLES','samples':len(rows)}
    t=[float(r['trajectory_time_s']) for r in rows]
    c=[float(r['command_rad']) for r in rows]
    a=[float(r['actual_rad']) for r in rows]
    e=[x-y for x,y in zip(a,c)]
    intervals=[t[i]-t[i-1] for i in range(1,len(t)) if t[i]>t[i-1]]
    vcmd=[];vact=[];vt=[]
    for i in range(1,len(t)):
        dt=t[i]-t[i-1]
        if dt<=0:continue
        vcmd.append((c[i]-c[i-1])/dt);vact.append((a[i]-a[i-1])/dt);vt.append(t[i])
    # Moving-average velocity smoothing, explicitly diagnostic (not actuator truth).
    def smooth(x,half=2):return [sum(x[max(0,i-half):i+half+1])/len(x[max(0,i-half):i+half+1]) for i in range(len(x))]
    vc=smooth(vcmd);va=smooth(vact)
    velocity_residual=[x-y for x,y in zip(va,vc)]
    # Compare positions at discrete shifts of feedback samples. A shift is NOT
    # a verified hardware delay, and only used to generate a hypothesis.
    lag=[]
    for shift in range(-10,11):
        pairs=[(a[i],c[i+shift]) for i in range(len(t)) if 0<=i+shift<len(t)]
        if len(pairs)<20:continue
        rmse=math.sqrt(sum((x-y)**2 for x,y in pairs)/len(pairs))
        lag.append((rmse,shift))
    best=min(lag) if lag else (None,0)
    peak=max(range(len(e)),key=lambda i:abs(e[i]))
    above=[i for i,x in enumerate(e) if abs(x)>=0.06]
    runs=[]
    for i in above:
        if not runs or i>runs[-1][-1]+1:runs.append([i])
        else:runs[-1].append(i)
    longrun=max(runs,key=len) if runs else []
    actual_reversals=sum(1 for i in range(1,len(va)) if va[i]*va[i-1]<0 and abs(vc[i])>0.02 and abs(vc[i-1])>0.02)
    return {'status':'ANALYZED','samples':len(rows),'peak_abs_error_rad':round(abs(e[peak]),6),
      'peak_time_s':round(t[peak],3),'peak_signed_error_rad':round(e[peak],6),
      'warning_samples_0_06':len(above),
      'longest_warning_run_samples':len(longrun),
      'longest_warning_run_duration_s':round(t[longrun[-1]]-t[longrun[0]],3) if longrun else 0,
      'median_feedback_interval_s':median(intervals),
      'p95_feedback_interval_s':quantile(intervals,.95),
      'velocity_residual_p95_abs_rad_s':quantile([abs(x) for x in velocity_residual],.95),
      'actual_velocity_reversal_count_while_command_moving':actual_reversals,
      'candidate_shift_samples':best[1],
      'candidate_shift_seconds_approx':round(best[1]*median(intervals),4) if intervals else None,
      'aligned_rmse_rad':round(best[0],6) if best[0] is not None else None,
      'raw_rmse_rad':round(math.sqrt(sum(x*x for x in e)/len(e)),6),
      'lag_note':'Shift minimizes position RMSE; not a verified controller or feedback timestamp delay.',
      'velocity_note':'Actual velocity is finite difference of ~10Hz feedback, smoothed over 5 samples; not motor internal velocity.'}

def analyze(path):
    groups,total,invalid=load(path)
    report={'version':'3.8.5','mode':'OFFLINE_READ_ONLY','input_file':str(path),
       'created_at':datetime.now().isoformat(timespec='seconds'),
       'records':total,'invalid_lines':invalid,'transitions':{},'focused_joints':{}}
    for (transition,joint),rows in groups.items():
        result=calc(rows)
        report['transitions'].setdefault(transition,{})[joint]=result
        if transition=='P02->P05' and joint in TARGETS:report['focused_joints'][joint]=result
    return report

def main():
    print('G2 V3.8.5 只读诊断 | 不连接GDK，不发送运动指令')
    print('1 = 自动分析最新V3.8.4 JSONL/TXT（默认）')
    print('2 = 输入现有JSONL/TXT路径')
    print('Q = 退出')
    choice=input('选择 [1]：').strip().upper() or '1'
    if choice=='Q':return 0
    if choice=='1':
        files=sorted(list(LOGDIR.glob('g2_v384_feedback_*.jsonl'))+list(LOGDIR.glob('g2_v384_feedback_*.txt')),
                     key=lambda p:p.stat().st_mtime,reverse=True)
        if not files:
            files=sorted(list(ROOT.glob('g2_v384_feedback_*.txt'))+list(ROOT.glob('g2_v384_feedback_*.jsonl')),
                         key=lambda p:p.stat().st_mtime,reverse=True)
        if not files:
            print('未找到V3.8.4反馈文件。请使用菜单2指定文件路径。');return 2
        path=files[0]
    elif choice=='2':path=Path(input('输入文件完整路径：').strip().strip('"')).expanduser()
    else:print('无效选项');return 2
    if not path.is_file():print('文件不存在：',path);return 2
    result=analyze(path)
    LOGDIR.mkdir(parents=True,exist_ok=True)
    dest=LOGDIR/('g2_v385_diagnostic_'+datetime.now().strftime('%Y%m%d_%H%M%S')+'.json')
    dest.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    print('记录:',result['records'],'无效行:',result['invalid_lines'])
    for name,item in result['focused_joints'].items():
        print(name,'峰值:',item.get('peak_abs_error_rad'),'rad',
              '轨迹时间:',item.get('peak_time_s'),'s',
              '候选滞后:',item.get('candidate_shift_seconds_approx'),'s',
              '速度残差P95:',item.get('velocity_residual_p95_abs_rad_s'),'rad/s')
    print('诊断报告:',dest)
    print('注意：滞后为统计假设，不代表已证实的伺服延迟；不能据此放宽0.08rad保护。')
    return 0
if __name__=='__main__':raise SystemExit(main())
