#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""G2 GDK 4.1.5: 22-joint read-only beat capture, no motion commands."""
import json
from typing import Sequence, Tuple, List, Dict, Any
import math
import os
import sys
import tempfile
import time
from datetime import datetime
from pathlib import Path

WAIST_JOINTS = [f"idx0{i}_body_joint{i}" for i in range(1, 6)]
HEAD_JOINTS = ["idx11_head_joint1", "idx12_head_joint2", "idx13_head_joint3"]
LEFT_ARM_JOINTS = [f"idx2{i}_arm_l_joint{i}" for i in range(1, 8)]
RIGHT_ARM_JOINTS = [f"idx6{i}_arm_r_joint{i}" for i in range(1, 8)]
ARM_JOINTS = LEFT_ARM_JOINTS + RIGHT_ARM_JOINTS
ALL_JOINTS = WAIST_JOINTS + HEAD_JOINTS + ARM_JOINTS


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

def capture(index):
    print(f'【准备记录】第{index:02d}拍：{LABELS[index-1]}')
    print('请使用官方拖拽示教模式调整双臂、腰部和头部，确认无碰撞并等待稳定。')
    input('调整完成后按回车开始采集；取消请按 Ctrl+C：')
    print('【开始采集】正在读取全部22个关节位置……')
    # V3.3.7 exact environment re-exec before any GDK import.
    ensure_gdk_runtime(["--capture-beat", str(index)])
    def read_only(gdk):
        robot=gdk.Robot()
        time.sleep(1.0)
        raw=robot.get_joint_states()
        states={v.get('name'):v for v in raw.get('states',[])}
        limits=robot.get_joint_limits()
        selected={}
        for name in ALL_JOINTS:
            if name not in states or name not in limits:
                raise RuntimeError(f'缺少关节状态或限位：{name}')
            state=states[name]
            pos=float(state['motor_position'])
            vel=float(state.get('motor_velocity',0.0))
            code=int(state.get('error_code',0))
            if not math.isfinite(pos) or not math.isfinite(vel) or code != 0:
                raise RuntimeError(f'关节反馈异常：{name}，错误码={code}')
            if not float(limits[name]['min']) <= pos <= float(limits[name]['max']):
                raise RuntimeError(f'关节超出物理限位：{name}')
            selected[name]=pos
        time.sleep(0.35)
        later={v.get('name'):v for v in robot.get_joint_states().get('states',[])}
        if any(n not in later for n in ALL_JOINTS):
            raise RuntimeError('第二次采样不完整')
        drift=max(abs(float(later[n]['motor_position'])-selected[n]) for n in ALL_JOINTS)
        if drift > 0.008:
            raise RuntimeError(f'姿态未稳定：{drift:.6f} rad')
        d=load()
        d['joint_names']=list(ALL_JOINTS)
        d['beats'][str(index)]={'label':LABELS[index-1], 'positions_rad':selected,
            'captured_at':datetime.now().isoformat(), 'max_drift_rad':drift,
            'clearance_approved':False}
        save(d)
        LOGS.mkdir(parents=True,exist_ok=True)
        stamp=datetime.now().strftime('%Y%m%d_%H%M%S')
        try:
            (LOGS/f'g2_v3_5_capture_beat_{index:02d}_{stamp}.json').write_text(
                json.dumps({'beat':index,'joint_count':len(selected),'positions_rad':selected,
                    'max_drift_rad':drift},ensure_ascii=False,indent=2),encoding='utf-8')
        except OSError as exc:
            print(f'【日志警告】主节拍数据已保存，但单次日志保存失败：{exc}')
        print(f'【采集完成】{len(selected)}/22个关节读取成功。')
        print(f'【保存成功】第{index:02d}拍关节数据已保存：{DATA}')
        print('【本次记录结束】可以继续采集下一拍。')
    with_gdk_session(read_only)

def main():
    if len(sys.argv)==3 and sys.argv[1]=='--capture-beat':
        index=int(sys.argv[2])
        if not 1<=index<=10: raise ValueError('节拍编号无效')
        capture(index)
        return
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
