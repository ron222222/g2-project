#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""G2 12 fixed poses: read-only teaching; GDK 4.1.5 runtime from verified V3.3.7."""
import os,sys,json,time,math,tempfile
from pathlib import Path
from datetime import datetime
from typing import Sequence,Tuple,List,Dict,Any
WAIST_JOINTS = [f"idx0{i}_body_joint{i}" for i in range(1, 6)]
HEAD_JOINTS = ["idx11_head_joint1", "idx12_head_joint2", "idx13_head_joint3"]
LEFT_ARM_JOINTS = [f"idx2{i}_arm_l_joint{i}" for i in range(1, 8)]
RIGHT_ARM_JOINTS = [f"idx6{i}_arm_r_joint{i}" for i in range(1, 8)]
ARM_JOINTS = LEFT_ARM_JOINTS + RIGHT_ARM_JOINTS
ALL_JOINTS = WAIST_JOINTS + HEAD_JOINTS + ARM_JOINTS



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

POSES = [
 ('P01','初始姿态：身体正面，双臂放置在腰间'),
 ('P02','双臂上举欢迎：双臂向两侧抬起'),
 ('P03','向左挥手：双臂整体向左摆动'),
 ('P04','向右挥手：双臂整体向右摆动'),
 ('P05','正面抱拳：双手在胸前合拢'),
 ('P06','左转抱拳：腰部左转，双手保持抱拳'),
 ('P07','左侧前摆：左转，双手向前伸出'),
 ('P08','右转抱拳：腰部右转，双手保持抱拳'),
 ('P09','右侧前摆：右转，双手向前伸出'),
 ('P10','正面前摆：身体正面，双手向前伸出'),
 ('P11','双臂举过头顶：准备比心'),
 ('P12','头顶比心：双臂形成心形'),
]
ROOT=Path(__file__).resolve().parent
DATA=ROOT/'reports'/'dance_keyframes'/'g2_v3_6_fixed_poses.json'
LOG_DIR=ROOT/'reports'/'runtime_logs'

def load():
    if not DATA.exists():return {'schema':2,'version':'3.6','joint_names':list(ALL_JOINTS),'poses':{}}
    d=json.loads(DATA.read_text(encoding='utf-8'))
    if d.get('schema')!=2 or d.get('joint_names')!=list(ALL_JOINTS):
        raise RuntimeError('姿态文件格式或关节顺序不匹配，拒绝覆盖')
    return d

def atomic_save(d):
    DATA.parent.mkdir(parents=True,exist_ok=True)
    fd,tmp=tempfile.mkstemp(dir=str(DATA.parent),prefix='.poses_',suffix='.tmp')
    try:
        with os.fdopen(fd,'w',encoding='utf-8') as f:
            json.dump(d,f,ensure_ascii=False,indent=2)
            f.flush();os.fsync(f.fileno())
        os.replace(tmp,DATA)
    finally:
        if os.path.exists(tmp):os.unlink(tmp)

def capture(index):
    if not 1<=index<=12:raise ValueError('姿态编号必须为1至12')
    code,desc=POSES[index-1]
    if os.environ.get('G2_DANCE_V3_RUNTIME_READY')!='1':
        print(f'【准备采集】{code} {desc}')
        print('请使用官方拖拽示教模式调整姿态，确认手臂与身体、头部无接触。')
        input('姿态稳定后按回车【开始采集】；Ctrl+C取消：')
        ensure_gdk_runtime(['--capture-pose',str(index)])
    print(f'【开始采集】{code}，正在读取22个关节……')
    def read(gdk):
        robot=gdk.Robot()
        time.sleep(1.0)
        raw=robot.get_joint_states()
        states={x.get('name'):x for x in raw.get('states',[])}
        limits=robot.get_joint_limits()
        positions={}
        for name in ALL_JOINTS:
            if name not in states or name not in limits:raise RuntimeError('缺少关节：'+name)
            state=states[name]
            pos=float(state['motor_position']);vel=float(state.get('motor_velocity',0))
            if not math.isfinite(pos) or not math.isfinite(vel) or int(state.get('error_code',0))!=0:
                raise RuntimeError('关节反馈异常：'+name)
            if not float(limits[name]['min'])<=pos<=float(limits[name]['max']):
                raise RuntimeError('关节物理限位异常：'+name)
            positions[name]=pos
        time.sleep(0.35)
        second={x.get('name'):x for x in robot.get_joint_states().get('states',[])}
        if any(n not in second for n in ALL_JOINTS):raise RuntimeError('第二次采样缺少关节')
        drift=max(abs(float(second[n]['motor_position'])-positions[n]) for n in ALL_JOINTS)
        if drift>0.008:raise RuntimeError(f'姿态未稳定：{drift:.6f}rad')
        d=load()
        d['poses'][code]={'description':desc,'positions_rad':positions,
           'captured_at':datetime.now().isoformat(),'max_drift_rad':drift,
           'collision_clearance_verified':False}
        atomic_save(d)
        LOG_DIR.mkdir(parents=True,exist_ok=True)
        stamp=datetime.now().strftime('%Y%m%d_%H%M%S')
        try:
            (LOG_DIR/f'g2_v3_6_pose_{code}_{stamp}.json').write_text(
                json.dumps({'pose':code,'positions_rad':positions,'drift_rad':drift},ensure_ascii=False,indent=2),encoding='utf-8')
        except OSError as e:print(f'【日志警告】主数据已保存，但单次日志保存失败：{e}')
        print(f'【采集完成】{code}，22/22个关节读取成功，最大漂移{drift:.6f}rad')
        print(f'【保存成功】{DATA}')
        print('【本次采集结束】')
    with_gdk_session(read)

def main():
    if len(sys.argv)==3 and sys.argv[1]=='--capture-pose':
        capture(int(sys.argv[2]));return
    print('===== G2 V3.6 固定姿态示教采集（只读）=====')
    print('0 = 查看12个固定姿态\n1 = 采集或覆盖指定姿态\n2 = 检查采集进度\nQ = 退出')
    choice=input('请选择 [0]：').strip().upper() or '0'
    if choice=='Q':return
    if choice=='0':
        d=load()
        for code,desc in POSES:
            print(code,desc,'【已采集】' if code in d['poses'] else '【未采集】')
    elif choice=='1':
        raw=input('请输入姿态编号（1-12）：').strip().upper().removeprefix('P')
        capture(int(raw))
    elif choice=='2':
        d=load();missing=[code for code,_ in POSES if code not in d['poses']]
        print('【检查完成】已采集',12-len(missing),'个；未采集：',','.join(missing) or '无')
        print('注意：采集完成不代表姿态间运动路径已通过碰撞验证；本程序无回放功能。')
    else:raise ValueError('无效菜单')

if __name__=='__main__':
    try:main()
    except KeyboardInterrupt:print('【已取消】本次未保存')
    except Exception as e:
        print(f'【采集失败】{type(e).__name__}: {e}；未覆盖已有姿态',file=sys.stderr)
        sys.exit(1)
