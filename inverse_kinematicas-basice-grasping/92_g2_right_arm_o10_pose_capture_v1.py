#!/usr/bin/python3.10
"""G2 product vision: capture right arm + right O10 poses, READ ONLY.
Use OmniHand-ToolBox only under an independently confirmed, exclusive control arrangement.
No arm/hand command, automatic home, or control-mode switching is present.
"""
from __future__ import annotations
import json, math, os, sys, time, hashlib, importlib
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parent
REPORTS = ROOT / 'reports' / '04_o10' / 'product_prepare'
LABELS = ('PRODUCT_PREPARE', 'PRODUCT_GRASP', 'PRODUCT_RELEASE')
ARM = tuple(f'idx{i}_arm_r_joint{i-60}' for i in range(61,68))
HAND = ('idx71_hand_r_thumb_roll_joint','idx72_hand_r_thumb_abad_joint',
        'idx73_hand_r_thumb_mcp_joint','idx76_hand_r_index_abad_joint',
        'idx77_hand_r_index_pip_joint','idx79_hand_r_middle_pip_joint',
        'idx81_hand_r_ring_abad_joint','idx82_hand_r_ring_pip_joint',
        'idx84_hand_r_pinky_abad_joint','idx85_hand_r_pinky_pip_joint')
BLOCKERS = ('O10_PRODUCT_PREPARE_TARGET_NOT_VERIFIED','O10_GRASP_RELEASE_NOT_VERIFIED',
            'O10_TOOL_TCP_AND_APPROACH_CLEARANCE_NOT_VERIFIED','90_TO_93_LIVE_DATA_HANDOFF_NOT_VALIDATED')
ENV = Path.home()/'.cache/agibot/app/env.sh'
BOOT = 'G2_POSE_CAPTURE_ENV_READY'

def bootstrap():
    if os.environ.get(BOOT)=='1': return
    if not ENV.is_file(): raise RuntimeError(f'Missing official GDK env.sh: {ENV}')
    script = 'f="$1"; shift; source "$f" && export '+BOOT+'=1 && exec "$@"'
    os.execv('/bin/bash',['/bin/bash','-lc',script,'pose-capture',str(ENV),'/usr/bin/python3.10',str(Path(__file__).resolve()),*sys.argv[1:]])

def field(obj, name):
    return obj[name] if isinstance(obj,dict) else getattr(obj,name)

def number(v, label):
    if isinstance(v,bool): raise ValueError(f'{label}: boolean is not numeric')
    x=float(v)
    if not math.isfinite(x): raise ValueError(f'{label}: nonfinite')
    return x

def read_arm(robot):
    raw=robot.get_joint_states()
    states=list(field(raw,'states'))
    mapping={}
    for state in states:
        name=str(field(state,'name')).strip()
        if name in ARM:
            if name in mapping: raise ValueError(f'Duplicate arm joint: {name}')
            entry={'name':name,'position_rad':number(field(state,'motor_position'),name+'.motor_position'),
                   'velocity_rad_s':number(field(state,'motor_velocity'),name+'.motor_velocity'),
                   'error_code':int(field(state,'error_code')),
                   'readout_field':'motor_position'}
            mapping[name]=entry
    if set(mapping)!=set(ARM): raise ValueError(f'Right arm joints missing: {sorted(set(ARM)-set(mapping))}')
    return {'timestamp_ns':int(field(raw,'timestamp')),'joints':[mapping[n] for n in ARM]}

def read_hand(robot):
    raw=robot.get_end_state()
    right=field(raw,'right_end_state')
    names=list(field(right,'names'))
    states=list(field(right,'end_states'))
    if len(names)!=10 or len(states)!=10 or tuple(str(n).strip() for n in names)!=HAND:
        raise ValueError('Right O10 ten-joint names/order mismatch')
    if field(right,'controlled') is not True: raise ValueError('Right O10 not controlled')
    entries=[]
    for n,s in zip(names,states):
        name=str(n).strip()
        entries.append({'name':name,'raw_name':str(n),'position_rad':number(field(s,'position'),name+'.position'),
                        'velocity_rad_s':number(field(s,'velocity'),name+'.velocity'),
                        'enabled':bool(field(s,'enable')),'error_code':int(field(s,'err_code'))})
    return {'joints':entries}

def snapshot(robot):
    started=time.time_ns()
    arm=read_arm(robot)
    hand=read_hand(robot)
    finished=time.time_ns()
    errors=[j['name'] for j in arm['joints']+hand['joints'] if j['error_code']!=0]
    disabled=[j['name'] for j in hand['joints'] if not j['enabled']]
    moving=[j['name'] for j in arm['joints']+hand['joints'] if abs(j['velocity_rad_s'])>0.05]
    if errors or disabled or moving: raise ValueError(f'Unsafe/unsettled: errors={errors}, disabled={disabled}, moving={moving}')
    if arm['timestamp_ns']<=0: raise ValueError('Arm source timestamp unavailable')
    return {'capture_started_ns':started,'capture_finished_ns':finished,
            'capture_window_ms':(finished-started)/1e6,'right_arm':arm,'right_o10':hand}

def stable_pair(robot):
    first=snapshot(robot)
    time.sleep(0.30)
    second=snapshot(robot)
    deltas=[]
    for group in ('right_arm','right_o10'):
        a=first[group]['joints']; b=second[group]['joints']
        deltas.extend(abs(x['position_rad']-y['position_rad']) for x,y in zip(a,b))
    maximum=max(deltas)
    if maximum>0.010: raise ValueError(f'Pose not stationary across reads: max delta {maximum:.6f} rad')
    second['two_sample_max_delta_rad']=maximum
    return second

def save(label, data, observation):
    REPORTS.mkdir(parents=True,exist_ok=True)
    stamp=datetime.now(timezone.utc).strftime('%Y%m%d_%H%M%S_%f')
    path=REPORTS/f'92_g2_arm_o10_{label.lower()}_{stamp}.json'
    document={'program':'92_g2_right_arm_o10_pose_capture_v1','label':label,
              'captured_at_utc':datetime.now(timezone.utc).isoformat(),
              'verification':'READ_ONLY_HARDWARE_CAPTURE_CANDIDATE',
              'approved_for_motion':False,'operator_observation':observation,
              'toolbox_control_source':'UNVERIFIED_EXTERNAL_CONTROLLER',
              'blockers':BLOCKERS,'pose':data}
    encoded=json.dumps(document,ensure_ascii=False,indent=2)
    with path.open('x',encoding='utf-8') as f: f.write(encoded+'\n')
    reread=json.loads(path.read_text(encoding='utf-8'))
    if reread['label']!=label or reread['pose']!=data: raise RuntimeError('Report readback mismatch')
    print('SAVED AND READ BACK:',path)
    print('SHA256:',hashlib.sha256(path.read_bytes()).hexdigest())
    return path

def main():
    print('G2 RIGHT ARM + O10 READ-ONLY POSE CAPTURE; NO ROBOT MOTION')
    print('Do not run concurrent motion controllers. Confirm hand and arm are stationary.')
    bootstrap()
    gdk=importlib.import_module('agibot_gdk')
    if int(gdk.gdk_init())!=0: raise RuntimeError('gdk_init failed')
    try:
        robot=gdk.Robot()
        completed=set()
        while True:
            print('\n1 PRODUCT_PREPARE | 2 PRODUCT_GRASP | 3 PRODUCT_RELEASE | 0 EXIT')
            selection=input('Select: ').strip()
            if selection=='0': break
            if selection not in ('1','2','3'): print('Invalid selection'); continue
            label=LABELS[int(selection)-1]
            if label in completed:
                print('Already captured in this session; no overwrite.'); continue
            if input('Arm and hand stationary, exclusive control confirmed? Type READ: ').strip()!='READ':
                print('Cancelled'); continue
            try:
                data=stable_pair(robot)
                print('Captured right arm:',[(j['name'],round(j['position_rad'],5)) for j in data['right_arm']['joints']])
                print('Captured right O10:',[(j['name'],round(j['position_rad'],5)) for j in data['right_o10']['joints']])
                observation=input('Operator observation (e.g. clearance/no contact): ').strip()
                if input('Save this candidate pose? Type SAVE: ').strip()!='SAVE':
                    print('Not saved'); continue
                save(label,data,observation)
                completed.add(label)
            except Exception as exc:
                print('CAPTURE BLOCKED:',type(exc).__name__,str(exc))
                print('No motion commands sent. Review status before trying again.')
    finally:
        result=gdk.gdk_release()
        print('GDK released:',result)
        print('EXIT WITHOUT MOTION')
if __name__=='__main__':
    try: main()
    except (KeyboardInterrupt,EOFError): print('\nEXIT WITHOUT MOTION')
    except Exception as exc: print('BLOCKED:',type(exc).__name__,str(exc)); sys.exit(1)
