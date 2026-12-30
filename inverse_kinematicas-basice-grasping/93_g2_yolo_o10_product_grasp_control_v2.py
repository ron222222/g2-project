#!/usr/bin/python3.10
"""G2 right-arm + O10 product grasp: evidence-gated control baseline.
Real hardware READ ONLY; all motion remains disabled until the actual verified
arm API, collision clearance, joint limit discrepancy, and O10 contract are resolved.
Does not fake success or send any motor commands.
"""
from __future__ import annotations
import json, math, time, os, sys, importlib, hashlib
from pathlib import Path
from datetime import datetime, timezone
ROOT=Path(__file__).resolve().parent
OUT=ROOT/'reports'/'05_integration'
POSE_DIR = ROOT / 'reports' / '04_o10' / 'product_prepare'
FILES={
'PRODUCT_PREPARE':'92_g2_arm_o10_product_prepare_20261230_032718_777096.json',
'PRODUCT_GRASP':'92_g2_arm_o10_product_grasp_20261230_033641_132308.json',
'PRODUCT_RELEASE':'92_g2_arm_o10_product_release_20261230_033850_324826.json'}
ARM=[f'idx{i}_arm_r_joint{i-60}' for i in range(61,68)]
HAND=['idx71_hand_r_thumb_roll_joint','idx72_hand_r_thumb_abad_joint','idx73_hand_r_thumb_mcp_joint',
'idx76_hand_r_index_abad_joint','idx77_hand_r_index_pip_joint','idx79_hand_r_middle_pip_joint',
'idx81_hand_r_ring_abad_joint','idx82_hand_r_ring_pip_joint','idx84_hand_r_pinky_abad_joint',
'idx85_hand_r_pinky_pip_joint']
# Exact SDK envelope as used in the attached v4, not relaxed for recorded samples.
LIMITS=[(-.029670597283903602,1.1213740444063567),(-1.642354826126664,.04537856055185257),
(0,.8415977653116657),(-.16406094968746698,0),(0,1.4835298641951802),
(0,1.4835298641951802),(0,.16929693744344995),(0,1.4835298641951802),
(0,.1850049007113989),(0,1.4835298641951802)]
BLOCKERS=['O10_PRODUCT_PREPARE_TARGET_NOT_VERIFIED','O10_GRASP_RELEASE_NOT_VERIFIED',
'O10_TOOL_TCP_AND_APPROACH_CLEARANCE_NOT_VERIFIED','90_TO_93_LIVE_DATA_HANDOFF_NOT_VALIDATED',
'GDK_RIGHT_ARM_MOTION_BINDING_NOT_VERIFIED','O10_PINKY_ABAD_LIMIT_CONFLICT']
STAGES=['VISION_TARGET','PRODUCT_PREPARE','APPROACH','PRODUCT_GRASP','GRASP_CHECK',
'LIFT','TRANSFER','PRODUCT_RELEASE','RETRACT']

def field(o,n): return o[n] if isinstance(o,dict) else getattr(o,n)
def numeric(v):
    if isinstance(v,bool): raise ValueError('boolean joint value')
    x=float(v)
    if not math.isfinite(x): raise ValueError('nonfinite joint value')
    return x

def load_targets():
    result={}; source={}
    for label,filename in FILES.items():
        p = POSE_DIR / filename
        if not p.is_file(): raise FileNotFoundError(f'{label}: required capture file not found: {p}')
        data=json.loads(p.read_text(encoding='utf-8'))
        if data.get('label')!=label or data.get('approved_for_motion') is not False:
            raise ValueError(f'{label}: invalid label or approval flag')
        result[label]={}
        for group,expected in [('right_arm',ARM),('right_o10',HAND)]:
            entries=data['pose'][group]['joints']
            names=[str(j['name']).strip() for j in entries]
            if names!=expected: raise ValueError(f'{label}: {group} name/order mismatch')
            if any(int(j.get('error_code',-1))!=0 for j in entries): raise ValueError('Captured joint error')
            result[label][group]=[numeric(j['position_rad']) for j in entries]
        source[label]={'file':filename,'sha256':hashlib.sha256(p.read_bytes()).hexdigest()}
    return result,source

def inspect_limits(targets):
    findings=[]
    for label,groups in targets.items():
        for i,(value,(lo,hi)) in enumerate(zip(groups['right_o10'],LIMITS)):
            if not lo<=value<=hi:
                findings.append({'pose':label,'joint':HAND[i],'value_rad':value,
                                 'min_rad':lo,'max_rad':hi,'reason':'OUTSIDE_V4_SDK_LIMIT'})
    return findings

def read_live():
    # GDK initialization follows official 4.1.5 Python binding. No control calls.
    gdk=importlib.import_module('agibot_gdk')
    if int(gdk.gdk_init())!=0: raise RuntimeError('gdk_init failed')
    try:
        robot=gdk.Robot()
        armraw=robot.get_joint_states(); handraw=robot.get_end_state()
        armstates={str(field(j,'name')).strip():j for j in field(armraw,'states')}
        arm=[]
        for n in ARM:
            j=armstates[n]
            arm.append({'name':n,'position_rad':numeric(field(j,'motor_position')),
                        'velocity_rad_s':numeric(field(j,'motor_velocity')),
                        'error_code':int(field(j,'error_code'))})
        right=field(handraw,'right_end_state')
        names=[str(n).strip() for n in field(right,'names')]
        states=list(field(right,'end_states'))
        if names!=HAND or len(states)!=10: raise ValueError('O10 order mismatch')
        hand=[]
        for n,j in zip(names,states):
            hand.append({'name':n,'position_rad':numeric(field(j,'position')),
                         'velocity_rad_s':numeric(field(j,'velocity')),
                         'enabled':bool(field(j,'enable')),'error_code':int(field(j,'err_code'))})
        return {'arm':arm,'hand':hand,'timestamp_utc':datetime.now(timezone.utc).isoformat()}
    finally:
        gdk.gdk_release()

def save_report(payload):
    OUT.mkdir(parents=True,exist_ok=True)
    name='93_g2_yolo_o10_product_grasp_control_v2_'+datetime.now(timezone.utc).strftime('%Y%m%d_%H%M%S_%f')+'.json'
    path=OUT/name
    with path.open('x',encoding='utf-8') as f: json.dump(payload,f,ensure_ascii=False,indent=2)
    if json.loads(path.read_text(encoding='utf-8'))!=payload: raise RuntimeError('Report readback failed')
    print('REPORT SAVED AND READ BACK:',path)

def main():
    print('93 PRODUCT GRASP CONTROL v2 | READ-ONLY HARDWARE + TARGET SAFETY')
    print('NO REAL MOTION: arm trajectory/limit contract not approved')
    targets,source=load_targets()
    findings=inspect_limits(targets)
    while True:
        print('1 TARGET & LIMIT AUDIT | 2 LIVE GDK READBACK | 3 GRASP STAGE AUDIT | 0 EXIT')
        choice=input('Choice: ').strip()
        if choice=='0': print('EXIT WITHOUT MOTION');return
        payload={'program':'93_g2_yolo_o10_product_grasp_control_v2',
                 'generated_utc':datetime.now(timezone.utc).isoformat(),
                 'mode':'READ_ONLY','status':'HARD_BLOCKED_FOR_MOTION',
                 'motion_commands_sent':0,'may_issue_motion':False,
                 'source':source,'limit_conflicts':findings,'blockers':BLOCKERS}
        if choice=='1':
            payload['target_joint_positions_rad']=targets
            print('Target poses:',list(targets),'Limit conflicts:',len(findings))
            for f in findings: print('HARD_BLOCK',f)
        elif choice=='2':
            try:
                live=read_live()
                payload['live']=live
                payload['errors']=[j['name'] for j in live['arm']+live['hand'] if j['error_code']!=0]
                payload['target_error_rad']={label:{'right_arm':[round(t-j['position_rad'],8) for t,j in zip(groups['right_arm'],live['arm'])],
                   'right_o10':[round(t-j['position_rad'],8) for t,j in zip(groups['right_o10'],live['hand'])]}
                   for label,groups in targets.items()}
                print('READ ONLY SUCCESS; 7 arm + 10 O10 joints. Motion still blocked.')
            except Exception as exc:
                payload['read_error']=f'{type(exc).__name__}: {exc}'
                print('READ BLOCKED:',payload['read_error'])
        elif choice=='3':
            payload['stages']=[{'name':s,'motion_authorized':False} for s in STAGES]
            print('Stages:',', '.join(STAGES))
            print('No trajectory, TCP, product contact force or GDK arm motion approved.')
        else:
            print('Invalid choice');continue
        save_report(payload)
if __name__=='__main__':
    try:main()
    except (KeyboardInterrupt,EOFError): print('\nEXIT WITHOUT MOTION')
    except Exception as exc: print('BLOCKED:',type(exc).__name__,str(exc));sys.exit(1)
