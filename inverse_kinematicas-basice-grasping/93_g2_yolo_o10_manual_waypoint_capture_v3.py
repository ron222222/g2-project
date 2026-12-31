#!/usr/bin/python3.10
"""G2 product-vision O10: revised targets + manually taught waypoints.
Read-only GDK. No motion calls, no automatic homing, no safety-gate bypass.
"""
from __future__ import annotations
import json,math,time,hashlib,sys,importlib
from pathlib import Path
from datetime import datetime,timezone
ROOT=Path(__file__).resolve().parent
POSE_DIR=ROOT/'reports'/'04_o10'/'product_prepare'
REPORT_DIR=ROOT/'reports'/'05_integration'
LABELS=('PRODUCT_PREPARE','PRODUCT_GRASP','PRODUCT_RELEASE')
ARM=[f'idx{i}_arm_r_joint{i-60}' for i in range(61,68)]
HAND=['idx71_hand_r_thumb_roll_joint','idx72_hand_r_thumb_abad_joint','idx73_hand_r_thumb_mcp_joint',
'idx76_hand_r_index_abad_joint','idx77_hand_r_index_pip_joint','idx79_hand_r_middle_pip_joint',
'idx81_hand_r_ring_abad_joint','idx82_hand_r_ring_pip_joint','idx84_hand_r_pinky_abad_joint',
'idx85_hand_r_pinky_pip_joint']
PINKY_LIMIT=0.1850049007113989
BLOCKERS=['O10_PRODUCT_PREPARE_TARGET_NOT_VERIFIED','O10_GRASP_RELEASE_NOT_VERIFIED',
'O10_TOOL_TCP_AND_APPROACH_CLEARANCE_NOT_VERIFIED','90_TO_93_LIVE_DATA_HANDOFF_NOT_VALIDATED',
'GDK_RIGHT_ARM_MOTION_PATH_NOT_VALIDATED','O10_PINKY_ABAD_CURRENT_LIMIT_NOT_RESOLVED']
TARGETS={'PRODUCT_PREPARE': {'right_arm': [0.02393184799048137,
                                   -1.0649368505728587,
                                   -0.39872091502916773,
                                   -1.4097604617896504,
                                   -0.0006881341940655743,
                                   -0.008583820930710698,
                                   0.18861408319970158],
                     'right_o10': [-0.02747314453125,
                                   -1.50466796875,
                                   0.36004492333534327,
                                   -0.14542968750000002,
                                   0.32473911364535446,
                                   0.30329710586435044,
                                   0.08815429687500001,
                                   0.33187101905645494,
                                   0.10710693359375,
                                   0.2508220826664109]},
 'PRODUCT_GRASP': {'right_arm': [0.04300863680045059,
                                 -1.425824056931666,
                                 -0.6166052691377122,
                                 -1.2349536437879085,
                                 0.26089250155314475,
                                 -0.004161402256136016,
                                 0.4145826359026524],
                   'right_o10': [0.42427246093750004,
                                 -1.6288598632812499,
                                 0.5582647739758252,
                                 -0.14906250000000001,
                                 0.7027160236521144,
                                 0.7974583448949857,
                                 0.08815429687500001,
                                 0.7837424478185616,
                                 0.17,
                                 0.7493720674555754]},
 'PRODUCT_RELEASE': {'right_arm': [0.044470063093388384,
                                   -1.4257602908683153,
                                   -0.6163692997493257,
                                   -1.2348850940214497,
                                   0.26086242114863234,
                                   -0.0041745849035319076,
                                   0.4145164829811749],
                     'right_o10': [0.4209033203125001,
                                   -1.6288598632812499,
                                   0.26167300581161806,
                                   -0.14835937500000002,
                                   0.5936131715398643,
                                   0.6949797614146718,
                                   0.08869384765625,
                                   0.6818512651268064,
                                   0.17,
                                   0.631948137634201]}}

def get(o,k): return o[k] if isinstance(o,dict) else getattr(o,k)
def num(v):
    if isinstance(v,bool): raise ValueError('boolean joint value')
    x=float(v)
    if not math.isfinite(x): raise ValueError('nonfinite joint value')
    return x

def write_json(folder,name,data):
    folder.mkdir(parents=True,exist_ok=True)
    path=folder/name
    with path.open('x',encoding='utf-8') as f: json.dump(data,f,ensure_ascii=False,indent=2)
    if json.loads(path.read_text(encoding='utf-8'))!=data: raise RuntimeError('Readback mismatch')
    print('SAVED AND READ BACK:',path)
    return path

def timestamp(): return datetime.now(timezone.utc).strftime('%Y%m%d_%H%M%S_%f')

def export_revisions():
    paths=[]
    for label in LABELS:
        old=list(POSE_DIR.glob('92_g2_arm_o10_'+label.lower()+'_20261230_*.json'))
        # Use recorded source file only for audit; target vectors below are from v2 audit.
        provenance=[{'filename':p.name,'sha256':hashlib.sha256(p.read_bytes()).hexdigest()} for p in old]
        data={'label':label,'kind':'REVISED_CANDIDATE_TARGET',
              'source':'93 v2 target audit 20261230_085024_125922',
              'source_files_found':provenance,'right_arm_joint_names':ARM,
              'right_arm_position_rad':TARGETS[label]['right_arm'],
              'right_o10_joint_names':HAND,
              'right_o10_position_rad':TARGETS[label]['right_o10'],
              'revision':{'joint':'idx84_hand_r_pinky_abad_joint','new_target_rad':0.170,
                          'applies':label in ('PRODUCT_GRASP','PRODUCT_RELEASE')},
              'approved_for_motion':False,'hardware_reproduced':False,
              'requires_path_validation':True,'blockers':BLOCKERS}
        paths.append(str(write_json(POSE_DIR,'93_'+label.lower()+'_candidate_revised_'+timestamp()+'.json',data)))
    return paths

def acquire():
    gdk=importlib.import_module('agibot_gdk')
    if int(gdk.gdk_init())!=0: raise RuntimeError('GDK initialization failed')
    try:
        robot=gdk.Robot()
        raw=robot.get_joint_states(); armstates={str(get(j,'name')).strip():j for j in get(raw,'states')}
        if any(n not in armstates for n in ARM): raise ValueError('Missing right-arm joints')
        arm=[]
        for n in ARM:
            j=armstates[n]
            arm.append({'name':n,'position_rad':num(get(j,'motor_position')),
                        'velocity_rad_s':num(get(j,'motor_velocity')),
                        'error_code':int(get(j,'error_code'))})
        right=get(robot.get_end_state(),'right_end_state')
        names=[str(n).strip() for n in get(right,'names')]
        states=list(get(right,'end_states'))
        if names!=HAND or len(states)!=10: raise ValueError('O10 joint order mismatch')
        hand=[]
        for n,j in zip(names,states):
            hand.append({'name':n,'position_rad':num(get(j,'position')),
                         'velocity_rad_s':num(get(j,'velocity')),
                         'enabled':bool(get(j,'enable')),'error_code':int(get(j,'err_code'))})
        if any(j['error_code']!=0 for j in arm+hand): raise ValueError('Joint error detected')
        if any(not j['enabled'] for j in hand): raise ValueError('O10 not enabled')
        if any(abs(j['velocity_rad_s'])>0.05 for j in arm+hand): raise ValueError('Arm or hand still moving')
        return {'arm':arm,'hand':hand,'captured_at_utc':datetime.now(timezone.utc).isoformat(),
                'pinky_current_over_v4_limit':hand[8]['position_rad']>PINKY_LIMIT}
    finally:
        gdk.gdk_release()

def capture_waypoint(number):
    print('Ensure manual teaching finished, robot stopped, exclusive control confirmed.')
    if input('Type READ to sample without movement: ').strip()!='READ': return
    first=acquire(); time.sleep(.30); second=acquire()
    d=max(abs(a['position_rad']-b['position_rad']) for group in ('arm','hand')
          for a,b in zip(first[group],second[group]))
    if d>0.010: raise ValueError('Pose not stationary, max difference %.6f rad'%d)
    print('Right arm:',[(j['name'],round(j['position_rad'],6)) for j in second['arm']])
    print('Right hand:',[(j['name'],round(j['position_rad'],6)) for j in second['hand']])
    if second['pinky_current_over_v4_limit']:
        print('WARNING: current pinky ABAD exceeds v4 limit; recording only, no motion approval.')
    note=input('Observed clearance / nearby objects: ').strip()
    if input('Type SAVE to record waypoint: ').strip()!='SAVE': return
    data={'label':'WAYPOINT_%02d'%number,'kind':'MANUAL_TEACH_READ_ONLY',
          'position':second,'two_sample_max_delta_rad':d,'operator_note':note,
          'approved_for_motion':False,'path_to_next_verified':False,'blockers':BLOCKERS}
    write_json(POSE_DIR,'93_waypoint_%02d_'%number+timestamp()+'.json',data)

def main():
    print('93 v3 | REVISED TARGETS + MANUAL WAYPOINT CAPTURE | NO MOTION COMMANDS')
    count=0
    while True:
        print('1 EXPORT 3 REVISED TARGETS | 2 CAPTURE NEXT WAYPOINT | 3 VIEW TARGETS | 0 EXIT')
        choice=input('Choice: ').strip()
        try:
            if choice=='0': print('EXIT WITHOUT MOTION');return
            if choice=='1': export_revisions()
            elif choice=='2':
                count+=1;capture_waypoint(count)
            elif choice=='3':
                for label in LABELS:
                    print(label,'ARM:',TARGETS[label]['right_arm'])
                    print(label,'O10:',TARGETS[label]['right_o10'])
            else: print('Invalid choice')
        except Exception as e: print('BLOCKED:',type(e).__name__,str(e))
if __name__=='__main__':
    try:main()
    except (KeyboardInterrupt,EOFError):print('\nEXIT WITHOUT MOTION')
