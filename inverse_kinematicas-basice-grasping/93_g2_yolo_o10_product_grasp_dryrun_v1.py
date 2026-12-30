#!/usr/bin/env python3
"""G2 product vision + right O10: three-pose grasp sequence planner.
DRY RUN ONLY. Does not import GDK, actuate robot, or assume trajectory clearance.
"""
import json,math,hashlib
from pathlib import Path
from datetime import datetime,timezone
ROOT=Path(__file__).resolve().parent
REPORT_DIR=ROOT/'reports'/'05_integration'
LABELS=('PRODUCT_PREPARE','PRODUCT_GRASP','PRODUCT_RELEASE')
BLOCKERS=('O10_PRODUCT_PREPARE_TARGET_NOT_VERIFIED','O10_GRASP_RELEASE_NOT_VERIFIED',
          'O10_TOOL_TCP_AND_APPROACH_CLEARANCE_NOT_VERIFIED','90_TO_93_LIVE_DATA_HANDOFF_NOT_VALIDATED')
TARGETS={'PRODUCT_GRASP': {'right_arm': {'idx61_arm_r_joint1': 0.04300863680045059,
                                 'idx62_arm_r_joint2': -1.425824056931666,
                                 'idx63_arm_r_joint3': -0.6166052691377122,
                                 'idx64_arm_r_joint4': -1.2349536437879085,
                                 'idx65_arm_r_joint5': 0.26089250155314475,
                                 'idx66_arm_r_joint6': -0.004161402256136016,
                                 'idx67_arm_r_joint7': 0.4145826359026524},
                   'right_o10': {'idx71_hand_r_thumb_roll_joint': 0.42427246093750004,
                                 'idx72_hand_r_thumb_abad_joint': -1.6288598632812499,
                                 'idx73_hand_r_thumb_mcp_joint': 0.5582647739758252,
                                 'idx76_hand_r_index_abad_joint': -0.14906250000000001,
                                 'idx77_hand_r_index_pip_joint': 0.7027160236521144,
                                 'idx79_hand_r_middle_pip_joint': 0.7974583448949857,
                                 'idx81_hand_r_ring_abad_joint': 0.08815429687500001,
                                 'idx82_hand_r_ring_pip_joint': 0.7837424478185616,
                                 'idx84_hand_r_pinky_abad_joint': 0.18568603515625,
                                 'idx85_hand_r_pinky_pip_joint': 0.7493720674555754}},
 'PRODUCT_PREPARE': {'right_arm': {'idx61_arm_r_joint1': 0.02393184799048137,
                                   'idx62_arm_r_joint2': -1.0649368505728587,
                                   'idx63_arm_r_joint3': -0.39872091502916773,
                                   'idx64_arm_r_joint4': -1.4097604617896504,
                                   'idx65_arm_r_joint5': -0.0006881341940655743,
                                   'idx66_arm_r_joint6': -0.008583820930710698,
                                   'idx67_arm_r_joint7': 0.18861408319970158},
                     'right_o10': {'idx71_hand_r_thumb_roll_joint': -0.02747314453125,
                                   'idx72_hand_r_thumb_abad_joint': -1.50466796875,
                                   'idx73_hand_r_thumb_mcp_joint': 0.36004492333534327,
                                   'idx76_hand_r_index_abad_joint': -0.14542968750000002,
                                   'idx77_hand_r_index_pip_joint': 0.32473911364535446,
                                   'idx79_hand_r_middle_pip_joint': 0.30329710586435044,
                                   'idx81_hand_r_ring_abad_joint': 0.08815429687500001,
                                   'idx82_hand_r_ring_pip_joint': 0.33187101905645494,
                                   'idx84_hand_r_pinky_abad_joint': 0.10710693359375,
                                   'idx85_hand_r_pinky_pip_joint': 0.2508220826664109}},
 'PRODUCT_RELEASE': {'right_arm': {'idx61_arm_r_joint1': 0.044470063093388384,
                                   'idx62_arm_r_joint2': -1.4257602908683153,
                                   'idx63_arm_r_joint3': -0.6163692997493257,
                                   'idx64_arm_r_joint4': -1.2348850940214497,
                                   'idx65_arm_r_joint5': 0.26086242114863234,
                                   'idx66_arm_r_joint6': -0.0041745849035319076,
                                   'idx67_arm_r_joint7': 0.4145164829811749},
                     'right_o10': {'idx71_hand_r_thumb_roll_joint': 0.4209033203125001,
                                   'idx72_hand_r_thumb_abad_joint': -1.6288598632812499,
                                   'idx73_hand_r_thumb_mcp_joint': 0.26167300581161806,
                                   'idx76_hand_r_index_abad_joint': -0.14835937500000002,
                                   'idx77_hand_r_index_pip_joint': 0.5936131715398643,
                                   'idx79_hand_r_middle_pip_joint': 0.6949797614146718,
                                   'idx81_hand_r_ring_abad_joint': 0.08869384765625,
                                   'idx82_hand_r_ring_pip_joint': 0.6818512651268064,
                                   'idx84_hand_r_pinky_abad_joint': 0.18568603515625,
                                   'idx85_hand_r_pinky_pip_joint': 0.631948137634201}}}
METADATA={'PRODUCT_GRASP': {'approved_for_motion': False,
                   'captured_at_utc': '2026-12-30T03:36:41.132406+00:00',
                   'operator_observation': 'no contact',
                   'source_file': '92_g2_arm_o10_product_grasp_20261230_033641_132308.json',
                   'two_sample_max_delta_rad': 0.002187500000000009},
 'PRODUCT_PREPARE': {'approved_for_motion': False,
                     'captured_at_utc': '2026-12-30T03:27:18.777268+00:00',
                     'operator_observation': 'no contact',
                     'source_file': '92_g2_arm_o10_product_prepare_20261230_032718_777096.json',
                     'two_sample_max_delta_rad': 1.3182647395892358e-06},
 'PRODUCT_RELEASE': {'approved_for_motion': False,
                     'captured_at_utc': '2026-12-30T03:38:50.324967+00:00',
                     'operator_observation': 'no contact',
                     'source_file': '92_g2_arm_o10_product_release_20261230_033850_324826.json',
                     'two_sample_max_delta_rad': 1.018659116952536e-05}}

STAGES=(('01','VISION_TARGET','YOLO / Stable / Depth / TF: external live provider not connected'),
        ('02','PRODUCT_PREPARE','Right arm + O10 candidate target'),
        ('03','APPROACH','TCP / swept-volume clearance not verified'),
        ('04','PRODUCT_GRASP','Right arm + O10 candidate target'),
        ('05','GRASP_CHECK','Product contact and holding evidence missing'),
        ('06','LIFT_TRANSFER','Motion path and load validation missing'),
        ('07','PRODUCT_RELEASE','Right arm + O10 candidate target'),
        ('08','RETRACT','Safe retreat path not verified'))

def validate():
    arm=set(TARGETS['PRODUCT_PREPARE']['right_arm']); hand=set(TARGETS['PRODUCT_PREPARE']['right_o10'])
    if len(arm)!=7 or len(hand)!=10: raise ValueError('Expected 7 arm and 10 O10 joints')
    for label in LABELS:
        if set(TARGETS[label]['right_arm'])!=arm or set(TARGETS[label]['right_o10'])!=hand:
            raise ValueError('Joint mapping mismatch '+label)
        if METADATA[label]['approved_for_motion'] is not False: raise ValueError('Unexpected motion authorization')
        for group in ('right_arm','right_o10'):
            for name,value in TARGETS[label][group].items():
                if not math.isfinite(value): raise ValueError('Nonfinite target '+name)
    return True

def diff(a,b):
    return {group:{name:round(TARGETS[b][group][name]-value,8)
                   for name,value in TARGETS[a][group].items()}
            for group in ('right_arm','right_o10')}

def create_report(action):
    validate()
    comparisons={f'{a}_TO_{b}':diff(a,b) for a,b in zip(LABELS,LABELS[1:])}
    return {'program':'93_g2_yolo_o10_product_grasp_dryrun_v1',
            'generated_utc':datetime.now(timezone.utc).isoformat(),
            'action':action,'status':'HARD_BLOCKED_FOR_MOTION',
            'verification':'STATIC_INTEGRATION_DRY_RUN',
            'motion_commands_sent':0,'may_issue_motion':False,
            'may_start_arm_approach':False,'source_metadata':METADATA,
            'candidate_targets_rad':TARGETS,'joint_deltas_rad':comparisons,
            'stages':[{'step':n,'name':name,'condition':condition,'motion_authorized':False} for n,name,condition in STAGES],
            'blockers':list(BLOCKERS),
            'unverified':['90 live YOLO/Depth/TF handoff','GDK motion binding and control ownership',
                          'arm path collision/clearance','O10 TCP calibration',
                          'object contact/holding/release','lift/transfer/retract']}

def save_report(report):
    REPORT_DIR.mkdir(parents=True,exist_ok=True)
    name='93_g2_yolo_o10_grasp_dryrun_v1_'+datetime.now(timezone.utc).strftime('%Y%m%d_%H%M%S_%f')+'.json'
    path=REPORT_DIR/name
    with path.open('x',encoding='utf-8') as f: json.dump(report,f,ensure_ascii=False,indent=2)
    if json.loads(path.read_text(encoding='utf-8'))!=report: raise RuntimeError('Readback mismatch')
    print('REPORT SAVED AND READ BACK:',path)
    print('SHA256:',hashlib.sha256(path.read_bytes()).hexdigest())

def main():
    print('93 G2 + YOLO + O10 | PRODUCT GRASP DRY RUN | ZERO MOTION')
    while True:
        print('1 TARGETS | 2 STAGES AND DELTAS | 3 EXPORT REPORT | 0 EXIT')
        choice=input('Choice: ').strip()
        if choice=='0': print('EXIT WITHOUT MOTION');return
        if choice=='1':
            validate()
            for label in LABELS:
                print('\n'+label)
                for group in ('right_arm','right_o10'):
                    print(group,[(k,round(v,6)) for k,v in TARGETS[label][group].items()])
        elif choice=='2':
            for n,name,condition in STAGES: print(n,name,'BLOCKED:',condition)
            for a,b in zip(LABELS,LABELS[1:]):
                print('DELTA',a,'->',b, json.dumps(diff(a,b),ensure_ascii=False))
        elif choice=='3': save_report(create_report('DRY_RUN_EXPORT'))
        else: print('Invalid choice')
if __name__=='__main__':
    try: main()
    except (KeyboardInterrupt,EOFError): print('\nEXIT WITHOUT MOTION')
