#!/usr/bin/python3.10
# -*- coding: utf-8 -*-
"""92 v6: real O10 read-only pose evaluation, no actuator commands.
Uses verified 92 v4 GDK 4.1.5 readback functions; never invokes v4.main().
No motion control methods are called. Product Prepare is only a CANDIDATE.
"""
import importlib
import importlib.util
import json
import math
import os
from pathlib import Path
import sys
import time
from datetime import datetime, timezone

ROOT = Path(__file__).resolve().parent
SOURCE = ROOT / '92_g2_right_o10_product_prepare_control_v4.py'
OUT = ROOT / 'reports' / '04_o10' / 'product_prepare'
PYTHON = '/usr/bin/python3.10'
ENV = Path.home() / '.cache/agibot/app/env.sh'
MARKER = 'G2_92_V6_READONLY_BOOTSTRAPPED'
PIP = (4,5,7,9)
JOINTS = ('idx71_hand_r_thumb_roll_joint','idx72_hand_r_thumb_abad_joint',
          'idx73_hand_r_thumb_mcp_joint','idx76_hand_r_index_abad_joint',
          'idx77_hand_r_index_pip_joint','idx79_hand_r_middle_pip_joint',
          'idx81_hand_r_ring_abad_joint','idx82_hand_r_ring_pip_joint',
          'idx84_hand_r_pinky_abad_joint','idx85_hand_r_pinky_pip_joint')
BLOCKERS = ['O10_PRODUCT_PREPARE_TARGET_NOT_VERIFIED','O10_GRASP_RELEASE_NOT_VERIFIED',
            'O10_TOOL_TCP_AND_APPROACH_CLEARANCE_NOT_VERIFIED','90_TO_93_LIVE_DATA_HANDOFF_NOT_VALIDATED']


def bootstrap():
    if os.environ.get(MARKER) == '1':
        if Path(sys.executable).resolve() != Path(PYTHON).resolve():
            raise RuntimeError('Interpreter must be /usr/bin/python3.10')
        return
    if not ENV.is_file() or not Path(PYTHON).is_file():
        raise RuntimeError('Official GDK env.sh or system python missing; no hardware reads attempted')
    command = ('_g2_env_script="$1"; shift; _g2_restart_argv=("$@"); '
               '_g2_source_env_without_args() { source "$_g2_env_script"; }; '
               '_g2_source_env_without_args && export '+MARKER+'=1 && exec "${_g2_restart_argv[@]}"')
    os.execv('/bin/bash',['/bin/bash','-lc',command,'92-v6-bootstrap',str(ENV),PYTHON,str(Path(__file__).resolve())])


def load_v4():
    if not SOURCE.is_file():
        raise RuntimeError('Required v4 verified readback source missing: '+str(SOURCE))
    spec = importlib.util.spec_from_file_location('g2_o10_v4_readonly',SOURCE)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return mod


def snapshot_dict(s):
    return {'names':s.names,'positions_rad':s.positions,'velocities_rad_s':s.velocities,
            'controlled':s.controlled,'end_type':str(s.end_type)}


def assess(a,b):
    if a.names != list(JOINTS) or b.names != list(JOINTS):
        raise RuntimeError('10-Joint order mismatch')
    if not a.controlled or not b.controlled:
        raise RuntimeError('Right O10 is not controlled')
    if not all(math.isfinite(x) for x in a.positions+b.positions+a.velocities+b.velocities):
        raise RuntimeError('Non-finite O10 readback')
    delta = [b.positions[i]-a.positions[i] for i in range(10)]
    return {'pips': {JOINTS[i]:{'current_rad':b.positions[i], 'session_delta_rad':delta[i]}
                     for i in PIP},
            'thumb_mcp_rad':b.positions[2],
            'thumb_abad_rad':b.positions[1],
            'thumb_abad_session_delta_rad':delta[1],
            'thumb_abad_session_delta_within_0_015_rad':abs(delta[1])<=0.015,
            'candidate_positions_rad':b.positions,
            'candidate_only_not_approved':True,
            'historical_92_v3_pip_motion_observed_rad':'approximately 0.034 to 0.036, NOT a target',
            'product_prepare_verified':False,
            'may_issue_motion':False,
            'may_start_arm_approach':False}


def main():
    print('92 v6 | Right O10 Product Pose READ-ONLY | 1 CAPTURE | 0 EXIT')
    try: choice = input('Select: ').strip()
    except (EOFError,KeyboardInterrupt): choice='0'
    if choice != '1':
        print('EXIT WITHOUT MOTION')
        return 0
    result={'program':Path(__file__).name,'time_utc':datetime.now(timezone.utc).isoformat(),
            'project':'g2_product_vision_grasp_o10','mode':'READ_ONLY_HARDWARE',
            'status':'HARD_BLOCKED','verification':'CODE_EXISTS_NOT_VALIDATED',
            'commands_sent':0,'may_issue_motion':False,'may_start_arm_approach':False,
            'blockers':BLOCKERS,'capture':None}
    gdk=None; initialized=False
    try:
        bootstrap()
        v4=load_v4()
        gdk=importlib.import_module('agibot_gdk')
        init=gdk.gdk_init()
        initialized=v4.result_is_success(gdk,init)
        if not initialized: raise RuntimeError('gdk_init failed: '+repr(init))
        robot=gdk.Robot()
        samples=[]
        for index in range(2):
            raw,_=v4.get_end_state_with_retry(robot,3,0.2,None,'92v6-read')
            gates=v4.GateResult()
            snap=v4.extract_snapshot(raw,gates,'92v6')
            v4.validate_motion_status(robot,gates,'92v6-motion')
            if snap is None or not gates.passed:
                raise RuntimeError('read-only safety gate failed: '+str([(c.name,c.detail) for c in gates.checks if not c.passed]))
            samples.append(snap)
            if index==0: time.sleep(0.25)
        evaluation=assess(samples[0],samples[1])
        result['capture']={'before':snapshot_dict(samples[0]),'after':snapshot_dict(samples[1]),'evaluation':evaluation}
        result['verification']='READ_ONLY_HARDWARE_PASS'
        result['reason']='Joint readback validated; Product Prepare target remains unverified. No motion permitted.'
    except Exception as exc:
        result['reason']=type(exc).__name__+': '+str(exc)
    finally:
        if initialized:
            try:
                gdk.gdk_release()
                result['gdk_released']=True
            except Exception as exc:
                result['gdk_released']=False
                result['verification']='PARTIALLY_VERIFIED'
                result['release_error']=str(exc)
        OUT.mkdir(parents=True,exist_ok=True)
        path=OUT/('92_g2_right_o10_product_pose_validation_v6_report_'+datetime.now().strftime('%Y%m%d_%H%M%S')+'.json')
        path.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
        print('Status:',result['status'],'Verification:',result['verification'])
        print('Commands sent:',result['commands_sent'])
        print('Report:',path.resolve())
        print('EXIT WITHOUT MOTION')
    return 0 if result['verification']=='READ_ONLY_HARDWARE_PASS' else 2


if __name__=='__main__':
    raise SystemExit(main())
