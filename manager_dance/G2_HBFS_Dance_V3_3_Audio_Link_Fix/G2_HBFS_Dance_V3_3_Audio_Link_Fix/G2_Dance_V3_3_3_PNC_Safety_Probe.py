#!/usr/bin/python3.10
# -*- coding: utf-8 -*-
"""G2 / GDK 4.1.5 read-only PNC, chassis safety and joint posture probe.
No control acquisition, task cancellation, velocity, joint servo or audio commands.
"""
from __future__ import annotations
import argparse
import json
import math
import os
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

VERSION = '3.3.3-pnc-safety-probe'
ROOT = Path(__file__).resolve().parent
REPORT_DIR = ROOT / 'reports' / 'runtime_logs'
HEAD3 = 'idx13_head_joint3'
HEAD3_REFERENCE = 0.43376033814508497
MARGIN = 0.05
STATE_NAMES = {0:'IDLE',1:'STARTING',2:'RUNNING',3:'PAUSING',4:'PAUSED',5:'RESUMING',6:'CANCELING',7:'CANCELED',8:'FAIL',9:'SUCCESS'}
TYPE_NAMES = {0:'IDLE',1:'POINT_TO_POINT_NAV',2:'HIGH_PRECISION_NAV',3:'REMOTE_CONTROL',4:'RELATIVE_NAV',5:'PATH_NAV'}
ALLOWED = {0,7,8,9}
POWER_FIELDS = ('battery_main_power_switch_state','emergency_stop_pedal_state',
 'emergency_stop_pedal_fault_state','chassis_power_board_state',
 'chassis_left_traction_motor_power_state','chassis_right_traction_motor_power_state',
 'chassis_left_steering_motor_power_state','chassis_right_steering_motor_power_state',
 'chassis_power_board_fault_state','charge_plug_insert_state')

def primitive(value):
    if value is None or isinstance(value,(str,bool,int,float)):
        return value
    if isinstance(value,dict):
        return {str(k):primitive(v) for k,v in value.items()}
    if isinstance(value,(list,tuple)):
        return [primitive(v) for v in value]
    return str(value)

def field(obj,key):
    if isinstance(obj,dict): return obj.get(key)
    return getattr(obj,key,None)

def task_sample(pnc):
    obj=pnc.get_task_state()
    state=field(obj,'state')
    code=int(state) if state is not None else None
    typ=field(obj,'type')
    tcode=int(typ) if typ is not None else None
    return {'state':code,'state_name':STATE_NAMES.get(code,'UNKNOWN'),
            'type':tcode,'type_name':TYPE_NAMES.get(tcode,'UNKNOWN'),
            'id':primitive(field(obj,'id')),'message':primitive(field(obj,'message')),
            'eligible_task_state_only':code in ALLOWED}

def power_sample(robot):
    obj=robot.get_chassis_power_state()
    result={key:primitive(field(obj,key)) for key in POWER_FIELDS}
    result['raw_repr']=str(obj)
    return result

def joint_sample(robot):
    states=robot.get_joint_states()
    limits=robot.get_joint_limits()
    joints={}
    for entry in states.get('states',[]):
        name=entry.get('name')
        if not name: continue
        pos=float(entry['motor_position'])
        bounds=limits.get(name,{})
        lo=float(bounds['min']) if 'min' in bounds else None
        hi=float(bounds['max']) if 'max' in bounds else None
        joints[name]={'motor_position_rad':pos,'error_code':int(entry.get('error_code',0)),
                      'min_rad':lo,'max_rad':hi,
                      'within_physical_limits':lo is not None and hi is not None and lo<=pos<=hi,
                      'within_dance_margin':lo is not None and hi is not None and lo+MARGIN<=pos<=hi-MARGIN}
    head=joints.get(HEAD3)
    return {'count':len(joints),'joints':joints,
            'head3':{'position_rad':head['motor_position_rad'] if head else None,
                     'reference_rad':HEAD3_REFERENCE,
                     'delta_from_reference_rad':head['motor_position_rad']-HEAD3_REFERENCE if head else None,
                     'physical_limits_pass':head['within_physical_limits'] if head else False,
                     'dance_margin_pass':head['within_dance_margin'] if head else False},
            'nonzero_joint_errors':{n:v['error_code'] for n,v in joints.items() if v['error_code']},
            'physical_limit_violations':[n for n,v in joints.items() if not v['within_physical_limits']]}

def runtime_relaunch():
    if os.environ.get('G2_PNC_PROBE_RUNTIME_READY')=='1': return
    envsh=Path.home()/'.cache/agibot/app/env.sh'
    compat=Path.home()/'gdk_compat_test/libgdk_adapter.so.SOVERSION'
    expat=Path('/lib/x86_64-linux-gnu/libexpat.so.1')
    missing=[str(p) for p in (envsh,compat,expat) if not p.exists()]
    if missing: raise RuntimeError('GDK runtime prerequisites missing: '+', '.join(missing))
    shell='''script=$1
shift
saved_args=("$@")
set --
source "$HOME/.cache/agibot/app/env.sh"
export LD_PRELOAD=/lib/x86_64-linux-gnu/libexpat.so.1
export LD_LIBRARY_PATH="$HOME/gdk_compat_test:${LD_LIBRARY_PATH:-}"
exec /usr/bin/python3.10 "$script" "${saved_args[@]}"'''
    env=os.environ.copy();env['G2_PNC_PROBE_RUNTIME_READY']='1'
    os.execvpe('/bin/bash',['/bin/bash','-c',shell,'g2-pnc-probe',str(Path(__file__).resolve()),*sys.argv[1:]],env)

def probe(samples=3,interval=1.0):
    import agibot_gdk as gdk
    report={'program':'G2_Dance_PNC_Safety_Probe','version':VERSION,
            'mode':'READ_ONLY_NO_CONTROL_REQUEST_NO_MOTION',
            'timestamp':datetime.now().astimezone().isoformat(),
            'samples':[],'read_errors':[],'control_requested':False,
            'task_mutations_sent':False,'motion_commands_sent':False}
    initialized=False
    try:
        init=gdk.gdk_init()
        success=getattr(gdk.GDKRes,'kSuccess')
        if init != success: raise RuntimeError(f'gdk_init failed: {init}')
        initialized=True
        robot=gdk.Robot();pnc=gdk.Pnc()
        for i in range(samples):
            row={'index':i+1,'timestamp':datetime.now().astimezone().isoformat()}
            for name,fn in (('pnc',lambda:task_sample(pnc)),
                            ('chassis_power',lambda:power_sample(robot)),
                            ('whole_body',lambda:primitive(robot.get_whole_body_status())),
                            ('joint_status',lambda:joint_sample(robot))):
                try: row[name]=fn()
                except Exception as exc:
                    row[name+'_error']=f'{type(exc).__name__}: {exc}'
                    report['read_errors'].append({'sample':i+1,'source':name,'error':str(exc)})
            report['samples'].append(row)
            if i+1<samples: time.sleep(interval)
        states=[r.get('pnc',{}).get('state') for r in report['samples']]
        fault_flags=[r.get('chassis_power',{}).get('emergency_stop_pedal_fault_state') for r in report['samples']]
        head=[r.get('joint_status',{}).get('head3',{}).get('dance_margin_pass') for r in report['samples']]
        report['assessment']={
            'pnc_state_codes':states,
            'pnc_idle_or_terminal_all_samples':all(x in ALLOWED for x in states),
            'emergency_stop_pedal_fault_flags':fault_flags,
            'estop_fault_flag_requires_manual_review':any(x is None or x != 0 for x in fault_flags),
            'head3_dance_margin_all_samples':all(x is True for x in head),
            'motion_authorized_by_probe':False,
            'recommendation':'Do not attempt chassis control until PNC state and estop fault flag are verified on operator panel.'}
        return report
    finally:
        if initialized:
            try: print('GDK release:',gdk.gdk_release())
            except Exception as exc: print('GDK release error:',exc,file=sys.stderr)

def main():
    parser=argparse.ArgumentParser(description='GDK 4.1.5 PNC and safety READ-ONLY probe')
    parser.add_argument('--self-test',action='store_true')
    args=parser.parse_args()
    if args.self_test:
        assert STATE_NAMES[2]=='RUNNING' and 2 not in ALLOWED
        assert STATE_NAMES[0]=='IDLE' and 0 in ALLOWED
        assert HEAD3_REFERENCE > 0.4
        print('SELF TEST PASS: no GDK import, no robot commands')
        return 0
    runtime_relaunch()
    REPORT_DIR.mkdir(parents=True,exist_ok=True)
    path=REPORT_DIR/('G2_Dance_V3_3_3_PNC_Safety_Probe_'+datetime.now().strftime('%Y%m%d_%H%M%S')+'.json')
    try:
        result=probe()
    except Exception as exc:
        result={'program':'G2_Dance_PNC_Safety_Probe','version':VERSION,
                'mode':'READ_ONLY_ABORTED','error':f'{type(exc).__name__}: {exc}',
                'motion_commands_sent':False}
    path.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    print('REPORT:',path)
    if 'assessment' in result:
        print('PNC states:',result['assessment']['pnc_state_codes'])
        print('E-stop fault flags:',result['assessment']['emergency_stop_pedal_fault_flags'])
        print('Head3 dance margin:',result['assessment']['head3_dance_margin_all_samples'])
        print('READ ONLY COMPLETE; no control requested and no motion commands sent.')
        return 0
    print('PROBE ERROR:',result.get('error'),file=sys.stderr)
    return 1
if __name__=='__main__': raise SystemExit(main())
