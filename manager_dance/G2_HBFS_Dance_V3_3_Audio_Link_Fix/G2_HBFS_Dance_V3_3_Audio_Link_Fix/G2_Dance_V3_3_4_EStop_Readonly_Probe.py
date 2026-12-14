#!/usr/bin/python3.10
# -*- coding: utf-8 -*-
"""GDK 4.1.5 read-only E-stop status investigation. NEVER sends commands."""
import argparse
import json
import os
import sys
import time
from datetime import datetime
from pathlib import Path

NAME = 'G2_Dance_V3_3_4_EStop_Readonly_Probe'
OUT = Path(__file__).resolve().parent / 'reports' / 'runtime_logs'
FIELDS = (
    'emergency_stop_pedal_state', 'emergency_stop_pedal_fault_state',
    'battery_main_power_switch_state', 'battery_main_power_switch_fault_state',
    'chassis_power_board_state', 'chassis_power_board_fault_state',
    'chassis_left_traction_motor_power_state', 'chassis_right_traction_motor_power_state',
    'chassis_left_steering_motor_power_state', 'chassis_right_steering_motor_power_state',
    'charge_plug_insert_state', 'power_48v_bus_power_on_fault_state',
    'chassis_board_12v_output_fault_state', 'chassis_board_5v_output_fault_state',
)

def value(obj, key):
    return obj.get(key) if isinstance(obj, dict) else getattr(obj, key, None)

def simple(v):
    if v is None or isinstance(v, (bool, int, float, str)): return v
    return str(v)

def relaunch():
    if os.environ.get('G2_ESTOP_RUNTIME_READY') == '1': return
    env = os.environ.copy()
    env['G2_ESTOP_RUNTIME_READY'] = '1'
    shell = '''script=$1; shift; source "$HOME/.cache/agibot/app/env.sh"; export LD_PRELOAD=/lib/x86_64-linux-gnu/libexpat.so.1; export LD_LIBRARY_PATH="$HOME/gdk_compat_test:${LD_LIBRARY_PATH:-}"; exec /usr/bin/python3.10 "$script" "$@"'''
    os.execvpe('/bin/bash', ['/bin/bash','-c',shell,'g2-estop-probe',str(Path(__file__).resolve()),*sys.argv[1:]], env)

def collect(gdk, samples, interval):
    robot = gdk.Robot()
    pnc = gdk.Pnc()
    rows = []
    for i in range(samples):
        row = {'sample':i+1, 'timestamp':datetime.now().astimezone().isoformat(), 'read_errors':{}}
        try:
            power = robot.get_chassis_power_state()
            row['chassis_power'] = {key:simple(value(power,key)) for key in FIELDS}
        except Exception as exc: row['read_errors']['chassis_power'] = f'{type(exc).__name__}: {exc}'
        try:
            whole = robot.get_whole_body_status()
            row['whole_body'] = {key:simple(value(whole,key)) for key in (
                'chassis_error','neck_error','waist_error','left_arm_error','right_arm_error',
                'left_arm_estop','right_arm_estop')}
        except Exception as exc: row['read_errors']['whole_body'] = f'{type(exc).__name__}: {exc}'
        try:
            state = pnc.get_task_state()
            row['pnc'] = {key:simple(value(state,key)) for key in ('state','type','id','message')}
        except Exception as exc: row['read_errors']['pnc'] = f'{type(exc).__name__}: {exc}'
        rows.append(row)
        if i < samples-1: time.sleep(interval)
    return rows

def assess(rows):
    flags = [r.get('chassis_power',{}).get('emergency_stop_pedal_fault_state') for r in rows]
    pedals = [r.get('chassis_power',{}).get('emergency_stop_pedal_state') for r in rows]
    chassis = [r.get('whole_body',{}).get('chassis_error') for r in rows]
    return {
        'fault_flag_values':flags,'pedal_state_values':pedals,'chassis_error_values':chassis,
        'flag_persistent':all(x == flags[0] for x in flags) if flags else None,
        'flag_nonzero_or_unreadable':any(x is None or x != 0 for x in flags),
        'meaning_of_flag_1':'UNCONFIRMED: SDK documentation names field but does not define 0/1 semantics',
        'physical_estop_verified_by_software':False,
        'motion_permission':'NOT_GRANTED',
        'next_step':'If flag persists, compare against HMI and have authorized service verify field semantics, wiring and diagnostics.'
    }

def main():
    parser=argparse.ArgumentParser(description='Read-only G2 emergency stop status probe')
    parser.add_argument('--self-test',action='store_true')
    args=parser.parse_args()
    if args.self_test:
        a=assess([{'chassis_power':{'emergency_stop_pedal_fault_state':1,'emergency_stop_pedal_state':0},'whole_body':{'chassis_error':0}}]*3)
        assert a['flag_persistent'] and a['flag_nonzero_or_unreadable']
        assert a['motion_permission']=='NOT_GRANTED'
        print('SELF-TEST PASS (no GDK import)')
        return 0
    relaunch()
    OUT.mkdir(parents=True,exist_ok=True)
    result={'program':NAME,'version':'3.3.4','mode':'READ_ONLY',
            'timestamp':datetime.now().astimezone().isoformat(),
            'commands_sent':0,'control_requested':False,'readings':[]}
    initialized=False
    try:
        import agibot_gdk as gdk
        init=gdk.gdk_init()
        if init != gdk.GDKRes.kSuccess: raise RuntimeError(f'gdk_init failed: {init}')
        initialized=True
        result['readings']=collect(gdk,5,1.0)
        result['assessment']=assess(result['readings'])
    except Exception as exc:
        result['error']=f'{type(exc).__name__}: {exc}'
    finally:
        if initialized:
            try: result['gdk_release']=str(gdk.gdk_release())
            except Exception as exc: result['release_error']=str(exc)
        path=OUT/(NAME+'_'+datetime.now().strftime('%Y%m%d_%H%M%S')+'.json')
        path.write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')
        print('REPORT:',path)
        if 'assessment' in result:
            print('E-stop fault flags:',result['assessment']['fault_flag_values'])
            print('E-stop pedal states:',result['assessment']['pedal_state_values'])
            print('Chassis errors:',result['assessment']['chassis_error_values'])
            print('READ ONLY COMPLETE; MOTION NOT AUTHORIZED')
        else: print('PROBE FAILED:',result.get('error'))
    return 0 if 'assessment' in result else 1

if __name__=='__main__': raise SystemExit(main())
