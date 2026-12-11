#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""G2 GDK 4.1.5 annual meeting dance: 30 s choreography.
Default: offline preview. Live motion requires explicit on-site confirmation.
The choreography uses relative, conservative joint offsets; NOT a validated pose.
"""
import json
import math
import time
from datetime import datetime
from pathlib import Path

DURATION = 30.0
DT = 0.5
# Documented GDK 4.1.5 names. All 25 body joints are represented.
NAMES = ([f'idx{i:02d}_body_joint{i}' for i in range(1, 6)]
         + [f'idx{i:02d}_head_joint{i-10}' for i in range(11, 14)]
         + [f'idx{i:02d}_arm_l_joint{i-20}' for i in range(21, 28)]
         + [f'idx{i:02d}_arm_r_joint{i-60}' for i in range(61, 68)])
# Not every joint must move: 25 are accounted for, with nonessential axes held.
# IMPORTANT: the semantic axis assignment of body joints and arm axes must be
# checked against this specific machine before enabling live movement.
# The offsets are intentionally small. No base motion and no O10 finger control.
DEG = math.pi / 180
MAX_OFFSET = 0.18  # rad, upper bound on each joint's commanded displacement
MAX_STEP = 0.065   # rad per 0.5 s (conservative additional command gate)
VELOCITY = 0.16   # rad/s command target


def smooth(x):
    x = min(1.0, max(0.0, x))
    return x*x*(3-2*x)


def phase(t):
    if t < 10: return 'FRONT_A'
    if t < 15: return 'LEFT'
    if t < 20: return 'RIGHT'
    return 'FRONT_B'


def choreography(t):
    """Relative radian offsets. Body turn is an upper-body sway, NOT base rotation."""
    p = phase(t)
    beat = math.sin(2*math.pi*t/2.0)
    wave = math.sin(2*math.pi*t/3.0)
    # Wave hands toward audience in opening, then move symmetrically.
    greet = smooth(t/2.0) * (1.0 - smooth((t-7.0)/3.0))
    finish = 1.0 - smooth((t-27.0)/3.0)
    amp = finish
    offsets = {name: 0.0 for name in NAMES}
    # Arm joint 2/4/6: shoulder, elbow, wrist accents, conservative relative offsets.
    for side, sgn in [('l', 1), ('r', -1)]:
        prefix = 'idx2' if side == 'l' else 'idx6'
        base = 20 if side == 'l' else 60
        def arm(j, val): offsets[f'idx{base+j:02d}_arm_{side}_joint{j}'] = val
        arm(1, amp * sgn * (0.035*wave))
        arm(2, amp * (0.085*greet + 0.055*beat))
        arm(3, amp * sgn * (0.025*beat))
        arm(4, amp * (0.06*greet + 0.035*wave))
        arm(5, amp * sgn * 0.025*wave)
        arm(6, amp * 0.04*beat)
        arm(7, amp * sgn * 0.025*beat)
    # Head: small nod and audience tracking; no large neck movements.
    offsets['idx12_head_joint2'] = amp * 0.035*beat
    offsets['idx13_head_joint3'] = amp * 0.02*wave
    # Synchronized left/right torso gestures: mirrored profile around center.
    if 10 <= t < 15:
        turn = -0.10 * smooth((t-10)/1.2) * (1-smooth((t-13.7)/1.3))
    elif 15 <= t < 20:
        turn = 0.10 * smooth((t-15)/1.2) * (1-smooth((t-18.7)/1.3))
    else:
        turn = 0.0
    # Body joint 1 assumed waist yaw ONLY after site-specific joint-axis validation.
    offsets['idx01_body_joint1'] = turn
    offsets['idx02_body_joint2'] = amp * 0.025*beat
    offsets['idx03_body_joint3'] = amp * 0.015*wave
    # Joint 4/5 (height/fold) held fixed to preserve stability.
    return offsets


def frames():
    return [(round(i*DT, 3), choreography(i*DT)) for i in range(int(DURATION/DT)+1)]


def report_dir():
    root = Path(__file__).resolve().parent
    p = root / 'reports' / 'runtime_logs'
    p.mkdir(parents=True, exist_ok=True)
    return p


def save_report(mode, events):
    path = report_dir() / ('g2_dance_' + datetime.now().strftime('%Y%m%d_%H%M%S') + '.json')
    path.write_text(json.dumps({'mode': mode, 'duration_s': DURATION,
        'sdk': 'GDK 4.1.5', 'events': events}, ensure_ascii=False, indent=2), encoding='utf-8')
    print('Report:', path)


def preview():
    events = []
    for t, pose in frames():
        if int(t*2) % 2 == 0:
            print(f'{t:05.1f}s {phase(min(t,29.999)):8s} waist={pose["idx01_body_joint1"]:+.3f} rad '
                  f'L_shoulder={pose["idx22_arm_l_joint2"]:+.3f} R_shoulder={pose["idx62_arm_r_joint2"]:+.3f}')
        events.append({'t': t, 'phase': phase(min(t,29.999)), 'offsets_rad': pose})
    save_report('OFFLINE_PREVIEW_NO_MOTION', events)


def live():
    print('\nWARNING: REAL JOINT MOTION. No chassis rotation. All 25 joints are accounted for.')
    print('Confirm actual joint axes, starting pose, end effector clearance, and no nearby people.')
    print('Emergency stop operator must be present. No audience during test.')
    token = input('Enter LIVE-30S only after site-specific validation: ').strip()
    if token != 'LIVE-30S':
        print('Cancelled. No GDK initialization.'); return
    import agibot_gdk
    if agibot_gdk.gdk_init() != agibot_gdk.GDKRes.kSuccess:
        raise RuntimeError('GDK initialization failed')
    events = []
    robot = agibot_gdk.Robot()
    try:
        data = robot.get_joint_states()
        states = {s['name']: s for s in data['states']}
        missing = sorted(set(NAMES) - set(states))
        if missing: raise RuntimeError('Joint names missing: ' + str(missing))
        faulted = [(n, states[n].get('error_code')) for n in NAMES if states[n].get('error_code', 0) != 0]
        if faulted: raise RuntimeError('Joint faults: ' + str(faulted))
        # 4.1.5 states: motor_position is actual feedback for these actuators.
        initial = {n: float(states[n]['motor_position']) for n in NAMES}
        if not all(math.isfinite(v) for v in initial.values()):
            raise RuntimeError('Invalid joint feedback')
        # Important: limits must be checked by technician; do not silently guess them.
        limits = robot.get_joint_limits()
        print('Read joint limits; verify actual names, axes, starting posture before proceeding.')
        print('Limit response type:', type(limits).__name__)
        if input('Type AXES-LIMITS-CLEAR after checking real robot joint axes and limits: ').strip() != 'AXES-LIMITS-CLEAR':
            print('Cancelled before sending motion.'); return
        previous = {n: 0.0 for n in NAMES}
        start = time.monotonic()
        for t, offsets in frames():
            if time.monotonic() - start > t + 0.35:
                raise RuntimeError('Timing overrun; stop sequence')
            if any(abs(v)>MAX_OFFSET or abs(v-previous[n])>MAX_STEP for n,v in offsets.items()):
                raise RuntimeError('Offset/step safety gate failed')
            req = agibot_gdk.JointControlReq()
            req.joint_names = NAMES
            req.joint_positions = [initial[n]+offsets[n] for n in NAMES]
            req.joint_velocities = [VELOCITY]*len(NAMES)
            req.life_time = 1.0
            req.detail = 'G2 annual manager meeting rehearsal: ' + phase(min(t,29.999))
            result = robot.joint_control_request(req)  # BLOCKING, timing may exceed 30 s
            if result not in (0, None): raise RuntimeError('Joint command failed: '+str(result))
            events.append({'t':t,'phase':phase(min(t,29.999)),'result':str(result)})
            previous = offsets
            remain = start+t+DT-time.monotonic()
            if remain>0: time.sleep(remain)
        print('Sequence commands finished; physical completion not independently verified.')
    except KeyboardInterrupt:
        print('Interrupted. Use physical emergency stop if motion continues.')
    except Exception as exc:
        events.append({'error':str(exc)})
        print('ABORT:',exc,'Use physical emergency stop if motion continues.')
    finally:
        save_report('LIVE_REHEARSAL', events)
        agibot_gdk.gdk_release()


def main():
    print('G2 30-second dance | GDK 4.1.5 | default OFFLINE / NO MOTION')
    print('1 = preview choreography (safe)')
    print('2 = live joint rehearsal (requires technician verification, may exceed 30 s)')
    print('Q = quit')
    choice = input('Select [1]: ').strip().lower() or '1'
    if choice=='1': preview()
    elif choice=='2': live()
    else: print('Exit. No motion.')

if __name__ == '__main__': main()
