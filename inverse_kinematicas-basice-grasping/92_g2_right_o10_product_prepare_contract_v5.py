#!/usr/bin/env python3
"""G2 right O10 Product Prepare contract gate, READ-ONLY integration boundary.

This file never imports GDK or issues robot commands. A 90-series controller may
call evaluate_prepare(snapshot) with a fresh, independently acquired state.
A report or stale snapshot is NOT authorization for motion.
"""
import json
import math
from datetime import datetime, timezone
from pathlib import Path

PROJECT = Path(__file__).resolve().parent
REPORT_DIR = PROJECT / 'reports' / '04_o10' / 'product_prepare'
PROGRAM = Path(__file__).name
JOINTS = (
 'idx71_hand_r_thumb_roll_joint','idx72_hand_r_thumb_abad_joint',
 'idx73_hand_r_thumb_mcp_joint','idx76_hand_r_index_abad_joint',
 'idx77_hand_r_index_pip_joint','idx79_hand_r_middle_pip_joint',
 'idx81_hand_r_ring_abad_joint','idx82_hand_r_ring_pip_joint',
 'idx84_hand_r_pinky_abad_joint','idx85_hand_r_pinky_pip_joint')
PIPS = (4,5,7,9)
# Read-only matching tolerances, NOT motion thresholds or permission.
PIP_OBSERVED_STEP_RAD = 0.040
PIP_MAX_RESIDUAL_RAD = 0.010
THUMB_MCP_TARGET_RAD = 0.7148055051064695
THUMB_MCP_MATCH_RAD = 0.010
THUMB_ABAD_START_HARD_STOP_RAD = 0.015


def evaluate_prepare(snapshot):
    """Validate an externally supplied fresh live readback; fail closed.

    Required snapshot keys: joint_names, positions, baseline_positions,
    timestamp_utc, state_source='LIVE_GDK_4.1.5', enabled, error_free,
    collision_free, motion_idle, operator_clearance_confirmed.
    This is only a posture contract, never a motion approval.
    """
    checks = {}
    names = snapshot.get('joint_names')
    pos = snapshot.get('positions')
    base = snapshot.get('baseline_positions')
    checks['joint_order'] = names == list(JOINTS)
    checks['vectors'] = (isinstance(pos,list) and isinstance(base,list)
                         and len(pos)==10 and len(base)==10
                         and all(isinstance(x,(float,int)) and math.isfinite(x) for x in pos+base))
    checks['live_source'] = snapshot.get('state_source') == 'LIVE_GDK_4.1.5'
    try:
        t = datetime.fromisoformat(snapshot['timestamp_utc'].replace('Z','+00:00'))
        age = (datetime.now(timezone.utc)-t.astimezone(timezone.utc)).total_seconds()
        checks['fresh_state'] = 0 <= age <= 2
    except (KeyError,TypeError,ValueError):
        checks['fresh_state'] = False
    for key in ('enabled','error_free','collision_free','motion_idle','operator_clearance_confirmed'):
        checks[key] = snapshot.get(key) is True
    if checks['vectors']:
        checks['thumb_mcp_prepare'] = abs(pos[2]-THUMB_MCP_TARGET_RAD) <= THUMB_MCP_MATCH_RAD
        checks['thumb_abad_baseline_drift'] = abs(pos[1]-base[1]) <= THUMB_ABAD_START_HARD_STOP_RAD
        # Evidence from 92 v3 shows a ~0.035 rad PIP response. That is not
        # proof of a complete Product Prepare pose: require an explicit,
        # separately verified target and never silently adopt the partial pose.
        target = snapshot.get('verified_prepare_target')
        target_verified = snapshot.get('verified_prepare_target_id')
        checks['target_contract_approved'] = bool(target_verified) and isinstance(target,list) and len(target)==10
        if checks['target_contract_approved']:
            checks['target_finite'] = all(isinstance(x,(float,int)) and math.isfinite(x) for x in target)
            checks['four_pip_pose_match'] = checks['target_finite'] and all(abs(pos[i]-target[i])<=PIP_MAX_RESIDUAL_RAD for i in PIPS)
        else:
            checks['four_pip_pose_match'] = False
    else:
        checks['thumb_mcp_prepare'] = False
        checks['thumb_abad_baseline_drift'] = False
        checks['target_contract_approved'] = False
        checks['four_pip_pose_match'] = False
    passed = all(checks.values())
    return {
        'program': PROGRAM,
        'contract': 'G2_RIGHT_O10_PRODUCT_PREPARE_READ_ONLY_V5',
        'checks': checks,
        'status': 'PREPARE_POSE_MATCHED_NOT_MOTION_AUTHORIZED' if passed else 'HARD_BLOCKED',
        'verification': 'READ_ONLY_CONTRACT_EVALUATION',
        'may_issue_motion': False,
        'may_start_arm_approach': False,
        'missing': [k for k,v in checks.items() if not v],
    }


def main():
    # Default mode is entirely offline and safely demonstrates missing proof.
    result = evaluate_prepare({})
    REPORT_DIR.mkdir(parents=True, exist_ok=True)
    path = REPORT_DIR / ('92_o10_prepare_contract_v5_'+datetime.now().strftime('%Y%m%d_%H%M%S')+'.json')
    path.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(result,ensure_ascii=False,indent=2))
    print('Report:',path.resolve())
    print('EXIT WITHOUT MOTION')


if __name__ == '__main__':
    main()
