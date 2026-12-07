#!/usr/bin/python3.10
# -*- coding: utf-8 -*-
"""93: G2 + YOLO + right O10 product grasp integration baseline.

SAFE BY DESIGN: offline interface audit / fail-closed orchestration ONLY.
No GDK import, no YOLO inference, no camera, no actuator or arm command.
This is the migration integration boundary, not a simulated successful grasp.
It inspects the existing 90-series source without executing it, checks the
92-series O10 contract module, and exports an auditable stage-by-stage plan.
"""
import ast
import hashlib
import importlib.util
import json
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parent
BASE90 = ROOT / '90_g2_pick_wait_until_product_stable_full_yolo_gdk415_ultra_teaching_zh_v3_fixed.py'
CONTRACT92 = ROOT / '92_g2_right_o10_product_prepare_contract_v5.py'
REPORTS = ROOT / 'reports' / '05_integration'
STAGES = (
    ('YOLO_DETECTION', '90: detect_product / detect_product_batch'),
    ('STABLE_DEPTH_TF', '90: stable detection, depth, camera to base'),
    ('TARGET_PLANNING', '90: product, pregrasp, grasp target calculation'),
    ('ARM_PREGRASP', '90: existing arm planner, locked'),
    ('O10_PREPARE', '92: evaluate_prepare, read-only contract'),
    ('ARM_APPROACH', '90: existing approach, locked'),
    ('O10_GRASP', 'O10: product grasp pose not yet verified'),
    ('LIFT', '90: lift, locked'),
    ('TRANSFER', '90: waist/transfer, locked'),
    ('O10_RELEASE', 'O10: release pose not yet verified'),
    ('RETURN', '90: waypoint return, locked'),
)
REQUIRED90 = ('detect_product', 'detect_product_batch', 'move_arm_once',
              'set_right_o10_pose', 'read_and_validate_right_o10')


def inspect_python(path):
    if not path.is_file():
        return {'exists': False, 'missing_functions': list(REQUIRED90), 'sha256': None}
    data = path.read_bytes()
    try:
        tree = ast.parse(data.decode('utf-8-sig'), filename=str(path))
    except (SyntaxError, UnicodeError) as exc:
        return {'exists': True, 'parse_error': str(exc), 'sha256': hashlib.sha256(data).hexdigest()}
    names = {n.name for n in ast.walk(tree) if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef))}
    assignments = {}
    for n in tree.body:
        if isinstance(n, ast.Assign):
            for target in n.targets:
                if isinstance(target, ast.Name) and target.id in ('ENABLE_REAL_MOTION', 'ENABLE_RIGHT_O10_GRIP_COMMANDS'):
                    assignments[target.id] = ast.literal_eval(n.value) if isinstance(n.value, ast.Constant) else 'UNKNOWN'
    return {'exists': True, 'sha256': hashlib.sha256(data).hexdigest(),
            'missing_functions': sorted(set(REQUIRED90) - names),
            'motion_switches': assignments}


def check_o10_contract():
    if not CONTRACT92.is_file():
        return {'available': False, 'reason': '92 contract source missing'}
    # Load only the locally reviewed read-only contract module.
    spec = importlib.util.spec_from_file_location('o10_prepare_contract_v5', CONTRACT92)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    result = module.evaluate_prepare({})
    return {'available': True, 'source_sha256': hashlib.sha256(CONTRACT92.read_bytes()).hexdigest(),
            'empty_input_result': result, 'fail_closed':
            result.get('status') == 'HARD_BLOCKED' and result.get('may_issue_motion') is False
            and result.get('may_start_arm_approach') is False}


def run_audit():
    baseline = inspect_python(BASE90)
    try:
        o10 = check_o10_contract()
    except Exception as exc:
        o10 = {'available': False, 'reason': type(exc).__name__ + ': ' + str(exc)}
    blockers = []
    if not baseline.get('exists'): blockers.append('90_BASELINE_MISSING')
    if baseline.get('parse_error'): blockers.append('90_SOURCE_PARSE_FAILED')
    if baseline.get('missing_functions'): blockers.append('90_INTERFACE_MISSING')
    if baseline.get('motion_switches', {}).get('ENABLE_REAL_MOTION') is not False:
        blockers.append('90_MOTION_DEFAULT_NOT_PROVEN_DISABLED')
    if baseline.get('motion_switches', {}).get('ENABLE_RIGHT_O10_GRIP_COMMANDS') is not False:
        blockers.append('90_O10_COMMAND_DEFAULT_NOT_PROVEN_DISABLED')
    if not o10.get('fail_closed'): blockers.append('92_CONTRACT_NOT_VERIFIED_FAIL_CLOSED')
    # Product-specific O10 pose and tool geometry remain unverified even if source audit passes.
    blockers += ['O10_PRODUCT_PREPARE_TARGET_NOT_VERIFIED', 'O10_GRASP_RELEASE_NOT_VERIFIED',
                 'O10_TOOL_TCP_AND_APPROACH_CLEARANCE_NOT_VERIFIED',
                 '90_TO_93_LIVE_DATA_HANDOFF_NOT_VALIDATED']
    return {
        'program': Path(__file__).name, 'project': 'g2_product_vision_grasp_o10',
        'time_utc': datetime.now(timezone.utc).isoformat(),
        'mode': 'OFFLINE_INTEGRATION_AUDIT', 'status': 'HARD_BLOCKED',
        'verification': 'STATIC_INTEGRATION_AUDIT',
        'real_robot_connected': False, 'motion_commands_sent': 0,
        'may_issue_motion': False, 'may_start_arm_approach': False,
        'baseline90': baseline, 'o10_contract92': o10,
        'stages': [{'stage': stage, 'source': source, 'execution': 'BLOCKED_NOT_EXECUTED'}
                   for stage, source in STAGES],
        'blockers': blockers,
        'next_boundary': 'Validate 90-series live vision-to-plan output and 92-series real O10 readback in a read-only integrated session before any motion.',
    }


def main():
    print('93 G2 + YOLO + O10 integration baseline')
    print('1 AUDIT (read-only, offline)')
    print('0 EXIT WITHOUT MOTION')
    try:
        choice = input('Choose: ').strip()
    except (EOFError, KeyboardInterrupt):
        choice = '0'
    if choice != '1':
        print('EXIT WITHOUT MOTION; no report generated')
        return 0
    result = run_audit()
    REPORTS.mkdir(parents=True, exist_ok=True)
    path = REPORTS / ('93_g2_yolo_o10_integration_v1_report_' +
                      datetime.now().strftime('%Y%m%d_%H%M%S') + '.json')
    path.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
    print('90 source found:', result['baseline90']['exists'])
    print('92 contract found:', result['o10_contract92'].get('available'))
    print('Stages:', len(result['stages']))
    print('Status:', result['status'])
    print('Motion commands:', result['motion_commands_sent'])
    print('Blockers:', ', '.join(result['blockers']))
    print('Report:', path.resolve())
    print('EXIT WITHOUT MOTION')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
