#!/usr/bin/python3.10
# -*- coding: utf-8 -*-
"""93 v2: read-only live handoff integration contract.

This program deliberately does not guess undocumented GDK 4.1.5 APIs.
A live session requires a verified provider implementing read_only_capture().
It never sends commands to the arm, end effector, head or any actuator.
"""
import importlib.util
import json
import math
import time
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parent
OUT = ROOT / 'reports' / '05_integration'
PROVIDER = ROOT / '93_verified_live_readonly_provider.py'
CONTRACT = ROOT / '92_g2_right_o10_product_prepare_contract_v5.py'
BLOCKERS = [
    'O10_PRODUCT_PREPARE_TARGET_NOT_VERIFIED',
    'O10_GRASP_RELEASE_NOT_VERIFIED',
    'O10_TOOL_TCP_AND_APPROACH_CLEARANCE_NOT_VERIFIED',
    '90_TO_93_LIVE_DATA_HANDOFF_NOT_VALIDATED',
]


def load_module(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    if spec is None or spec.loader is None:
        raise RuntimeError('Module unavailable: ' + str(path))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def check_handoff(data):
    """Validate actual capture, never fill missing fields with synthetic data."""
    checks = {}
    checks['provider_contract'] = isinstance(data, dict) and data.get('read_only') is True
    if not isinstance(data, dict):
        return {'checks': checks, 'valid': False}
    checks['source90'] = data.get('vision_source') == '90_GDK_4.1.5_LIVE'
    checks['source92'] = data.get('o10_source') == '92_GDK_4.1.5_LIVE'
    vision = data.get('vision')
    checks['vision_payload'] = isinstance(vision, dict) and all(
        key in vision for key in ('yolo_detection','stable_gate','depth','camera_xyz','base_xyz','tf_frame','product_target'))
    if checks['vision_payload']:
        checks['stable_gate'] = vision.get('stable_gate') is True
        xyz = vision.get('base_xyz')
        checks['base_xyz_finite'] = (isinstance(xyz, list) and len(xyz)==3 and
            all(isinstance(x,(float,int)) and math.isfinite(x) for x in xyz))
    else:
        checks['stable_gate'] = False
        checks['base_xyz_finite'] = False
    checks['o10_payload'] = isinstance(data.get('o10'), dict)
    try:
        tv = datetime.fromisoformat(data['vision_timestamp_utc'].replace('Z','+00:00'))
        th = datetime.fromisoformat(data['o10_timestamp_utc'].replace('Z','+00:00'))
        now = datetime.now(timezone.utc)
        checks['fresh_and_synchronized'] = (0 <= (now-tv).total_seconds() <= 2 and
            0 <= (now-th).total_seconds() <= 2 and abs((tv-th).total_seconds()) <= 0.5)
    except (KeyError,TypeError,ValueError):
        checks['fresh_and_synchronized'] = False
    return {'checks': checks, 'valid': all(checks.values())}


def audit():
    report = {
        'program': Path(__file__).name, 'project':'g2_product_vision_grasp_o10',
        'timestamp_utc':datetime.now(timezone.utc).isoformat(),
        'mode':'LIVE_READ_ONLY_IF_VERIFIED_PROVIDER_AVAILABLE',
        'status':'HARD_BLOCKED', 'verification':'CODE_EXISTS_NOT_VALIDATED',
        'motion_commands_sent':0, 'may_issue_motion':False,
        'may_start_arm_approach':False, 'blockers':list(BLOCKERS),
        'live_provider_present':PROVIDER.is_file(),
        'live_capture':None, 'prepare_contract':None,
    }
    if not PROVIDER.is_file():
        report['reason'] = ('No verified 90/92 read-only provider is installed. '
                            'Do not guess GDK interfaces or execute 90.main().')
        return report
    try:
        provider = load_module(PROVIDER,'verified_93_provider')
        if not callable(getattr(provider,'read_only_capture',None)):
            raise RuntimeError('Provider missing read_only_capture()')
        # The provider is required to be a reviewed, motion-free adapter.
        # Never execute the original 90-series main() as a shortcut.
        data = provider.read_only_capture()
        handoff = check_handoff(data)
        report['live_capture'] = handoff
        if not handoff['valid']:
            report['reason'] = 'Live vision/O10 handoff incomplete or stale.'
            return report
        if not CONTRACT.is_file():
            raise RuntimeError('92 v5 contract module missing')
        contract = load_module(CONTRACT,'o10_prepare_contract_v5')
        report['prepare_contract'] = contract.evaluate_prepare(data['o10'])
        if report['prepare_contract'].get('status') == 'PREPARE_POSE_MATCHED_NOT_MOTION_AUTHORIZED':
            report['reason'] = 'Read-only pose matched; hardware provenance and handoff still require independent verification.'
        else:
            report['reason'] = 'O10 prepare pose contract not met; no motion authorized.'
    except Exception as exc:
        report['reason'] = type(exc).__name__ + ': ' + str(exc)
    return report


def main():
    print('93 v2 | 1 READ-ONLY HANDOFF | 0 EXIT WITHOUT MOTION')
    try:
        choice = input('Select: ').strip()
    except (EOFError, KeyboardInterrupt):
        choice = '0'
    if choice != '1':
        print('EXIT WITHOUT MOTION')
        return 0
    result = audit()
    OUT.mkdir(parents=True,exist_ok=True)
    path = OUT / ('93_g2_yolo_o10_live_readonly_v2_report_'+datetime.now().strftime('%Y%m%d_%H%M%S')+'.json')
    path.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    print('Status:',result['status'])
    print('Provider present:',result['live_provider_present'])
    print('Blockers:',', '.join(result['blockers']))
    print('Report:',path.resolve())
    print('EXIT WITHOUT MOTION')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
