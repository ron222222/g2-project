#!/usr/bin/env python3
"""Read-only analysis of the last O10 Product Prepare report. No GDK import or robot motion."""
import json
import re
from datetime import datetime
from pathlib import Path

PROJECT = Path(__file__).resolve().parent
REPORTS = PROJECT / 'reports' / '04_o10' / 'product_prepare'
PREFIX = '91_g2_right_o10_product_prepare_pose_contract_v1_report_'
LIMIT = 0.015


def main():
    candidates = sorted(list(REPORTS.glob(PREFIX + '*.txt')) + list(PROJECT.glob(PREFIX + '*.txt')),
                        key=lambda p: p.stat().st_mtime, reverse=True)
    if not candidates:
        print('HARD_BLOCKED: no source report found; no motion will be sent.')
        return 2
    source = candidates[0]
    text = source.read_text(encoding='utf-8', errors='replace')
    matches = re.findall(r'max=([0-9.]+) at \[1\] idx72_hand_r_thumb_abad_joint', text)
    values = [float(x) for x in matches]
    drift = max(values) if values else None
    blocked = 'candidate non-target start hard-stop envelope' in text and 'HARD_BLOCK' in text
    result = {
        'timestamp': datetime.now().astimezone().isoformat(),
        'program': Path(__file__).name,
        'source_report': str(source),
        'motion_enabled': False,
        'gdk_called': False,
        'thumb_abad_max_reported_drift_rad': drift,
        'existing_hard_stop_rad': LIMIT,
        'stage_03_blocked': blocked,
        'interpretation': 'Thumb ABAD drift exceeds existing gate; mechanical cause not proven.',
        'verification': 'READ_ONLY_REPORT_ANALYSIS',
        'next_motion_allowed': False,
        'status': 'HARD_BLOCKED' if blocked or drift is None or drift > LIMIT else 'REVIEW_REQUIRED',
    }
    outdir = REPORTS
    outdir.mkdir(parents=True, exist_ok=True)
    out = outdir / ('92_o10_prepare_safety_diagnostic_' + datetime.now().strftime('%Y%m%d_%H%M%S') + '.json')
    out.write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding='utf-8')
    print(json.dumps(result, indent=2, ensure_ascii=False))
    print('Report:', out.resolve())
    print('EXIT WITHOUT MOTION')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
