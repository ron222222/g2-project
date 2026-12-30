#!/usr/bin/env python3
"""V3 offline regression, no GDK import, no robot calls."""
import ast
import importlib.util
import json
import math
import os
import tempfile
from pathlib import Path

import cv2
import numpy as np

SOURCE = Path(__file__).resolve().with_name('205_g2_tray_rim_reference_detection_v3.py')
spec = importlib.util.spec_from_file_location('g2_205_v3', SOURCE)
mod = importlib.util.module_from_spec(spec)
import sys
sys.modules[spec.name] = mod
spec.loader.exec_module(mod)
passes = []

def check(name, condition):
    assert condition, name
    passes.append(name)

def sample(angle=0):
    frame, det = mod._synthetic_tray(angle, (220,320))
    green, _, _ = mod.detect_rim_references(frame, det, 1000, mod.RimDetectorConfig())
    check(f'green-v2-valid-{angle}', green.geometry_valid)
    return frame, det, green

def mark(frame, point, r=8, color=(180,60,240)):
    cv2.circle(frame, (round(point[0]), round(point[1])), r, color, -1)

for angle in (-12,0,14):
    frame, det, green = sample(angle)
    r, contour, m = mod.detect_pink_markers(frame,det,1001,mod.RimDetectorConfig())
    check(f'zero-markers-rejected-{angle}', not r.geometry_valid and r.left_reference_px is None and r.green_geometry_valid and r.reject_reason=='pink_marker_missing')
    mark(frame, green.left_reference_px)
    r, _, _ = mod.detect_pink_markers(frame,det,1002,mod.RimDetectorConfig())
    check(f'one-marker-rejected-{angle}', not r.geometry_valid and r.left_reference_px is None and r.right_reference_px is None)
    mark(frame, green.right_reference_px)
    r, _, m = mod.detect_pink_markers(frame,det,1003,mod.RimDetectorConfig())
    check(f'two-markers-valid-{angle}', r.geometry_valid and r.marker_valid and r.reference_source=='pink_marker_centroids' and r.quality_status=='RGB_MARKER_PAIR_VALID' and r.left_reference_px[0] < r.right_reference_px[0])
    check(f'report-has-audit-{angle}', r.to_dict()['pink_candidate_count'] == 2 and r.green_left_reference_px is not None and math.isfinite(r.reference_separation_px))
    check(f'pink-mask-nonempty-{angle}', m is not None and int(np.count_nonzero(m)) > 0)
    # Pink-only, green absent: never override V2 gate.
    pink_only = np.zeros_like(frame)
    mark(pink_only, green.left_reference_px)
    mark(pink_only, green.right_reference_px)
    bad, _, _ = mod.detect_pink_markers(pink_only,det,1004,mod.RimDetectorConfig())
    check(f'green-required-{angle}', not bad.geometry_valid and bad.reject_reason.startswith('green_geometry_'))

frame, det, green = sample(0)
mark(frame,green.left_reference_px)
mark(frame,green.right_reference_px)
# Third pink marker near one rim must invalidate, but keep background pink excluded.
x, y = green.left_reference_px
mark(frame, (x + 24, y + 5), 6)
r, _, _ = mod.detect_pink_markers(frame,det,1010,mod.RimDetectorConfig())
check('ambiguous-third-marker-rejected', not r.geometry_valid and r.left_reference_px is None and r.reject_reason in ('pink_markers_ambiguous','pink_markers_not_on_opposite_rims'))

frame, det, green = sample(0)
mark(frame,green.left_reference_px)
mark(frame,green.right_reference_px)
mark(frame,(10,10),7)
r,_,_ = mod.detect_pink_markers(frame,det,1011,mod.RimDetectorConfig())
check('outside-yolo-background-ignored', r.geometry_valid and r.pink_candidate_count==2)

# No YOLO fail-closed.
blank = np.zeros((480,640,3),dtype=np.uint8)
miss = mod.Detection201Input(False,None,None,None,'no_detection')
r,_,_ = mod.detect_pink_markers(blank,miss,2000,mod.RimDetectorConfig())
check('no-yolo-rejected', not r.geometry_valid and r.left_reference_px is None and r.reject_reason=='no_detection')

# Full report with mock path, no GDK binding.
args=mod.build_parser().parse_args(['--self-test'])
mod.validate_args(args)
summary=mod.DetectionSummary()
summary.record(r)
report=summary.report(args, Path('/tmp/best.pt'),Path('/tmp/gdk/__init__.py'))
check('report-reflects-rejected',report['statistics']['marker_valid_frames']==0 and report['latest_valid_result'] is None and report['output_contract']['base_xyz_available'] is False)
with tempfile.TemporaryDirectory() as tmp:
    path=mod.write_report(report,Path(tmp)/'report.json')
    check('report-atomic-write-and-json',path.is_file() and json.loads(path.read_text())['program']==mod.PROGRAM)

for args_cli in [
    ['--self-test','--pink-h-min','180'],
    ['--self-test','--pink-max-area-ratio','0'],
    ['--self-test','--pink-search-distance-ratio','2'],
]:
    try:
        mod.validate_args(mod.build_parser().parse_args(args_cli))
        raise AssertionError('accepted invalid '+repr(args_cli))
    except ValueError:
        passes.append('invalid-args-'+repr(args_cli))

# Static safety contract: V3 can only initialize/read camera and cleanup GDK.
tree=ast.parse(SOURCE.read_text(encoding='utf-8'))
forbidden=('move_', 'set_joint', 'set_pose', 'control_', 'enable_motion', 'movej', 'movel', 'get_end_state')
attributes={n.attr for n in ast.walk(tree) if isinstance(n,ast.Attribute)}
check('no-robot-motion-api-references',not any(any(a.startswith(prefix) for prefix in forbidden) for a in attributes))
check('GDK-import-limited-to-existing-function',sum(1 for n in ast.walk(tree) if isinstance(n,ast.Import) and any(a.name=='agibot_gdk' for a in n.names))==1)
check('camera-only-read-function', 'get_latest_image' in attributes and 'close_camera' in attributes and 'Camera' in attributes)
print(json.dumps({'test_count':len(passes),'status':'PASS','tests':passes},ensure_ascii=False,indent=2))
