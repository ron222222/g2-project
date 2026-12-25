# 205 v2 PyCharm direct-run Expat bootstrap validation

Date: 2026-12-25 (+08:00)

## Scope and provenance
- Source baseline: 205_g2_tray_rim_reference_detection_v1.py (downloaded from G2_Project/dual_arm_grasping_blue_basin/src/vision/205_tray_rim_reference_detection/); SHA256 faaaae20aa57581566fb3d2692f4c4fd9c5e848f6a0385c7fcb5c552fc99db00.
- Generated: 205_g2_tray_rim_reference_detection_v2.py; SHA256 d7870a64a2c73fdbcfe6e93b72a055dc4d2fe9f1f1226b3ccc4a2d4246bbbda5.
- Test: test_205_bootstrap_v2.py; SHA256 7d1f5176c8c7499eb333a9eeafd48217418aba748b0d65db36ba56f722970f55.
- Source control commit SHA: NOT AVAILABLE (sandbox is not a Git checkout; no commit performed).
- Runtime evidence from previous real workstation: 205 v1 via terminal `env LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libexpat.so.1 /usr/bin/python3.10 <205 v1 path>` reached camera/YOLO detection UI, per operator's report; this is not a v2 field test.
- Latest source report examined: 205_rim_reference_detection_20261207_062527_744422.json, 3464/3464 YOLO detections, 0 geometry-valid frames (RGB geometry work is still pending).

## Root-cause analysis
- v1 bootstrap constructs a new GDK `LD_LIBRARY_PATH`, then executes `/usr/bin/python3.10` without carrying a compatible system Expat preload into that new process. With the original workstation's library loading conflict, `pyexpat` may fail with `undefined symbol: XML_SetHashSalt16Bytes`.
- v2 adds system `libexpat.so.1` to LD_PRELOAD in the environment *before* `os.execve`; preserves preexisting unrelated preloads; rejects explicit competing Expat preloads; fails closed if known system lib path is absent; retains verified GDK/AORTA settings and the original image processing logic.
- No system libraries were changed. No robot movement control was added or modified.

## Checks (container, no live robot)
- Python syntax compile: PASS (`python -m py_compile` for app and test).
- Original v1 `--self-test`: PASS.
- v2 `--self-test`: PASS (3 synthetic rotated trays; one missing-tray rejection).
- v2 `--help`: PASS.
- v2 unittest suite: 6 tests PASS (geometry, report path, no movement API static check, preload conflict/preservation, preload unavailable hard failure, mocked execve environment and argv).
- Executed in container Python 3.12 for static/Mock tests; local `/usr/bin/python3.10`, GDK 4.1.5 libraries, physical robot and camera are NOT available, so workstation boot / PyCharm GUI / GDK binding loading are NOT verified here.
- Status: CODE_GENERATED; STATIC_CHECKED; MOCK_VERIFIED. Not REAL_ROBOT_VERIFIED or INTEGRATED_VERIFIED.

## Operator verification (read-only)
1. Copy v2 into real directory `/home/isaac-workstation/g2-project/dual_arm_grasping_blue_basin/src/vision/205_tray_rim_reference_detection/`, next to v1. Do not overwrite v1. Keep the published model at `../201_yolo_detection/models/tray/best.pt`.
2. In PyCharm select the v2 Python file, interpreter `/usr/bin/python3.10`, click Run (not Debug), with no script parameters and no manual IDE environment changes. v2 will restart itself with the verified library conditions.
3. Expected console bootstrap includes `system Expat preloaded=/usr/lib/x86_64-linux-gnu/libexpat.so.1`; verify GDK and model classes load and the HeadColor live view appears; observe detection and references (geometry validity still a separate test).
4. Press Q or ESC in the OpenCV display (or Ctrl+C in console) to exit without motion. Check JSON exists under `/home/isaac-workstation/g2-project/dual_arm_grasping_blue_basin/reports/runtime_logs/205_v2_rim_reference_detection_*.json`; report should contain `gdk_runtime.ld_preload`.
5. If any import error, library mismatch, camera failure, or unexpected movement appears, exit/stop immediately without issuing any robot controls; retain the entire console error and JSON if generated.

## Next condition
After an actual successful PyCharm no-arguments Run and verified JSON report on Ubuntu, the startup fix can be labeled workstation-verified. 205 RGB rim geometry must still independently pass real reference-point validation before any downstream Depth/TF or motion integration.
