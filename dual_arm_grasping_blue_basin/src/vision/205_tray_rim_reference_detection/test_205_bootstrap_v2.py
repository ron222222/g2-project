#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""205 v2 启动静态/Mock 回归，无机器人、无 GDK 真实调用。"""
import ast
import importlib.util
import os
import pathlib
import sys
import tempfile
import unittest
from unittest import mock

SOURCE = pathlib.Path(__file__).with_name("205_g2_tray_rim_reference_detection_v2.py")
MODULE_NAME = "g2_205_v2_test_module"
SPEC = importlib.util.spec_from_file_location(MODULE_NAME, SOURCE)
MODULE = importlib.util.module_from_spec(SPEC)
sys.modules[MODULE_NAME] = MODULE
SPEC.loader.exec_module(MODULE)


class BootstrapSafetyTests(unittest.TestCase):
    def test_geometry(self):
        self.assertEqual(MODULE.run_self_test(), 0)

    def test_report_path(self):
        p = MODULE.default_report_path()
        self.assertEqual(p.parent, SOURCE.resolve().parents[3] / "reports" / "runtime_logs")
        self.assertIn("205_v2_rim_reference_detection_", p.name)

    def test_imported_module_never_reexecs_and_default_has_no_motion(self):
        tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
        calls = [node for node in ast.walk(tree) if isinstance(node, ast.Call)]
        names = [node.func.attr for node in calls if isinstance(node.func, ast.Attribute)]
        self.assertIn("get_latest_image", names)
        self.assertIn("close_camera", names)
        self.assertNotIn("move_ee_pos", names)
        self.assertNotIn("move_joint", names)
        self.assertNotIn("set_joint_positions", names)
        self.assertNotIn("set_control_mode", names)
        self.assertEqual(MODULE.build_parser().parse_args([]).display, True)
        self.assertFalse(MODULE.build_parser().parse_args([]).self_test)

    def test_preload_order_and_preserve_other_libraries(self):
        with tempfile.TemporaryDirectory() as tmp:
            expat = pathlib.Path(tmp) / "libexpat.so.1"
            expat.write_bytes(b"mock")
            with mock.patch.object(MODULE, "SYSTEM_EXPAT", expat):
                self.assertEqual(MODULE._system_expat_preload("/tmp/libA.so:/tmp/libB.so"),
                                 f"{expat} /tmp/libA.so /tmp/libB.so")
                self.assertEqual(MODULE._system_expat_preload(str(expat)), str(expat))
                with self.assertRaises(MODULE.GDKBootstrapConfigurationError):
                    MODULE._system_expat_preload("/tmp/libexpat.so.1")

    def test_preload_missing_fails_closed(self):
        with mock.patch.object(MODULE, "SYSTEM_EXPAT", pathlib.Path("/does/not/exist/libexpat.so.1")):
            with self.assertRaises(MODULE.GDKBootstrapConfigurationError):
                MODULE._system_expat_preload("")

    def test_reexec_includes_preload_before_native_import(self):
        with tempfile.TemporaryDirectory() as tmp:
            base = pathlib.Path(tmp)
            py = base / "python3.10"
            py.write_bytes(b"mock")
            expat = base / "libexpat.so.1"
            expat.write_bytes(b"mock")
            gdk_root = base / "gdk"
            (gdk_root / "agibot_gdk").mkdir(parents=True)
            init = gdk_root / "agibot_gdk" / "__init__.py"
            init.write_text("", encoding="utf-8")
            lib = base / "lib"
            lib.mkdir()
            with mock.patch.multiple(MODULE,
                                     SYSTEM_EXPAT=expat,
                                     EXPECTED_PYTHON=py,
                                     EXPECTED_GDK_INIT=init,
                                     GDK_RUNTIME_DIRS=(lib,)), \
                 mock.patch.object(MODULE, "detect_aorta_locator_ip", return_value="10.42.1.11"), \
                 mock.patch.dict(os.environ, {MODULE.BOOTSTRAP_MARKER: ""}, clear=False), \
                 mock.patch.object(MODULE.os, "execve", side_effect=OSError("mock prevented actual reexec")) as exe:
                with self.assertRaises(MODULE.GDKBootstrapConfigurationError):
                    MODULE.bootstrap_current_gdk_runtime()
                exe.assert_called_once()
                python_exe, argv, env = exe.call_args.args
                self.assertEqual(python_exe, str(py))
                self.assertEqual(argv[0:2], [str(py), "-s"])
                self.assertEqual(env["LD_PRELOAD"], str(expat))
                self.assertEqual(env["LD_LIBRARY_PATH"], str(lib))
                self.assertEqual(env[MODULE.BOOTSTRAP_MARKER], "1")
                self.assertEqual(env["LOCATOR_IP"], "10.42.1.11")
                self.assertEqual(env["AORTA_DISCOVERY_URI"], MODULE.AORTA_DISCOVERY_URI)


if __name__ == "__main__":
    unittest.main(verbosity=2)
