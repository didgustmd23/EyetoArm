"""ED-06: `PYTHONPATH=src` 전체 실행에서도 D 시험이 `dashboard-client/src`의 `protocol`을 쓰는지 확인한다."""
from __future__ import annotations

import importlib
import sys
import types
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.append(str(ROOT))

from tests.support.d_dashboard_path import use_dashboard_src  # noqa: E402


class DashboardPathIsolationTests(unittest.TestCase):
    def setUp(self) -> None:
        self._saved_path = list(sys.path)
        self._saved_modules = dict(sys.modules)
        tcp_pkg = sys.modules.get("eyetoarm.tcp")
        self._had_tcp_proto = tcp_pkg is not None and hasattr(tcp_pkg, "protocol")
        self._saved_tcp_proto = getattr(tcp_pkg, "protocol", None) if self._had_tcp_proto else None
        eyetoarm_pkg = sys.modules.get("eyetoarm")
        self._had_gui_attr = eyetoarm_pkg is not None and hasattr(eyetoarm_pkg, "gui")
        self._saved_gui_attr = getattr(eyetoarm_pkg, "gui", None) if self._had_gui_attr else None

    def tearDown(self) -> None:
        sys.path[:] = self._saved_path
        for k in list(sys.modules):
            if k not in self._saved_modules:
                sys.modules.pop(k, None)
        for k, v in self._saved_modules.items():
            sys.modules[k] = v
        tcp_pkg = sys.modules.get("eyetoarm.tcp")
        if tcp_pkg is not None:
            if self._had_tcp_proto:
                setattr(tcp_pkg, "protocol", self._saved_tcp_proto)
            elif hasattr(tcp_pkg, "protocol"):
                delattr(tcp_pkg, "protocol")
        eyetoarm_pkg = sys.modules.get("eyetoarm")
        if eyetoarm_pkg is not None:
            if self._had_gui_attr:
                setattr(eyetoarm_pkg, "gui", self._saved_gui_attr)
            elif hasattr(eyetoarm_pkg, "gui"):
                delattr(eyetoarm_pkg, "gui")

    def test_resets_src_polluted_protocol_and_gui_cache(self) -> None:
        src_str = str((ROOT / "src").resolve())
        gui_src = (ROOT / "dashboard-client" / "src").resolve()
        gui_str = str(gui_src)
        sys.path = [src_str] + [p for p in sys.path if p not in (src_str, gui_str)]
        for name in [k for k in sys.modules if k == "eyetoarm.tcp.protocol" or k == "eyetoarm.gui" or k.startswith("eyetoarm.gui.")]:
            sys.modules.pop(name, None)
        tcp_pkg = sys.modules.get("eyetoarm.tcp")
        if tcp_pkg is not None and hasattr(tcp_pkg, "protocol"):
            delattr(tcp_pkg, "protocol")

        src_proto = importlib.import_module("eyetoarm.tcp.protocol")
        self.assertFalse(hasattr(src_proto, "VERSION_12"))
        fake_gui_client = types.ModuleType("eyetoarm.gui.client")
        fake_gui_client.protocol = src_proto
        sys.modules["eyetoarm.gui"] = types.ModuleType("eyetoarm.gui")
        sys.modules["eyetoarm.gui.client"] = fake_gui_client

        returned = use_dashboard_src(ROOT)
        self.assertEqual(returned, gui_src)
        self.assertEqual(sys.path[0], gui_str)
        self.assertNotIn("eyetoarm.gui.client", sys.modules)
        self.assertNotIn("eyetoarm.gui", sys.modules)

        dash_proto = importlib.import_module("eyetoarm.tcp.protocol")
        self.assertTrue(hasattr(dash_proto, "VERSION_12"))
        self.assertEqual(dash_proto.VERSION_12, "1.2")
        self.assertTrue(Path(dash_proto.__file__).resolve().is_relative_to(gui_src))

    def test_preserves_clean_dashboard_protocol_and_gui_modules(self) -> None:
        use_dashboard_src(ROOT)
        dash_proto = importlib.import_module("eyetoarm.tcp.protocol")
        dummy_gui = types.ModuleType("eyetoarm.gui.dummy")
        sys.modules["eyetoarm.gui.dummy"] = dummy_gui

        use_dashboard_src(ROOT)
        dash_proto_again = importlib.import_module("eyetoarm.tcp.protocol")
        self.assertIs(dash_proto_again, dash_proto)
        self.assertIs(sys.modules.get("eyetoarm.gui.dummy"), dummy_gui)
