"""D 대시보드(dashboard-client/src) 전용 모듈 격리 도우미(ED-06)."""
from __future__ import annotations

import sys
from pathlib import Path

_DEFAULT_ROOT = Path(__file__).resolve().parents[2]


def use_dashboard_src(root: Path | None = None) -> Path:
    """`dashboard-client/src`를 `sys.path[0]`에 두고, 오염된 `eyetoarm.tcp.protocol`·`eyetoarm.gui` 캐시를 비운다."""
    base = _DEFAULT_ROOT if root is None else Path(root).resolve()
    gui_src = (base / "dashboard-client" / "src").resolve()
    gui_str = str(gui_src)
    while gui_str in sys.path:
        sys.path.remove(gui_str)
    sys.path.insert(0, gui_str)

    proto = sys.modules.get("eyetoarm.tcp.protocol")
    proto_file = getattr(proto, "__file__", None) if proto is not None else None
    needs_reset = proto is not None and (
        not proto_file or not Path(proto_file).resolve().is_relative_to(gui_src)
    )
    if needs_reset:
        sys.modules.pop("eyetoarm.tcp.protocol", None)
        tcp_pkg = sys.modules.get("eyetoarm.tcp")
        if tcp_pkg is not None and hasattr(tcp_pkg, "protocol"):
            delattr(tcp_pkg, "protocol")
        for name in [k for k in sys.modules if k == "eyetoarm.gui" or k.startswith("eyetoarm.gui.")]:
            sys.modules.pop(name, None)
        eyetoarm_pkg = sys.modules.get("eyetoarm")
        if eyetoarm_pkg is not None and hasattr(eyetoarm_pkg, "gui"):
            delattr(eyetoarm_pkg, "gui")
    return gui_src
