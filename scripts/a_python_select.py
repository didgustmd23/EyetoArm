"""A 인식(run_pipeline)에 쓸 Python 실행 파일을 고른다(#657).

c_stack.launch.py와 integration_stack.launch.py가 파일 경로로 불러 쓴다. ROS 없이 시험할 수 있게 표준 라이브러리만 쓴다.

- a_python을 주지 않으면(빈 값) 저장소의 `.venv/bin/python`, 없으면 `.venv-a/bin/python`(A 개발환경 설치 안내의 이름)
- 주면: 경로 구분자가 없는 이름(`python3` 등)은 PATH에서 찾고, 상대 경로는 저장소 맨 위 기준, 절대 경로는 그대로
- 쓸 파일이 없으면 찾아본 경로와 해결 방법을 담은 FileNotFoundError(launch는 아무것도 띄우기 전에 멈춤)
"""
from __future__ import annotations

import os
import shutil
from pathlib import Path

# 빈 값일 때 찾는 순서(앞이 먼저). 저장소 맨 위 기준
DEFAULT_CANDIDATES = (Path(".venv") / "bin" / "python", Path(".venv-a") / "bin" / "python")
SETUP_DOC = "docs/setup/A_개발환경_설치.md"


def _usable(path: Path) -> bool:
    """실행할 수 있는 파일인지(링크는 따라감)."""
    return path.is_file() and os.access(path, os.X_OK)


def _missing(tried) -> FileNotFoundError:
    """찾아본 경로와 해결 방법을 담은 오류."""
    paths = ", ".join(str(p) for p in tried)
    return FileNotFoundError(
        f"A 인식용 Python을 찾지 못해 아무것도 띄우지 않고 멈춥니다. 찾아본 경로: {paths}. "
        f"해결: {SETUP_DOC} 안내대로 가상환경을 만들거나, a_python:=<Python 경로>로 직접 주거나, "
        f"인식 없이 띄우려면 start_a:=false")


def resolve_a_python(value, root) -> tuple[Path, str]:
    """a_python 값으로 쓸 Python을 고른다. (경로, 고른 까닭 한 줄)을 돌려주고, 없으면 FileNotFoundError."""
    text = str(value or "").strip()
    root = Path(root)

    # 1) 주지 않음: 기본 후보를 차례로 본다
    if not text:
        tried = [root / c for c in DEFAULT_CANDIDATES]
        for path in tried:
            if _usable(path):
                return path, f"A 인식 Python: {path} (a_python 기본값, 찾는 순서 .venv → .venv-a)"
        raise _missing(tried)

    # 2) 이름만 줌: PATH에서 찾는다
    if os.sep not in text and (os.altsep is None or os.altsep not in text):
        found = shutil.which(text)
        if found:
            return Path(found), f"A 인식 Python: {found} (a_python:={text}, PATH에서 찾음)"
        raise _missing([f"PATH의 {text}"])

    # 3) 경로를 줌: 상대 경로는 저장소 맨 위 기준
    path = Path(text).expanduser()
    if not path.is_absolute():
        path = root / path
    if _usable(path):
        return path, f"A 인식 Python: {path} (a_python:={text})"
    raise _missing([path])
