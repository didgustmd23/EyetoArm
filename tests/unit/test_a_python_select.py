"""scripts/a_python_select.py 단위시험(#657): A 인식 Python을 .venv → .venv-a 순서로 고르고, 없으면 해결 방법과 함께 멈춘다.

임시 폴더를 저장소 맨 위로 삼아 시험하고, 실제 저장소 .venv에는 기대지 않는다.
"""
import importlib.util
from pathlib import Path

import pytest

_ROOT = Path(__file__).resolve().parents[2]


def _module():
    """고르기 모듈을 파일 경로로 불러온다(ROS 불필요)."""
    spec = importlib.util.spec_from_file_location("a_python_select_under_test", _ROOT / "scripts" / "a_python_select.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _python(root, venv):
    """root/<venv>/bin/python에 실행할 수 있는 빈 파일을 만들어 경로를 돌려준다."""
    path = root / venv / "bin" / "python"
    path.parent.mkdir(parents=True)
    path.write_text("#!/bin/sh\n", encoding="utf-8")
    path.chmod(0o755)
    return path


def test_only_venv(tmp_path):
    """.venv만 있으면 .venv를 고르고, 고른 까닭에 경로가 들어간다(예전 기본값과 같은 동작)."""
    venv = _python(tmp_path, ".venv")

    path, note = _module().resolve_a_python("", tmp_path)

    assert path == venv
    assert str(venv) in note


def test_only_venv_a(tmp_path):
    """.venv가 없고 .venv-a만 있으면(설치 안내대로 만든 PC) .venv-a를 고른다."""
    venv_a = _python(tmp_path, ".venv-a")

    path, note = _module().resolve_a_python("  ", tmp_path)

    assert path == venv_a
    assert ".venv-a" in note


def test_both_prefers_venv(tmp_path):
    """둘 다 있으면 .venv를 먼저 쓴다."""
    venv = _python(tmp_path, ".venv")
    _python(tmp_path, ".venv-a")

    assert _module().resolve_a_python("", tmp_path)[0] == venv


def test_none_stops_with_paths_and_fixes(tmp_path):
    """둘 다 없으면 찾아본 두 경로와 해결 방법(설치 안내·a_python·start_a:=false)을 담아 멈춘다."""
    mod = _module()

    with pytest.raises(FileNotFoundError) as err:
        mod.resolve_a_python("", tmp_path)

    msg = str(err.value)
    assert str(tmp_path / ".venv" / "bin" / "python") in msg
    assert str(tmp_path / ".venv-a" / "bin" / "python") in msg
    for fix in (mod.SETUP_DOC, "a_python:=", "start_a:=false"):
        assert fix in msg


def test_given_missing_path_stops(tmp_path):
    """준 경로(절대·저장소 기준 상대)가 없으면 기본 후보가 있어도 그 경로를 알리며 멈춘다."""
    mod = _module()
    _python(tmp_path, ".venv")

    with pytest.raises(FileNotFoundError, match="no_such"):
        mod.resolve_a_python(str(tmp_path / "no_such" / "python"), tmp_path)

    with pytest.raises(FileNotFoundError) as err:
        mod.resolve_a_python("venvs/no_such/bin/python", tmp_path)
    assert str(tmp_path / "venvs" / "no_such" / "bin" / "python") in str(err.value)


def test_given_relative_path_from_repo_top(tmp_path):
    """준 상대 경로는 저장소 맨 위 기준으로 푼다."""
    other = _python(tmp_path, "venvs/a")

    assert _module().resolve_a_python("venvs/a/bin/python", tmp_path)[0] == other


def test_not_executable_is_missing(tmp_path):
    """실행 권한이 없는 파일은 없는 것으로 본다."""
    path = _python(tmp_path, ".venv")
    path.chmod(0o644)

    with pytest.raises(FileNotFoundError):
        _module().resolve_a_python("", tmp_path)


def test_bare_name_uses_path(tmp_path, monkeypatch):
    """경로 구분자 없는 이름은 PATH에서 찾고, PATH에 없으면 멈춘다."""
    bindir = tmp_path / "bin"
    bindir.mkdir()
    exe = bindir / "mypython"
    exe.write_text("#!/bin/sh\n", encoding="utf-8")
    exe.chmod(0o755)
    monkeypatch.setenv("PATH", str(bindir))
    mod = _module()

    assert mod.resolve_a_python("mypython", tmp_path)[0] == exe
    with pytest.raises(FileNotFoundError, match="PATH의 nosuchpython"):
        mod.resolve_a_python("nosuchpython", tmp_path)
