"""#719 명령 로그 초기화: `--initialize-command-log-if-missing`가 없을 때만 빈 로그를 만들고 있으면 덮지 않는지 확인한다.

근거: TCP 명세서 §7.5(파일 없음·손상 = RECOVERY_FAILED, 자동 판단 금지), §7.8(서버 밖 명시적 초기화),
C 로봇서버 상세설계 §9. 모든 파일은 임시 폴더에서만 만든다(저장소 logs/는 건드리지 않음).
"""
import asyncio
import json
import os
import sys

import pytest

from robot_server_package import tcp_server
from robot_server_package.command_log import CommandLog, CommandLogError, CommandLogExistsError
from robot_server_package.tcp_server import TcpServer

_WORKSPACE = {"x": (-1000, 1000), "y": (-1000, 1000)}


def _ready():
    """준비 상태 대역: C 쪽 다른 조건은 모두 준비됨."""
    return {"robot_ready": True, "not_ready_reasons": [], "active_command_id": None}


async def _execute(request, report, cancel):
    """MOVE 실행기 대역(준비 응답에 ROS_DISCONNECTED가 붙지 않게만 둔다)."""
    await report("FAILED", stage="PLANNING", code="PLAN_FAILED")


def _readiness(log_path):
    """그 로그 경로로 서버를 만들어 시작 직후 준비 응답을 돌려준다(수신은 열지 않음)."""
    async def body():
        server = TcpServer(readiness_provider=_ready, command_log_path=log_path, workspace_mm=_WORKSPACE,
                           move_executor=_execute)
        try:
            return server._readiness()
        finally:
            await server.close()

    return asyncio.run(body())


def _run_main(monkeypatch, tmp_path, log_path, *flags):
    """임시 설정 파일(command_log_path = log_path)로 tcp_server main()을 실행한다."""
    config = tmp_path / "client.json"
    config.write_text(json.dumps({"tcp": {"command_log_path": str(log_path)}}), encoding="utf-8")
    monkeypatch.setattr(sys, "argv", ["tcp_server", "--config", str(config), *flags])

    tcp_server.main()


def test_missing_log_without_init_stays_recovery_failed(tmp_path):
    """초기화 인자를 끈 지금 동작: 로그 파일이 없으면 서버는 RECOVERY_FAILED로 보류한다(§7.5)."""
    log = tmp_path / "logs" / "command_log.jsonl"

    status = _readiness(log)

    assert status == {"robot_ready": False, "not_ready_reasons": ["RECOVERY_FAILED"], "active_command_id": None}
    assert not log.exists()


def test_initialize_if_missing_creates_empty_log_then_server_is_ready(tmp_path):
    """파일 없음 + 초기화: 빈 로그(부모 폴더 포함)를 만들고 True, 그 뒤 서버는 RECOVERY_FAILED 없이 준비됨."""
    log = tmp_path / "logs" / "command_log.jsonl"

    created = CommandLog.initialize_if_missing(log)
    status = _readiness(log)

    assert created is True
    assert log.is_file() and log.read_bytes() == b""
    assert status == {"robot_ready": True, "not_ready_reasons": [], "active_command_id": None}


@pytest.mark.parametrize("content", [
    b'{"seq": 1}\n',                      # 정상처럼 보이는 기존 기록
    b"",                                  # 이미 초기화된 빈 로그
    b"not json\n",                        # 손상
    b'{"seq": 1',                         # 마지막 줄 LF 없음(일부만 남음)
])
def test_initialize_if_missing_never_overwrites_existing_file(tmp_path, content):
    """파일이 이미 있으면 내용·수정 시각·inode를 그대로 두고 False를 돌려준다."""
    log = tmp_path / "command_log.jsonl"
    log.write_bytes(content)
    os.utime(log, ns=(1_000_000_000, 1_000_000_000))
    before = log.stat()

    created = CommandLog.initialize_if_missing(log)

    after = log.stat()
    assert created is False
    assert log.read_bytes() == content
    assert (after.st_ino, after.st_mtime_ns, after.st_size) == (before.st_ino, before.st_mtime_ns, before.st_size)


def test_corrupted_log_still_recovery_failed_after_initialize_if_missing(tmp_path):
    """손상 로그는 초기화 명령이 건드리지 않으므로 서버 시작 점검에서 지금처럼 RECOVERY_FAILED가 된다."""
    log = tmp_path / "command_log.jsonl"
    log.write_bytes(b"not json\n")

    CommandLog.initialize_if_missing(log)
    status = _readiness(log)

    assert status["not_ready_reasons"] == ["RECOVERY_FAILED"]
    assert log.read_bytes() == b"not json\n"


def test_initialize_if_missing_leaves_directory_alone(tmp_path):
    """그 자리에 폴더가 있어도 지우거나 덮지 않고 False를 돌려준다(서버는 그 뒤 RECOVERY_FAILED)."""
    as_dir = tmp_path / "command_log.jsonl"
    as_dir.mkdir()

    created = CommandLog.initialize_if_missing(as_dir)

    assert created is False
    assert as_dir.is_dir()
    assert _readiness(as_dir)["not_ready_reasons"] == ["RECOVERY_FAILED"]


def test_initialize_strict_still_refuses_existing_file(tmp_path):
    """기존 `--initialize-command-log`의 동작(있으면 오류)은 바뀌지 않았고, 오류는 CommandLogError 계열이다."""
    log = tmp_path / "command_log.jsonl"
    log.write_bytes(b"keep\n")

    with pytest.raises(CommandLogExistsError):
        CommandLog.initialize(log)

    assert issubclass(CommandLogExistsError, CommandLogError)
    assert log.read_bytes() == b"keep\n"


def test_initialize_if_missing_refuses_windows_mount(tmp_path):
    """WSL 리눅스 파일 시스템이 아닌 /mnt/ 경로는 초기화하지 않고 오류를 낸다(기존 규칙 그대로)."""
    with pytest.raises(CommandLogError):
        CommandLog.initialize_if_missing("/mnt/c/eyetoarm_719_never/command_log.jsonl")


def test_cli_if_missing_creates_then_leaves_existing(monkeypatch, tmp_path):
    """서버 실행 파일 옵션: 없으면 만들고 서버는 띄우지 않고 끝남, 두 번째 실행은 기존 파일을 그대로 둔다."""
    log = tmp_path / "logs" / "command_log.jsonl"

    _run_main(monkeypatch, tmp_path, log, "--initialize-command-log-if-missing")
    assert log.read_bytes() == b""

    log.write_bytes(b'{"seq": 1}\n')
    _run_main(monkeypatch, tmp_path, log, "--initialize-command-log-if-missing")
    assert log.read_bytes() == b'{"seq": 1}\n'


def test_cli_strict_initialize_on_existing_exits_with_error(monkeypatch, tmp_path):
    """기존 `--initialize-command-log`는 파일이 있으면 종료 코드 2로 멈추고 파일을 그대로 둔다."""
    log = tmp_path / "command_log.jsonl"
    log.write_bytes(b"keep\n")

    with pytest.raises(SystemExit) as exc:
        _run_main(monkeypatch, tmp_path, log, "--initialize-command-log")

    assert exc.value.code == 2
    assert log.read_bytes() == b"keep\n"


def test_cli_two_init_flags_together_are_rejected(monkeypatch, tmp_path):
    """두 초기화 옵션을 함께 주면 인자 오류로 멈추고 아무 파일도 만들지 않는다."""
    log = tmp_path / "command_log.jsonl"

    with pytest.raises(SystemExit) as exc:
        _run_main(monkeypatch, tmp_path, log, "--initialize-command-log", "--initialize-command-log-if-missing")

    assert exc.value.code == 2
    assert not log.exists()
