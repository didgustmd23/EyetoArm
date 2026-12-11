"""C TCP 서버를 띄우는 launch 공통 부분: 명령 로그 초기화 인자(init_command_log)를 처리한다.

근거(TCP 명세서 §7.5·§7.8, C 로봇서버 상세설계 §9):
- 서버는 명령 로그(logs/command_log.jsonl)가 없으면 최초 실행으로 자동 판단하지 않고 RECOVERY_FAILED로 보류한다.
- 새 로그는 서버의 TCP 명령이나 자동 동작이 아니라, 서버 밖에서 실행하는 별도 명령으로 명시적으로 만든다.

그래서 이 인자는 기본값이 false이고, 운영자가 실행 명령에 init_command_log:=true를 직접 적었을 때만
서버보다 먼저 `tcp_server --initialize-command-log-if-missing`을 따로 실행한다. 이 명령은
- 그 자리에 아무것도 없을 때만 빈 로그를 만들고,
- 이미 있으면(비었든 손상됐든) 건드리지 않는다. 손상 로그는 서버 시작 점검에서 지금처럼 RECOVERY_FAILED가 된다.
초기화 명령이 끝난 뒤(성공·실패 모두) 서버를 띄운다. 초기화에 실패하면 서버는 RECOVERY_FAILED로 남는다(§7.8).
"""
from __future__ import annotations

from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.conditions import evaluate_condition_expression
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration

ARG = "init_command_log"
INIT_FLAG = "--initialize-command-log-if-missing"
DESCRIPTION = ("true면 TCP 서버보다 먼저 명령 로그가 없을 때만 빈 로그를 만든다(이미 있으면 손상 포함 건드리지 않음). "
               "새 작업 폴더·새 PC 최초 실행용. 기록 유실이 의심되면 켜지 말고 명세서 §7.8 수동 절차를 따름")


def declare_argument() -> DeclareLaunchArgument:
    """init_command_log 인자 선언(기본 false)."""
    return DeclareLaunchArgument(ARG, default_value="false", description=DESCRIPTION)


def tcp_server_actions(context, cmd: list[str], **process_kwargs) -> list:
    """init_command_log 값에 따라 TCP 서버 실행 동작 목록을 만든다.

    false: 서버 하나(지금 동작 그대로). true: 같은 실행 파일·작업 폴더로 초기화 명령을 먼저 돌리고,
    그 프로세스가 끝나면 서버를 띄운다. 같은 cmd·cwd를 쓰므로 서버와 초기화가 같은 설정 파일의 로그 경로를 본다.
    값이 true/false가 아니면 launch를 멈춘다(오타로 조용히 꺼지지 않게).
    """
    on = evaluate_condition_expression(context, [LaunchConfiguration(ARG)])

    server = ExecuteProcess(cmd=list(cmd), **process_kwargs)
    if not on:
        return [server]

    init = ExecuteProcess(cmd=[*cmd, INIT_FLAG], name="command_log_init", **process_kwargs)
    return [init, RegisterEventHandler(OnProcessExit(target_action=init, on_exit=[server]))]


def tcp_server_action(cmd: list[str], **process_kwargs) -> OpaqueFunction:
    """launch 목록에 바로 넣는 형태. 인자 값은 실행할 때 읽는다."""
    return OpaqueFunction(function=lambda context: tcp_server_actions(context, cmd, **process_kwargs))
