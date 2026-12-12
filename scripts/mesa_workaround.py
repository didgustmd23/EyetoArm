"""Mesa 우회(#765) 공통 처리: Gazebo를 띄우는 launch가 함께 쓰는 MESA_EXTENSION_OVERRIDE 설정.

Mesa d3d12(WSL)의 명령 서명(multi-draw-indirect) 누수로 Gazebo 서버·화면 RSS가 1분에 수십~100 MB씩 늘었다
(#760: 우회 없음 +53~100 MB/분, 우회 켬 +5~6 MB/분). Mesa 26.2.7·26.3.1에서 고쳐졌고 우리 환경은 25.2.8이라,
두 확장을 숨겨 OpenGL 3.3으로 그리게 한다. 영상·비전·실시간 비율은 #760에서 차이 없음.

쓰는 곳: scripts/integration_stack.launch.py, scripts/sim_sort_cell.launch.py. 둘 다 launch 인자
mesa_mdi_workaround(기본 true)를 받아 mesa_actions()에 넘긴다. 통합 실행이 분류 셀을 포함해 띄우면 두 번 불리지만,
바깥 launch가 먼저 넣은 값이 안쪽에서는 「이미 있는 값」으로 보여 그대로 두므로 결과가 같다.
"""

import os

from launch.actions import LogInfo, SetEnvironmentVariable

MESA_OVERRIDE_ENV = "MESA_EXTENSION_OVERRIDE"
MESA_MDI_WORKAROUND = "-GL_ARB_multi_draw_indirect -GL_ARB_draw_indirect"
ARG_NAME = "mesa_mdi_workaround"
ARG_DESCRIPTION = ("#765: true면 셸에 MESA_EXTENSION_OVERRIDE가 없을 때만 multi-draw-indirect 두 확장을 숨김"
                   "(Mesa d3d12 누수 우회, OpenGL 3.3). 셸 값이 있으면 그대로 둠. false = 이 변수를 건드리지 않음")


def mesa_actions(enabled, environ=None):
    """Mesa 우회 환경 동작과 시작 기록 한 줄을 돌려준다.

    enabled가 참이고 환경에 MESA_EXTENSION_OVERRIDE가 없을 때만 우회 값을 넣는다. 이미 있으면(빈 값 포함) 덮지 않는다:
    셸에서 사용자가 정한 값이거나, 이 launch를 포함한 바깥 launch가 먼저 넣은 값이다. 거짓이면 변수를 건드리지 않는다.
    environ을 비우면 지금 프로세스 환경(launch가 SetEnvironmentVariable로 바꾸는 바로 그 환경)을 본다.
    """
    environ = os.environ if environ is None else environ

    # 1) 끔: 변수를 건드리지 않고 껐다는 기록만
    if not enabled:
        return [LogInfo(msg=f"Mesa 우회 끔({ARG_NAME}:=false): {MESA_OVERRIDE_ENV} 건드리지 않음")]

    # 2) 이미 있음: 셸 값 또는 바깥 launch가 넣은 값을 그대로 둔다
    if MESA_OVERRIDE_ENV in environ:
        current = environ[MESA_OVERRIDE_ENV]
        source = "바깥 launch 또는 셸이 넣은 우회 값" if current == MESA_MDI_WORKAROUND else "셸의 값"
        return [LogInfo(msg=f"Mesa 우회: {source} {MESA_OVERRIDE_ENV}={current!r} 그대로 둠")]

    # 3) 없음: 우회 값을 넣는다
    return [SetEnvironmentVariable(MESA_OVERRIDE_ENV, MESA_MDI_WORKAROUND),
            LogInfo(msg=f"Mesa 우회 켬: {MESA_OVERRIDE_ENV}={MESA_MDI_WORKAROUND!r}")]
