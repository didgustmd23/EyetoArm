#!/usr/bin/env bash
# 통합 실행 측정 1회: 기동 → 준비 확인 → START → 시뮬 SIM_SPAN초 → STOP → 종료 → 자료 모으기.
# 결과 폴더는 scripts/integration_metrics.py로 집계한다. 제품 코드가 아니라 측정 절차의 도구다.
#
# 쓰기: scripts/integration_measure.sh [선택] <worktree> <출력 폴더> <실행 이름>
#   <worktree>   측정할 코드(robot_ws/install까지 빌드된 저장소 사본). 실행 전 <worktree>/logs가 비어 있어야 함
#   --broker-port N   전용 브로커: launch broker:=true mqtt_port:=N, 에이전트 설정 사본도 포트 N.
#                     시작 전에 127.0.0.1:N이 비었는지 보고, 차 있으면 멈춤(종료 코드 5)
#   --mqtt-port N     공용 브로커 포트(기본 1883, --broker-port가 없을 때만 씀)
#   --domain N        ROS_DOMAIN_ID(기본 231). 셸에 남은 값(~/.bashrc 등)은 쓰지 않음
#   --sim-span S      START 뒤 시뮬 초(기본 600)
#   --a-python PATH   A 인식 Python(기본: <worktree>/.venv, 없으면 이 스크립트 저장소의 .venv, 없으면 launch 기본)
#   --agent-config D  에이전트 설정 원본 폴더(기본 <worktree>/robot_ws/src/central_agent/config_warehouse)
#   --ready-s S       준비 확인 벽시계 한도(기본 300)
#   --wall-limit-s S  측정 구간 벽시계 한도(기본 3600)
# 종료 코드: 0 측정 끝(결과는 meta.env의 result), 2 인자 오류, 3 logs가 비어 있지 않음, 4 준비 실패, 5 포트 사용 중,
#           6 중앙 에이전트 START 실패
set -u

usage() { sed -n '2,17p' "$0" | sed 's/^# \{0,1\}//'; }

BROKER_PORT=""
MQTT_PORT=1883
DOMAIN=231
SIM_SPAN_S=600
A_PYTHON=""
AGENT_SRC=""
READY_S=300
WALL_LIMIT_S=3600

# 1. 인자
while [ $# -gt 0 ]; do
    case "$1" in
        --broker-port) BROKER_PORT=$2; shift 2 ;;
        --mqtt-port) MQTT_PORT=$2; shift 2 ;;
        --domain) DOMAIN=$2; shift 2 ;;
        --sim-span) SIM_SPAN_S=$2; shift 2 ;;
        --a-python) A_PYTHON=$2; shift 2 ;;
        --agent-config) AGENT_SRC=$2; shift 2 ;;
        --ready-s) READY_S=$2; shift 2 ;;
        --wall-limit-s) WALL_LIMIT_S=$2; shift 2 ;;
        -h|--help) usage; exit 0 ;;
        --*) echo "모르는 선택: $1" >&2; usage >&2; exit 2 ;;
        *) break ;;
    esac
done

if [ $# -ne 3 ]; then usage >&2; exit 2; fi

for n in "$MQTT_PORT" "$DOMAIN" "$SIM_SPAN_S" "$READY_S" "$WALL_LIMIT_S" ${BROKER_PORT:+"$BROKER_PORT"}; do
    case "$n" in ''|*[!0-9]*) echo "숫자가 아님: $n" >&2; exit 2 ;; esac
done

WT=$(realpath "$1"); OUT=$(realpath -m "$2"); RUN_TAG=$3
TOOLS=$(dirname "$(realpath "$0")")
AGENT_SRC=${AGENT_SRC:-$WT/robot_ws/src/central_agent/config_warehouse}

if [ -z "$A_PYTHON" ]; then
    # 이 스크립트 저장소의 본 작업 트리(worktree면 공통 git 폴더의 부모)
    MAIN_REPO=$(dirname "$(git -C "$TOOLS" rev-parse --path-format=absolute --git-common-dir 2>/dev/null || echo "$TOOLS/../.git")")
    for cand in "$WT/.venv/bin/python" "$MAIN_REPO/.venv/bin/python"; do
        if [ -x "$cand" ]; then A_PYTHON=$cand; break; fi
    done
fi

if [ -n "$BROKER_PORT" ]; then PORT=$BROKER_PORT; else PORT=$MQTT_PORT; fi

mkdir -p "$OUT"
META="$OUT/meta.env"
note() { echo "$(date -Is) $*" | tee -a "$OUT/ctl.log"; }
load() { echo "$(date -Is) $1 uptime: $(uptime)" >> "$OUT/load.log"; ps -eo pid,pcpu,etimes,args --sort=-pcpu | head -15 >> "$OUT/load.log"; }

# 2. 실행 전 상태: 지난 실행의 기록(명령 로그·분류 사건 기록)이 섞이지 않게 빈 logs로 시작
if [ -d "$WT/logs" ] && [ -n "$(ls -A "$WT/logs" 2>/dev/null)" ]; then
    note "worktree logs가 비어 있지 않음: 측정 중단"; exit 3
fi

if [ -n "$BROKER_PORT" ] && ! python3 "$TOOLS/integration_recorder.py" port-free "$BROKER_PORT" >> "$OUT/ctl.log" 2>&1; then
    note "포트 $BROKER_PORT를 이미 누가 씀: 측정 중단"; echo "result=PORT_IN_USE" >> "$META"; exit 5
fi

mkdir -p "$WT/logs"
{
    echo "commit=$(git -C "$WT" rev-parse HEAD)"
    echo "dirty=$(git -C "$WT" status --porcelain --untracked-files=no | wc -l)"
    echo "run_tag=$RUN_TAG"; echo "sim_span_s=$SIM_SPAN_S"; echo "host=$(hostname)"; echo "nproc=$(nproc)"
    echo "mqtt_port=$PORT"; echo "dedicated_broker=$([ -n "$BROKER_PORT" ] && echo 1 || echo 0)"
} > "$META"
load "before"

# 3. 환경: ROS Jazzy와 측정 worktree 빌드만(셸의 다른 작업 공간·도메인은 덮어씀)
set +u
source /opt/ros/jazzy/setup.bash
source "$WT/robot_ws/install/setup.bash"
set -u
export ROS_DOMAIN_ID=$DOMAIN
export GZ_PARTITION=eyetoarm_metrics_${RUN_TAG}
# launch가 자식에게 주는 값과 같아야 명령줄 도구(ros2 service call 등)와 기록기가 노드를 찾는다
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export FASTRTPS_DEFAULT_PROFILES_FILE="$WT/config/dds/fastdds_large_image.xml"
export RCUTILS_COLORIZED_OUTPUT=0
if [ -e /dev/dxg ]; then
    export GALLIUM_DRIVER=d3d12
    export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
fi
echo "ros_domain_id=$ROS_DOMAIN_ID" >> "$META"; echo "gz_partition=$GZ_PARTITION" >> "$META"

# 4. 기동(전용 브로커면 포트를 바꾼 에이전트 설정 사본을 넘김)
CMD=(ros2 launch scripts/integration_stack.launch.py gui:=false run_mode:=single init_command_log:=true)
if [ -n "$A_PYTHON" ]; then CMD+=("a_python:=$A_PYTHON"); fi
if [ -n "$BROKER_PORT" ]; then
    AGENT_COPY=$(python3 "$TOOLS/integration_recorder.py" agent-config "$AGENT_SRC" "$OUT/agent_config" "$BROKER_PORT") \
        || { note "에이전트 설정 사본 실패"; echo "result=SETUP_FAILED" >> "$META"; rmdir "$WT/logs" 2>/dev/null; exit 2; }
    CMD+=(broker:=true "mqtt_port:=$BROKER_PORT" "agent_config_dir:=$AGENT_COPY")
else
    CMD+=("mqtt_port:=$MQTT_PORT")
fi
echo "launch_cmd=${CMD[*]}" >> "$META"
cd "$WT"
note "기동: ${CMD[*]}"
echo "launch_wall=$(date +%s.%N)" >> "$META"
setsid "${CMD[@]}" > "$OUT/launch.log" 2>&1 &
LAUNCH_PID=$!
echo "launch_pid=$LAUNCH_PID" >> "$META"

setsid python3 "$TOOLS/integration_recorder.py" record "$OUT" > "$OUT/recorder.log" 2>&1 &
REC_PID=$!

# 전용 브로커는 launch가 띄우므로 뜰 때까지 기다렸다가 받는다(최대 60 s)
if [ -n "$BROKER_PORT" ]; then
    for i in $(seq 1 60); do
        python3 "$TOOLS/integration_recorder.py" port-free "$BROKER_PORT" > /dev/null 2>&1 || break
        sleep 1
    done
fi
setsid mosquitto_sub -h 127.0.0.1 -p "$PORT" -t '#' -v -F '{"wall":%U,"topic":"%t","payload":%p}' > "$OUT/mqtt.jsonl" 2> "$OUT/mqtt.err" &
MQ_PID=$!

stop_all() {
    note "끄기: launch SIGINT"
    kill -INT -- -$LAUNCH_PID 2>/dev/null
    for i in $(seq 1 90); do kill -0 $LAUNCH_PID 2>/dev/null || break; sleep 1; done
    if kill -0 $LAUNCH_PID 2>/dev/null; then note "90 s 안에 안 끝남: SIGTERM"; kill -TERM -- -$LAUNCH_PID; sleep 10; fi
    echo "launch_exit_wall=$(date +%s.%N)" >> "$META"
    kill -INT $REC_PID $MQ_PID 2>/dev/null; sleep 2; kill -TERM $REC_PID $MQ_PID 2>/dev/null
}

finish() {
    # 자료 모으기: worktree logs 전체를 옮겨 다음 실행은 빈 logs로 시작, 남은 프로세스를 적음
    mv "$WT/logs" "$OUT/wt_logs"
    sleep 3
    pgrep -af "$GZ_PARTITION|gz sim|ros2 launch|integration_recorder|mosquitto_sub|mosquitto -c $WT" > "$OUT/leftover.txt" || true
    note "끝. 남은 프로세스 $(wc -l < "$OUT/leftover.txt")줄"
}

# 5. 준비 확인: Nav2 활성 줄과 분류 시작 서비스
READY=0
for i in $(seq 1 "$READY_S"); do
    if ! kill -0 $LAUNCH_PID 2>/dev/null; then note "launch가 먼저 끝남"; break; fi
    if grep -q "lifecycle_manager_navigation.*Managed nodes are active" "$OUT/launch.log" \
       && ros2 service list 2>/dev/null | grep -q "^/c_sort_goal_receiver/start_run$"; then READY=1; break; fi
    sleep 1
done
if [ $READY -ne 1 ]; then
    note "준비 실패"; echo "result=NOT_READY" >> "$META"; stop_all; load "after"; finish; exit 4
fi
note "준비됨, 10 s 더 기다림"; sleep 10
echo "ready_wall=$(date +%s.%N)" >> "$META"

# 6. START(중앙 에이전트 → 분류)
sim_now() { tail -1 "$OUT/clock.csv" | cut -d, -f2; }
# agent_cmd는 MQTT로 보내므로 이번 실행의 브로커 포트를 꼭 넘긴다(기본 1883이면 전용 브로커의 E가 못 받음)
AGENT_CMD=(ros2 run central_agent agent_cmd --host 127.0.0.1 --port "$PORT")
note "중앙 START"; "${AGENT_CMD[@]}" START >> "$OUT/ctl.log" 2>&1
AGENT_RC=$?
echo "agent_start_rc=$AGENT_RC" >> "$META"
if [ $AGENT_RC -ne 0 ]; then
    # E가 START를 받지 못하면 분류 목표가 모두 구역 잠금 거부로 끝나 측정이 무의미하다
    note "중앙 START 실패: 측정 중단"; echo "result=AGENT_START_FAILED" >> "$META"; stop_all; load "after"; finish; exit 6
fi
note "분류 START"; echo "start_wall=$(date +%s.%N)" >> "$META"; echo "start_sim=$(sim_now)" >> "$META"
timeout 30 ros2 service call /c_sort_goal_receiver/start_run std_srvs/srv/Trigger >> "$OUT/ctl.log" 2>&1
echo "sort_start_rc=$?" >> "$META"
load "after_start"

# 7. 시뮬 SIM_SPAN_S초 동안 개입 없음, 5분마다 부하 기록
START_SIM=$(grep '^start_sim=' "$META" | cut -d= -f2)
END_SIM=$(python3 -c "print($START_SIM + $SIM_SPAN_S)")
note "끝낼 시뮬 시각 $END_SIM"
T0=$(date +%s)
while :; do
    NOW=$(sim_now)
    if python3 -c "import sys; sys.exit(0 if $NOW >= $END_SIM else 1)"; then break; fi
    if ! kill -0 $LAUNCH_PID 2>/dev/null; then note "launch가 도중에 끝남"; echo "result=LAUNCH_DIED" >> "$META"; break; fi
    if [ $(( $(date +%s) - T0 )) -gt "$WALL_LIMIT_S" ]; then note "벽시계 한도 초과"; echo "result=WALL_TIMEOUT" >> "$META"; break; fi
    if [ $(( ($(date +%s) - T0) % 300 )) -lt 2 ]; then load "during"; fi
    sleep 1
done

# 8. STOP(분류 → 중앙 에이전트) 뒤 15 s 기다렸다 끄기
note "분류 STOP"; echo "stop_wall=$(date +%s.%N)" >> "$META"; echo "stop_sim=$(sim_now)" >> "$META"
timeout 30 ros2 service call /c_sort_goal_receiver/stop_run std_srvs/srv/Trigger >> "$OUT/ctl.log" 2>&1
note "중앙 STOP"; "${AGENT_CMD[@]}" STOP >> "$OUT/ctl.log" 2>&1; echo "agent_stop_rc=$?" >> "$META"
sleep 15
load "before_shutdown"
stop_all
grep -q '^result=' "$META" || echo "result=OK" >> "$META"
finish
