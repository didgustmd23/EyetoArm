#!/usr/bin/env bash
# 창고 v1 후보 격리 Nav2·AMCL 시험 (D, builder2, 2026-12-08). 운영 설정·Git·다른 창은 건드리지 않음.
#
#   bash run_nav2_v1.sh --map <sort_warehouse_racks_v1.yaml> [--mask <keepout.yaml> | --no-keepout]   # 기본 = dry-run
#   bash run_nav2_v1.sh --map … --mask … --go        # main 승인 뒤에만: 헤드리스 Gazebo + Nav2 를 띄우고 시험
#   선택: --domain 92 (ROS_DOMAIN_ID)  --laps 1  --settle 3  --allow-map-id <id>  --keep-up(끝나도 안 내림)
#
# 하는 일(모두 outputs/warehouse_slam_v1/nav2/runs/<시각>/ 아래에만 씀):
#   0. 정적 check(그래프·여유·자리-월드), align(지도·마스크와 node·edge), 시험 월드 사본(Sensors, amr1 제거, 셀 파레트 둠),
#      B params 사본 + 전역 costmap 에만 KeepoutFilter(B-17: 지역은 원본 그대로), manifest.json
#      (지도·마스크·월드·params md5, map_id, lidar_z, git HEAD, 도메인·파티션, 로봇, 파레트, 시작 자세)
#   --go 일 때만:
#   1. scripts/sim_sort_cell.launch.py gui:=false world:=<사본>   (팔 포함, run02·record 와 같은 방식)
#   2. 로봇 = 지도 기록과 같은 라이다 0.06 m 사본(record/robot/amr_lowdeck_lidar06): d_map_odom_grid.spawn_wrapper_text
#      로 만든 amr_spawn 감싼 launch(record 와 같은 방식, A 파일 안 고침). 0.04 기본 로봇은 쓰지 않음
#   3. scripts/amr_nav2.launch.py spawn:=false map:= params_file:=<사본> docks:=candidate_docks.yaml
#      x,y,yaw = AISLE_B_L(−6.225, 2.80, +π/2) — 로봇 생성 자세 = AMCL 초기 자세(B launch 방식, 시작 한 번뿐. 목표·지도에 정답 주입 없음).
#      B 인식기·외곽 전환은 끔(주행·AMCL 만)
#   4. keepout: filter_mask_server + costmap_filter_info_server + lifecycle_manager_filters (/amr1)
#   5. gate(wh_nav2_v1.py gate): 지도 lidar_z·map_id, Gazebo 스캔 z, TF lidar z, lifecycle, 전역 filters·지역 없음,
#      filter_info 구독자 = 전역뿐, 전역 costmap 에 마스크 실제 반영, 지역에 없음 → 하나라도 FAIL 이면 시험 안 함
#   6. wh_nav2_v1.py plan (edge·검증 쌍마다 계획만, 외곽 정확 검사) → plan.json
#   7. wh_nav2_trial.py trial (TOUR 주행, 원자료) → trial/ ;  8. analyse → trial/analyse.json
#   보정이 필요하면 이 run 의 params 사본만 고쳐 새 run 으로(원본 결과 보존, 평가 기준 완화 금지)
#   끝나면(또는 오류·Ctrl-C) 이 스크립트가 setsid 로 띄운 프로세스 그룹만 내림. 다른 프로세스는 건드리지 않음.
set -eo pipefail
N="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$N/../../../../.." && pwd)"   # nav2 → warehouse_slam_v1 → map_coords → logistics → evaluation → repo
AMCL_COMP=0 TRIAL_OPTS="" AMCL_PROFILE="" MAP="" MASK="" NO_KEEPOUT=0 GO=0 DOMAIN=92 LAPS=1 SETTLE=3 ALLOW_ID="" KEEP_UP=0
while (($#)); do
  case "$1" in
    --map) MAP="$2"; shift 2 ;;
    --mask) MASK="$2"; shift 2 ;;
    --no-keepout) NO_KEEPOUT=1; shift ;;
    --go) GO=1; shift ;;
    --domain) DOMAIN="$2"; shift 2 ;;
    --laps) LAPS="$2"; shift 2 ;;
    --settle) SETTLE="$2"; shift 2 ;;
    --allow-map-id) ALLOW_ID="$2"; shift 2 ;;
    --keep-up) KEEP_UP=1; shift ;;
    --trial-opts) TRIAL_OPTS="$2"; shift 2 ;;
    --amcl-map-comp) AMCL_COMP=1; shift ;;
    --amcl-profile) AMCL_PROFILE="$(cd "$(dirname "$2")" && pwd)/$(basename "$2")"; shift 2 ;;
    -h|--help) sed -n 2,22p "$0"; exit 0 ;;
    *) echo "모르는 인자: $1" >&2; exit 2 ;;
  esac
done
log() { printf '[run_nav2_v1] %s\n' "$*"; }
die() { log "멈춤: $*"; exit 1; }

[[ -n "$MAP" ]] || die "--map <지도.yaml> 필요 (계획 위치 evaluation/logistics/map_coords/warehouse_slam_v1/map/)"
[[ -f "$MAP" ]] || die "지도 없음: $MAP (지도 v1 완성 전에는 정적 check 만: python3 $N/wh_nav2_v1.py check)"
MAP="$(cd "$(dirname "$MAP")" && pwd)/$(basename "$MAP")"
MAP_ID="$(basename "$MAP" .yaml)"
WANT_ID="${ALLOW_ID:-sort_warehouse_racks_v1}"
[[ "$MAP_ID" == "$WANT_ID" ]] || die "map_id(파일 이름) $MAP_ID ≠ $WANT_ID (다른 지도면 --allow-map-id $MAP_ID)"
MAP_IMG="$(dirname "$MAP")/$(python3 -c 'import sys,yaml;print(yaml.safe_load(open(sys.argv[1]))["image"])' "$MAP")"
[[ -f "$MAP_IMG" ]] || die "지도 그림 없음: $MAP_IMG"
if ((NO_KEEPOUT)); then MASK=""; else
  [[ -n "$MASK" ]] || die "--mask <keepout.yaml>(builder3) 또는 --no-keepout 중 하나"
  [[ -f "$MASK" ]] || die "마스크 없음: $MASK"
  MASK="$(cd "$(dirname "$MASK")" && pwd)/$(basename "$MASK")"
  python3 - "$MAP" "$MASK" <<'E' || die "마스크 격자가 지도와 다름(해상도·원점·크기)"
import sys, yaml, pathlib
def hdr(y):
    d = yaml.safe_load(open(y)); img = pathlib.Path(y).parent / d["image"]; b = img.read_bytes().split(b"\n")
    wh = [l for l in b[1:6] if not l.startswith(b"#")][0].split()
    return d["resolution"], [round(v, 4) for v in d["origin"][:2]], tuple(int(v) for v in wh)
a, b = hdr(sys.argv[1]), hdr(sys.argv[2]); print("map", a, "mask", b); sys.exit(0 if a == b else 1)
E
fi

STAMP="$(date +%Y%m%d_%H%M%S)"
RUN="$REPO/outputs/warehouse_slam_v1/nav2/runs/$STAMP"
mkdir -p "$RUN"
export ROS_DOMAIN_ID="$DOMAIN" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION="wh_v1_nav2_$STAMP"
export ROS_LOG_DIR="$RUN/ros_log" PYTHONDONTWRITEBYTECODE=1
export GZ_SIM_RESOURCE_PATH="$REPO/simulation/rack_preview/models:$REPO/simulation/models"
START_X=-6.225 START_Y=2.80 START_YAW=1.5708
LIDAR_Z=0.06
ROBOT_SDF="$N/../record/robot/amr_lowdeck_lidar06/model.sdf"
[[ -f "$ROBOT_SDF" ]] || die "라이다 0.06 사본 없음: $ROBOT_SDF"
PY=python3

log "run $RUN (domain $ROS_DOMAIN_ID, partition $GZ_PARTITION, $([[ $GO == 1 ]] && echo GO || echo dry-run))"
$PY "$N/wh_nav2_v1.py" check --out "$RUN/static" > "$RUN/check.txt" 2>&1 || { tail -5 "$RUN/check.txt"; die "정적 check FAIL ($RUN/check.txt)"; }
tail -1 "$RUN/check.txt"
$PY "$N/wh_nav2_v1.py" align --map "$MAP" ${MASK:+--mask "$MASK"} --json "$RUN/align.json" > "$RUN/align.txt" 2>&1 || \
  { tail -3 "$RUN/align.txt"; die "지도·마스크 정렬 FAIL ($RUN/align.txt)"; }
tail -1 "$RUN/align.txt"
MAP_LZ="$($PY -c 'import sys; sys.path.insert(0, sys.argv[1]); import wh_nav2_v1 as W; print(W.map_meta(sys.argv[2])["lidar_z"])' "$N" "$MAP")"
[[ "$MAP_LZ" == "0.06" ]] || die "지도 lidar_z $MAP_LZ ≠ 0.06 (지도 pgm 주석). 시험 로봇과 다른 높이의 지도"
WRAP="$RUN/spawn_lidar06.launch.py"
$PY - "$REPO/scripts" "$ROBOT_SDF" "$LIDAR_Z" "$WRAP" <<'E'
import importlib.util, sys
sys.dont_write_bytecode = True
spec = importlib.util.spec_from_file_location("d_map_odom_grid", sys.argv[1] + "/d_map_odom_grid.py")
G = importlib.util.module_from_spec(spec); spec.loader.exec_module(G)
open(sys.argv[4], "w").write(G.spawn_wrapper_text(sys.argv[2], float(sys.argv[3])))
E
WORLD_GEN="$($PY "$N/wh_nav2_v1.py" world --out "$RUN/world/sort_warehouse_racks_nav2.sdf")"
AMCL_MAP=""; ((AMCL_COMP)) && AMCL_MAP="$RUN/params/amcl_map_compensated.yaml"
((AMCL_COMP)) && [[ -z "$MASK" ]] && die "--amcl-map-comp 는 keepout 서버 묶음으로 띄움 → --mask 필요"
$PY "$N/wh_nav2_v1.py" params ${MASK:+--mask "$MASK"} ${AMCL_PROFILE:+--amcl-profile "$AMCL_PROFILE"} \
  $( ((AMCL_COMP)) && echo --amcl-map-comp "$MAP") --out "$RUN/params" > /dev/null
[[ -n "$AMCL_PROFILE" ]] && cp "$AMCL_PROFILE" "$RUN/params/"
PARAMS="$RUN/params/amr_nav2_params_wh_v1.yaml"
FILTERS="$RUN/params/keepout_filter_servers.yaml"
TOUR_NAME="$(sed -n 's/.*--tour[ =]\([a-z0-9_]*\).*/\1/p' <<<"$TRIAL_OPTS")"; TOUR_NAME="${TOUR_NAME:-full}"
$PY "$N/wh_nav2_v1.py" goals --list --tour "$TOUR_NAME" > "$RUN/goals.txt"   # 실제로 보낼 경로(--tour)
$PY - "$RUN/manifest.json" <<E
import hashlib, json, subprocess, sys
md5 = lambda p: hashlib.md5(open(p, "rb").read()).hexdigest() if p else None
head = subprocess.run(["git", "-C", "$REPO", "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()
json.dump({"stamp": "$STAMP", "mode": "go" if $GO else "dry-run", "map_id": "$MAP_ID", "map_yaml": "$MAP", "map_yaml_md5": md5("$MAP"),
  "map_image": "$MAP_IMG", "map_image_md5": md5("$MAP_IMG"), "keepout_yaml": "$MASK" or None, "keepout_yaml_md5": md5("$MASK" or None),
  "world_src": "$REPO/simulation/rack_preview/worlds/sort_warehouse_racks.sdf",
  "world_src_md5": md5("$REPO/simulation/rack_preview/worlds/sort_warehouse_racks.sdf"),
  "world_test": "$WORLD_GEN", "params": "$PARAMS", "params_md5": md5("$PARAMS"),
  "b_params_md5": md5("$REPO/config/nav2/amr_nav2_params.yaml"), "docks": "$N/candidate_docks.yaml",
  "layout": "$N/candidate_layout.yaml", "graph": "$N/candidate_graph.yaml", "git_head": head,
  "amcl_profile": "${AMCL_PROFILE:-B 원본}", "trial_opts": "$TRIAL_OPTS", "amcl_map": "${AMCL_MAP:-원본 /amr1/map}", "costmap_map": "$MAP (/amr1/map)", "ros_domain_id": $DOMAIN, "gz_partition": "$GZ_PARTITION", "map_lidar_z": $MAP_LZ,
  "robot": {"sdf": "$ROBOT_SDF", "sdf_md5": md5("$ROBOT_SDF"), "lidar_z": $LIDAR_Z, "spawn": "$WRAP",
            "why": "지도 v1 기록 로봇과 같은 라이다 높이(리뷰 P1). A 기본 0.04 는 쓰지 않음"},
  "keepout_policy": "전역 costmap 에만 KeepoutFilter(B-17·A 확정 2026-12-07). 지역 costmap 은 B 원본 그대로",
  "pallets": {"world_test": ["pallet_p1 (0.16,-0.50)", "pallet_p2 (0.16,0.50)"], "map_record_world": [],
              "loaded_on_robot": False,
              "why": "시험 월드는 원본 월드 그대로 셀 파레트를 둠(도킹 대상이 실제로 있는 상태). 지도 기록 월드는 D §5.2 「지도에서 빼는 것: 파레트」로 뺌 → 지도에 없는 파레트가 AMCL·지역 costmap 에 보임. 이 시험은 빈 로봇(파레트 안 듦, 외곽 0.40 × 0.30)"},
  "start": [$START_X, $START_Y, $START_YAW], "laps": $LAPS, "settle_s": $SETTLE}, open(sys.argv[1], "w"), ensure_ascii=False, indent=1)
E
log "manifest $RUN/manifest.json, 목표 $(wc -l < "$RUN/goals.txt")개 ($RUN/goals.txt)"

SIM_CMD=(ros2 launch "$REPO/scripts/sim_sort_cell.launch.py" gui:=false "world:=$WORLD_GEN")
SPAWN_CMD=(ros2 launch "$WRAP" start_world:=false world_name:=sort_cell "x:=$START_X" "y:=$START_Y" "yaw:=$START_YAW")
NAV_CMD=(ros2 launch "$REPO/scripts/amr_nav2.launch.py" spawn:=false start_world:=false world_name:=sort_cell "map:=$MAP"
         "params_file:=$PARAMS" "docks:=$N/candidate_docks.yaml" "x:=$START_X" "y:=$START_Y" "yaw:=$START_YAW"
         nav_scan:=scan dock_detector:=false rail_detector:=false footprint_switcher:=false)
if ((GO == 0)); then
  log "dry-run: 아래는 --go 때 실행할 명령(지금은 아무 프로세스도 띄우지 않음)"
  printf '  %q ' "${SIM_CMD[@]}"; echo
  printf '  %q ' "${SPAWN_CMD[@]}"; echo
  printf '  %q ' "${NAV_CMD[@]}"; echo
  [[ -n "$MASK" ]] && echo "  keepout servers (/amr1): params $FILTERS"
  echo "  $PY $N/wh_nav2_v1.py gate --map $MAP ${MASK:+--mask $MASK} --json $RUN/gate.json   # FAIL 이면 멈춤"
  echo "  $PY $N/wh_nav2_v1.py plan ${MASK:+--mask $MASK} --json $RUN/plan.json"
  echo "  $PY $N/wh_nav2_trial.py trial --out $RUN/trial --laps $LAPS --settle $SETTLE"
  echo "  $PY $N/wh_nav2_trial.py analyse --run $RUN/trial ${MASK:+--mask $MASK}"
  exit 0
fi

# ------------------------------------------------------------------ --go
set +u
source /opt/ros/jazzy/setup.bash
source "$REPO/robot_ws/install/setup.bash"
PGIDS=()
DUMPS=/mnt/c/Users/user/AppData/Local/Temp/wsl-crashes
dumps_state() { [[ -d "$DUMPS" ]] && echo "$(ls "$DUMPS" | wc -l) files $(du -sb "$DUMPS" | cut -f1) B" || echo "n/a"; }
own_gz() {  # 이 run 의 GZ_PARTITION 을 환경에 가진 gz sim 서버 PID 만(다른 프로세스는 건드리지 않음)
  for p in $(pgrep -f 'gz sim -s' 2>/dev/null); do
    tr '\0' '\n' < "/proc/$p/environ" 2>/dev/null | grep -qx "GZ_PARTITION=$GZ_PARTITION" && echo "$p"
  done
}
cleanup() {
  ((KEEP_UP)) && { log "--keep-up: 그대로 둠. 내릴 그룹: ${PGIDS[*]}"; return; }
  echo "before: $(dumps_state)" > "$RUN/crash_dumps.txt"
  # 1) 공식 서버 종료 서비스가 있으면 먼저(없으면 기록만)
  if timeout 5 gz service -l 2>/dev/null | grep -qx /server_control; then
    timeout 5 gz service -s /server_control --reqtype gz.msgs.ServerControl --reptype gz.msgs.Boolean --timeout 3000 --req 'stop: true' \
      >> "$RUN/crash_dumps.txt" 2>&1 && echo "server_control stop 요청" >> "$RUN/crash_dumps.txt"
  else
    echo "server_control 서비스 없음" >> "$RUN/crash_dumps.txt"
  fi
  # 2) gz 서버 프로세스(이 파티션만): 저장할 것이 없는 시험 sim 이라 KILL(SIGINT 종료 때 segfault → WSL 덤프 1.4~2.4 GB)
  for p in $(own_gz); do echo "gz server $p KILL" >> "$RUN/crash_dumps.txt"; kill -KILL "$p" 2>/dev/null || true; done
  for pg in "${PGIDS[@]}"; do kill -INT -- "-$pg" 2>/dev/null || true; done
  for _ in $(seq 15); do
    alive=0; for pg in "${PGIDS[@]}"; do kill -0 -- "-$pg" 2>/dev/null && alive=1; done
    ((alive)) || break; sleep 1
  done
  for pg in "${PGIDS[@]}"; do kill -TERM -- "-$pg" 2>/dev/null || true; done
  sleep 2
  for p in $(own_gz); do echo "남은 gz server $p KILL" >> "$RUN/crash_dumps.txt"; kill -KILL "$p" 2>/dev/null || true; done
  echo "after: $(dumps_state)" >> "$RUN/crash_dumps.txt"
  log "내림: ${PGIDS[*]} (crash dump $(tail -1 "$RUN/crash_dumps.txt"))"
}
trap cleanup EXIT
bg() {  # bg <이름> <명령…> : 자기 프로세스 그룹으로 띄우고 기록
  local name="$1"; shift
  setsid "$@" > "$RUN/$name.log" 2>&1 < /dev/null &
  PGIDS+=("$!"); echo "$name $!" >> "$RUN/pgids.txt"
}
# 격리 확인: 이 도메인·파티션이 비어 있어야 함(남의 것은 죽이지 않고 멈춤)
if timeout 5 gz service -l 2>/dev/null | grep -q '^/world/'; then die "GZ_PARTITION=$GZ_PARTITION 에 이미 월드가 있음"; fi
# ros2 daemon 은 막 내려간 node 를 잠시 보여 줌(040437·040940 거짓 양성) → 5 s 간격 3번 모두 보일 때만 멈춤
BUSY=1
for k in 1 2 3; do
  NODES="$(timeout 8 ros2 node list 2>/dev/null)"
  [[ -z "$NODES" ]] && { BUSY=0; break; }
  echo "[busy check $k] $(tr '\n' ' ' <<<"$NODES")" >> "$RUN/busy_check.txt"; sleep 5
done
((BUSY)) && die "ROS_DOMAIN_ID=$DOMAIN 에 node 가 계속 있음($RUN/busy_check.txt) — --domain 을 바꾸기"

bg sim "${SIM_CMD[@]}"
for i in $(seq 120); do timeout 5 gz service -l 2>/dev/null | grep -q '^/world/sort_cell/create$' && break; sleep 1; done
timeout 5 gz service -l 2>/dev/null | grep -q '^/world/sort_cell/create$' || die "월드가 120 s 안에 안 뜸 ($RUN/sim.log)"
for i in $(seq 24); do   # record 와 같이 팔 제어기가 active 된 뒤 로봇 생성
  ctl="$(timeout 20 ros2 control list_controllers -c /controller_manager 2>/dev/null || true)"
  grep -q 'joint_trajectory_controller.*active' <<<"$ctl" && grep -q 'gripper_controller.*active' <<<"$ctl" && break; sleep 5
done
echo "$ctl" > "$RUN/controllers.txt"
bg spawn "${SPAWN_CMD[@]}"
sleep 10
start_filters() {
  bg keepout_mask ros2 run nav2_map_server map_server --ros-args -r __ns:=/amr1 -r __node:=filter_mask_server --params-file "$FILTERS"
  bg keepout_info ros2 run nav2_map_server costmap_filter_info_server --ros-args -r __ns:=/amr1 -r __node:=costmap_filter_info_server --params-file "$FILTERS"
  ((AMCL_COMP)) && bg amcl_map ros2 run nav2_map_server map_server --ros-args -r __ns:=/amr1 -r __node:=amcl_map_server --params-file "$FILTERS"
  bg keepout_lm ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args -r __ns:=/amr1 -r __node:=lifecycle_manager_filters --params-file "$FILTERS"
}
# 반 칸 보정 실험: AMCL 이 활성화될 때 /amr1/amcl_map 이 이미 있도록 AMCL 지도 서버(필터 묶음)를 Nav2 보다 먼저
((AMCL_COMP)) && { start_filters; sleep 8; }
bg nav2 "${NAV_CMD[@]}"
if [[ -n "$MASK" ]] && ! ((AMCL_COMP)); then
  bg keepout_mask ros2 run nav2_map_server map_server --ros-args -r __ns:=/amr1 -r __node:=filter_mask_server --params-file "$FILTERS"
  bg keepout_info ros2 run nav2_map_server costmap_filter_info_server --ros-args -r __ns:=/amr1 -r __node:=costmap_filter_info_server --params-file "$FILTERS"
  bg keepout_lm ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args -r __ns:=/amr1 -r __node:=lifecycle_manager_filters --params-file "$FILTERS"
fi
NAV_UP=0   # 한 번 active 를 본 것으로 판정(바로 뒤 CLI 재조회가 시간 초과로 실패해 멈췄던 035959 수정)
for i in $(seq 90); do
  if [[ "$(timeout 10 ros2 lifecycle get /amr1/bt_navigator 2>/dev/null)" == active* ]]; then NAV_UP=1; break; fi; sleep 2
done
((NAV_UP)) || die "Nav2 가 180 s 안에 active 아님 ($RUN/nav2.log)"
{
  echo "# 실제 로드 확인 $(date '+%F %T')"
  echo "map_server yaml_filename: $(timeout 5 ros2 param get /amr1/map_server yaml_filename 2>&1)"
  echo "map topic: $(timeout 5 ros2 topic info /amr1/map 2>&1 | tr '\n' ' ')"
  echo "global_costmap filters: $(timeout 5 ros2 param get /amr1/global_costmap/global_costmap filters 2>&1)"
  echo "local_costmap filters: $(timeout 5 ros2 param get /amr1/local_costmap/local_costmap filters 2>&1)"
  [[ -n "$MASK" ]] && echo "filter_mask_server yaml_filename: $(timeout 5 ros2 param get /amr1/filter_mask_server yaml_filename 2>&1)"
  [[ -n "$MASK" ]] && echo "filter lifecycle: $(timeout 5 ros2 lifecycle get /amr1/filter_mask_server 2>&1) / $(timeout 5 ros2 lifecycle get /amr1/costmap_filter_info_server 2>&1)"
  echo "amcl initial_pose: $(timeout 5 ros2 param get /amr1/amcl initial_pose.x 2>&1) $(timeout 5 ros2 param get /amr1/amcl initial_pose.y 2>&1)"
} | tee "$RUN/loaded.txt"
grep -q "$MAP" "$RUN/loaded.txt" || die "map_server 가 넘긴 지도($MAP)를 읽지 않음 — loaded.txt"

$PY "$N/wh_nav2_v1.py" gate --map "$MAP" ${MASK:+--mask "$MASK"} ${AMCL_MAP:+--amcl-map "$AMCL_MAP"} --lidar-z "$LIDAR_Z" --map-id "$WANT_ID" \
  --json "$RUN/gate.json" 2>&1 | tee "$RUN/gate.txt" || die "gate FAIL — 시험하지 않음 ($RUN/gate.json)"
RC=0
$PY "$N/wh_nav2_v1.py" plan ${MASK:+--mask "$MASK"} --json "$RUN/plan.json" 2>&1 | tee "$RUN/plan.txt" || RC=1
$PY "$N/wh_nav2_trial.py" trial --out "$RUN/trial" --laps "$LAPS" --settle "$SETTLE" $TRIAL_OPTS 2>&1 | tee "$RUN/trial.txt" || RC=1
$PY "$N/wh_nav2_trial.py" analyse --run "$RUN/trial" ${MASK:+--mask "$MASK"} 2>&1 | tee "$RUN/analyse.txt" || RC=1
log "끝 rc=$RC. 결과 $RUN"
exit $RC
