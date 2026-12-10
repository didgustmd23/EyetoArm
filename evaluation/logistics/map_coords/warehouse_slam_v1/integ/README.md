# D 12/10 통합 증거 — 위치·도킹·order/잠금/적재/기준값 기록 절차 (평가 전용, 2026-12-10, 2판)

**목표를 보내지 않는 수동 기록기.** 주행·도킹·잠금은 통합 스택(E → VDA 연결부 → Nav2)이 하고, 이 도구는 같은 도메인·파티션에서 듣기만 합니다. 운영 설정·월드·launch 는 바꾸지 않습니다.

| 파일 | 내용 |
|---|---|
| `d10_evidence.py record` | Gazebo 정답(로봇·파레트, `dynamic_pose/info`), TF `map→base_link`·`map→odom`, `/amr1/amcl_pose`, action 상태(`dock_robot`·`undock_robot`·`navigate_to_pose`·`navigate_through_poses`·`follow_path`)를 원자료 그대로 기록. `meta.json` 에 git HEAD·관련 파일 md5·환경, 끝나면 `meta_end.json` |
| `d10_evidence.py analyse` | ROS 없이 다시 계산(아래 §3 규칙). 결과 `d10_analyse.json`·`.txt` 에 분석기 md5·git HEAD·입력 md5·설정 md5 |
| `test_d10_evidence.py` | 합성 원자료 오프라인 시험 |

기준은 **참고 표시만** 합니다(판정은 사람이): 접근점 도착 ±0.05 m·±5°(상세설계 §6.4), 위치 추정 ≤ 0.03 m·2°(창고 N1), 파레트 도킹 끝 옆 ±0.02·앞뒤 ±0.03 m·±3°(§6.4, 실제 파레트 기준).

## 1. 기록 (tester1, 통합 스택과 같은 환경)

통합 스택(`scripts/integration_stack.launch.py`)을 띄운 셸과 **같은** `ROS_DOMAIN_ID`·`GZ_PARTITION`·`ROS_AUTOMATIC_DISCOVERY_RANGE`·`FASTRTPS_DEFAULT_PROFILES_FILE` 를 씁니다. 실행 중인 gz 프로세스에서 읽을 수 있습니다: `tr '\0' '\n' < /proc/<gz pid>/environ | grep -E '^(ROS_|GZ_PARTITION|FASTRTPS)'`.

E 에 시작 명령(또는 order)을 보내기 **전에**, 그리고 `/clock` 이 흐르는 상태에서 띄웁니다. 기록 전에 accepted 된 goal 이나 `/clock` 전에 받은 상태는 분석에서 빠집니다(§3).

```bash
cd ~/EyetoArm
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=<스택과 같음> GZ_PARTITION=<스택과 같음> ROS_AUTOMATIC_DISCOVERY_RANGE=<스택과 같음>
export FASTRTPS_DEFAULT_PROFILES_FILE=$PWD/config/dds/fastdds_large_image.xml PYTHONDONTWRITEBYTECODE=1
I=evaluation/logistics/map_coords/warehouse_slam_v1/integ
OUT=outputs/d_day10/evidence_$(date +%H%M%S)          # Git 제외 폴더
mkdir -p "$OUT"                                         # 로그·pgid 를 OUT 안에 둠
setsid python3 $I/d10_evidence.py record --out "$OUT" > "$OUT/record.log" 2>&1 < /dev/null &
echo $! > "$OUT/pgids"
# 5 s 뒤 확인: raw_truth.csv·raw_tf.csv 행이 늘어야 함(TF 0행이면 --tf-topic /tf 로 다시)
sleep 5; wc -l "$OUT"/raw_truth.csv "$OUT"/raw_tf.csv "$OUT"/raw_amcl.csv
```

MQTT 는 같은 브로커 포트에서 따로 받습니다(스택이 `broker:=true mqtt_port:=<P>` 면 그 포트):

```bash
setsid mosquitto_sub -h 127.0.0.1 -p <P> -t 'vda5050/#' -t 'eyetoarm/#' -v -F '%I %t %p' \
   > "$OUT/mqtt.log" 2>&1 < /dev/null &
echo $! >> "$OUT/pgids"
```

끝낼 때(이 기록기 프로세스 그룹만):

```bash
for p in $(cat "$OUT/pgids"); do kill -INT -- -$p 2>/dev/null; done; sleep 3
for p in $(cat "$OUT/pgids"); do kill -0 -- -$p 2>/dev/null && kill -KILL -- -$p; done
cat "$OUT/meta_end.json"                                # exit.code 0 = 정상(Ctrl-C·외부 종료·duration). 1판 기록에는 없음
# 기록기 종료 코드: 콜백 예외 등 예상 못 한 예외면 traceback 을 record.log(stderr)와 meta_end.json exit.traceback 에 남기고 1
```

## 2. 분석 (ROS 없음, 다시 돌려도 같은 결과)

```bash
RUN=logs/integration_<시각>                              # 스택 실행 폴더. E 사건 기록은 agent:=true 일 때만 $RUN/agent_events/
python3 $I/d10_evidence.py analyse --run "$OUT" --out-dir "$OUT/analyse_$(date +%H%M%S)" \
   --mqtt "$OUT/mqtt.log" --e-log $RUN/agent_events/*.jsonl [--conn-log <연결부 로그>] \
   [--focus PRE_CELL_1,CELL_1] [--truth-gap 0.05] [--node-radius 0.20] [--dock-radius 0.20] [--min-stop 1.0]
```

- `--out-dir` 를 주면 기록 폴더(원자료)는 건드리지 않습니다. 남이 기록한 폴더를 분석할 때는 꼭 줍니다.
- 재현: 결과 json `analysis` 에 `tool_md5`·`git_head`·`git_dirty`(관련 경로 변경)·`files_md5`(후보 layout/graph/docks·지도·keepout·AMCL 프로필·통합 launch·연결부 설정)·`inputs_md5`(원자료·MQTT·E 기록)·`argv`·인자 값이 남습니다. 2판 기록이면 기록 때 md5 와 비교해 `config_changed_since_record` 에 바뀐 파일을 적습니다. 1판 기록(`meta.json` 에 `provenance` 없음)은 「없음」으로 적고 비교하지 않습니다.

## 3. 분석 규칙

| 항목 | 규칙 |
|---|---|
| 정답과 맞추기 | 비교 대상 stamp(TF 행 stamp, AMCL stamp, 도킹 스냅숏 시각)에서 정답을 보간. **그 시각을 감싸는 앞·뒤 정답 표본 사이 폭(q.t − p.t)이 `--truth-gap`(0.05 s) 이하**일 때만 씀(예: 0.08 s 폭의 가운데는 버림). 같은 시각 표본이 있으면 그대로 씀. 아니면 그 표본은 건너뛰고 수를 셈. 하나도 없으면 `INSUFFICIENT`(판정 안 함). 외삽 안 함 |
| 정지 구간 → node | 정답이 1 s 이상 2 mm·0.2° 안에 머문 구간. **`--node-radius`(0.20 m) 안** 가장 가까운 node 에만 붙임. 밖이면 node 없음(가장 가까운 node 와 거리만 적고 도착 판정 안 함) |
| AMCL | AMCL 은 멈춰 있으면 갱신을 안 하므로 정지 중 n=0 이 흔함 → TF 가 주 근거. 「정지 끝 전 마지막 AMCL」은 나이(s)와 함께 참고만 |
| action 끝 시각 | `recv_sim_t` = 기록기가 status 메시지를 **받은** sim 시각. 서버의 실제 상태 변화 시각이 아니라 그 뒤 전달·실행기 지연이 더해진 **근사**(`end_time_basis: recv_approx`). goal 이 accepted 된 시각(`accepted_stamp`)만 서버 값 |
| action 빼기 | ① `/clock` 전(1판 `recv_sim_t` 0)에 받은 끝 → `pre_clock` ② 구독 첫 메시지(TRANSIENT_LOCAL 재전달)에서 처음 본 상태가 끝(2판 `first_msg`) → `replay` ③ 기록 시작 전 accepted 이고 처음 본 상태가 끝 → `pre_record`. 모두 `actions_excluded` 에 이유와 함께 |
| stale 위험 | 남은 끝 관측은 같은 goal 의 진행 상태를 먼저 봤을 때만 `transition_observed`. 처음 본 상태가 끝이면 `unknown` — 원자료 형식으로 재전달 여부를 가릴 수 없으므로 「위험 없음」이라 하지 않음 |
| 도킹 끝 자세 | 받은 끝 시각(`recv_terminal`)과 **+1.0 s(`plus_1s`)** 두 스냅숏을 따로 냄(각각 정답, −자리 pose, −실제 파레트 정답(정사각 대칭 90° 맞춤), TF−정답). 두 스냅숏 사이 이동도 적음. **D 도킹 기준 참고 판정은 `plus_1s`**(멈춘 뒤 자세). 스냅숏에 정답이 없으면 `INSUFFICIENT`, 판정 `None` |

`d10_analyse.txt` 에서 볼 것:

| 증거(상세설계 §10 12/10) | 위치 |
|---|---|
| 위치 기록: PRE_CELL_1 정지 때 추정 vs 정답 | `[정지 구간]` PRE_CELL_1 줄 |
| 도킹 기록 | `[도킹]` recv_terminal / plus_1s(판정) / 이동 / 참고 |
| 적재 | `[파레트]` first_lifted_t(z +0.01 m 넘음)·first_moved_t, MQTT state `loads` 변화 |
| order | `[MQTT] order` orderId·node·action 순서, state `lastNodeId`·`actionStates` 변화 |
| 잠금 | `[E 사건] zone_lock`, agent/status `zone_locks` holder 변화(발행 시각만 바뀐 것은 변화 아님), 연결부 로그 잠금 줄 |
| 기준값 | agent/status bin `count`·`fill`·`max_count`·`near_full_count` 변화 시각과 파레트 `state`·`slot_id`·`on_robot_serial` 변화 |

## 4. 오프라인 확인 (2026-12-10, 2판)

- `pytest -q evaluation/logistics/map_coords/warehouse_slam_v1/integ` → 13 통과. 정답 간격, 정답 부족 때 INSUFFICIENT, node 반경, action 빼기(1판·2판 필드), StatusLog 필드, 도킹 두 스냅숏과 +1 s 정답 부족, 기록 뒤 설정 변경 감지, `--out-dir`, MQTT·E 를 시험합니다.
- tester1 1판 기록 `outputs/d_day10/evidence_o1` 사본(scratch)을 1판·2판으로 각각 분석했습니다. 그 결과는 main 보고에 있습니다.
- 12/9 R4 원자료(정답 0.1 s 간격으로 솎아 기록)는 2판 규칙에서 AMCL−정답이 INSUFFICIENT 입니다. 1판은 0.041 m 를 냈지만 감싸는 정답 폭 0.05 s 조건을 못 지킨 값이었습니다. 도착−node(정답만) 0.0099 m·−8.68° 는 같습니다.

## 5. 한계·관문

- TF·action 기록 경로는 tester1 의 1판 기록 한 번으로만 확인했습니다(2판 `first_msg`·`clock_ok`·`meta_end.json` 은 실제 ROS 에서 아직 안 돌려 봄).
- `--tf-topic` 기본 `tf`(= `/amr1/tf`). 스택이 다르게 내면 바꿔야 합니다.
- 파레트가 들린 동안 파레트 모델 자세가 `dynamic_pose/info` 에 나오는지는 실행에서 확인해야 합니다.
- 통합 스택의 AMCL 은 원본 지도·`amcl_profile_v1` 입니다. 12/8 N1 통과 구성(AMCL 전용 반 칸 보정 지도)과 다릅니다.
