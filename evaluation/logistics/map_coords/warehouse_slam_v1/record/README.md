# warehouse_slam_v1 — 1단계 센서 기록 (D, 2026-12-08)

SLAM·지도 만들기 없음. 스캔 + odom + Gazebo 정답(truth)만 기록. 다음 단계(calib → build 0.025 → check → reload)는 이 rec.npz 로.

## 구성
| 파일 | 내용 |
|---|---|
| `make_world.py` → `world/sort_warehouse_racks_v1rec.sdf` | 저장소 `simulation/rack_preview/worlds/sort_warehouse_racks.sdf` 에서 `amr1`·`pallet_p1`·`pallet_p2` include 만 뺀 매핑 사본. 원본에 Sensors 가 있으면 그대로 두고, 없을 때만 Sensors(ogre2)를 더함. 인자 없이 = 쓰고 verify, `--verify` = 쓰지 않고 현재 원본을 검증하고, 그 원본으로 다시 만든(render) 결과와 저장된 사본이 같은지 비교. 판별 해시는 아래 「월드 판 구분」 |
| `robot/amr_lowdeck_lidar06/` | 12/8 기록 때 당시 `simulation/models/amr_lowdeck`(라이다 0.04 m)에서 라이다 z 를 **0.06** 으로 바꿔 만든 보관 사본. 지금 저장소 모델도 라이다 0.06 m(`9d65a88`) |
| `route.py` | 기록 경로(world). 왼쪽·오른쪽 안쪽 통로(y ±1.0), 양 바깥 통로(y ±3.30), 뒤 통로 x −6.15, 랙 앞 띠 x −0.85, 벨트 뒤 x 1.33(양 끝 y −3.75 / +3.80), 충전소 옆. 49.5 m, 제자리 한 바퀴 11회. 정적 여유 전 구간 ≥ 0.03 (실행하면 표) |
| `wh_rec.py`, `run.sh` | 한 회차 = 새 gz 서버: `sim_sort_cell.launch.py gui:=false`(UR5e) → amr_spawn `start_world:=false` 감싼 launch(사본 SDF, TF lidar z 0.06)로 amr1 (−2.975, 1.0, 0) → RTF/스캔 z → `d_map_odom_grid._recorder` → `d_map_warehouse.drive` → 정리 |
| `scan_faces.py` | rec.npz 스캔을 truth 로 world 투영, 벨트 긴 면·양 끝 점 집계 |
| `evidence/<label>/` | meta.json, gz stats RTF 원자료(전·후), 스캔 world_pose, drive 단계 로그(drive.txt), scan_faces.json |

### 월드 판 구분
| | 원본 `sort_warehouse_racks.sdf` | 매핑 사본 `sort_warehouse_racks_v1rec.sdf` |
|---|---|---|
| **역사 기록 판**: 지도 v1과 아래 「결과 (실측)」(당시 검증 기록, 고치지 않음) | md5 44de924e (`01daea0`, Sensors·`overview_cam` 없음) | md5 4160156c (Sensors 추가) |
| **현재 원본** (`509be92` 부터) | md5 588af519 (Sensors 1개·`overview_cam` 이미 있음) | md5 9be52d63 (원본 Sensors 유지) |

- Sensors 가 둘이면 Gazebo 가 `Scene already exists` 뒤 segfault(2026-12-09 리허설) → 원본에 있으면 더하지 않음.
- 역사 판 재현: `git show e1abcfb:evaluation/logistics/map_coords/warehouse_slam_v1/record/world/sort_warehouse_racks_v1rec.sdf`(4160156c), 그 원본 `git show e1abcfb:simulation/rack_preview/worlds/sort_warehouse_racks.sdf`(= `01daea0`, 44de924e).

실행: `bash run.sh preflight` / `bash run.sh record --label rec1` (ROS_DOMAIN_ID 89, GZ_PARTITION wh_slam_v1_rec 기본). 큰 출력은 `outputs/warehouse_slam_v1/record/<label>/`(Git 제외).

## 결과 (실측)
| | preflight | rec1 | rec2 |
|---|---|---|---|
| 스캔 world_pose z | 0.06 | 0.06 | 0.06 |
| 단계 | 13/13 ok | 30/30 ok | 30/30 ok |
| 스캔 / odom / truth | – | 4505 / 13250 / 26498 | 4468 / 13142 / 26284 |
| 스캔 sim 구간 / drive 벽시계 | 128.8 / 130.8 s | 450.4 / 451.2 s | 446.7 / 447.5 s |
| gz stats RTF 전·후(각 5개) | 0.998–1.000 / 0.586 1개 외 0.999–1.000 | 0.999–1.000 / 0.998–1.001 | 0.928 1개 외 0.998–1.000 / 0.999–1.001 |
| 최대 스캔 간격 | – | 0.100 s | 0.100 s |
| 차체–랙 최소 / 벽 / 팔 원점 (truth) | – | 0.380 / 0.430 / 0.721 m, 랙 침범 0 | 같음 |
| 벨트 긴 면 x 중앙값 (p10–p90) | 0.4201 (0.413–0.428) | 0.4203 (0.413–0.429) | 0.4203 (0.413–0.429) |
| 상류 끝 바깥면 y (밖에서 본 점) | −2.997 | 창 전체 중앙값 −2.930 (안쪽 면 −2.90 섞임) | −2.933 (같음) |

- **배속(원자료 그대로, 평균으로 바꾸지 않음)** — Gazebo `/world/sort_cell/stats` 의 rtf_before 첫 표본 → rtf_after 첫 표본 sim_time/real_time 차(같은 서버, 주행 전체를 덮음):
  | | sim | real | sim 간격 / real 간격 | RTF |
  |---|---|---|---|---|
  | preflight | 26.616 → 162.731 | 32.675 → 170.144 | 136.115 / 137.469 | 0.9902 |
  | rec1 | 26.346 → 480.251 | 32.045 → 489.177 | 453.905 / 457.132 | 0.9929 |
  | rec2 | 26.228 → 476.476 | 31.739 → 485.231 | 450.248 / 453.492 | 0.9928 |
- drive.txt 마지막 줄의 driver 파생값: rec1 `sim_s=444.4 wall_s=448.3 rtf=0.991`, rec2 `sim_s=475.3 wall_s=446.8 rtf=1.064`(원본 그대로 둠). rec2 의 1.064 는 Gazebo 배속이 아님:
  - 확인된 것: Gazebo stats 로 rec2 실측 0.9928(위 표). rec2 주행 끝 sim ≈ 마지막 scan_t 476.1 이고 475.3 ≈ 그 값 − 0.8 → driver 의 시작 sim 시각 t_sim0 이 ≈ 0 이었다는 뜻. rec1 은 479.8 − 444.4 ≈ 35.4(스폰 뒤 정상 시각).
  - 추정(로그로 직접 찍지 않음): `scripts/d_map_warehouse.py` drive() 는 `spin_until(lambda: True)` 한 번 뒤 odom 만 확인하고 `node.get_clock().now()` 를 t_sim0 로 읽음. use_sim_time 노드가 첫 /clock 을 받기 전이면 시계가 0 → sim_s 가 「주행 끝 sim 시각 전체」가 됨. rec2 에서 그 경합이 났다고 봄. 기록 데이터(scan_t·truth 시각, Gazebo stats)에는 영향 없음.
  - 개선 제안(저장소 스크립트라 고치지 않음): t_sim0 을 첫 /clock 수신 뒤(또는 첫 odom 헤더 stamp)로 잡기.
- 결론: 세 회차 모두 계획된 1× 월드(real_time_factor 1.0 설정, 실측 0.990~0.993)에서 기록했다는 것은 Gazebo stats 원자료로 입증됨. driver 의 sim_s 는 rec2 에서 쓸 수 없음.
- 벨트 상류 끝은 안쪽 면(y ≈ −2.90)과 바깥 면(y ≈ −3.00) 두 면이 찍힘. 검사기는 바깥 면을 골라야 함.
- 정리: 각 회차 끝에 같은 partition+도메인의 남은 gz 1~2개를 끄고, 뒤 확인 시 partition 에 남은 프로세스 없음.
- 탐색 범위: launch 자식(gz·bridge)은 SUBNET, 레코더·드라이버는 LOCALHOST(셸 상속). 격리는 도메인 89 + GZ_PARTITION.
