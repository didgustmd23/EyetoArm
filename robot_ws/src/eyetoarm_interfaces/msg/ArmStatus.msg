# 분류 팔 진행 상태(C 실행 관리자 → TCP 서버, TCP 명세 §14.11 ARM_STATUS의 내용).
# 바뀔 때마다 내용 전체를 낸다. 빈 문자열은 「없음」이다. 시각·상태 번호는 TCP 서버가 붙인다.

# 진행 중인 볼트 목표(goal_id가 비면 없음)
string goal_id
string goal_part_class           # BOLT_A | BOLT_B
string goal_stage                # ACCEPTED | PLANNING | EXECUTING | PLACING | PAUSED

# 진행 중인 목표에서 팔이 향하는 집기 좌표(has_target이 거짓이면 없음). 작업 좌표 W(= base_link) mm
bool has_target
float64 target_x_mm
float64 target_y_mm
float64 target_theta_deg         # 볼트 긴 축의 각도, 0 ≤ θ < 180
string target_source             # B(목표를 받을 때 B가 준 좌표) | GRIPPER(그리퍼 관측을 반영해 실제로 향하는 좌표)

# 마지막으로 끝난 볼트 목표(result_goal_id가 비면 없음)
string result_goal_id
string result_part_class
string result_status             # SUCCEEDED | FAILED | CANCELED | EXPIRED
string result_reason             # 대문자·숫자·밑줄 코드, SUCCEEDED이면 빔
string result_detail
string result_bin_id             # SUCCEEDED일 때 놓은 상자 이름

# 교대 구역 잠금(zone_enabled가 거짓이면 구역 잠금을 쓰지 않음)
bool zone_enabled
string zone_state                # FREE | WAITING | HELD | REFUSED
string zone_id                   # 지금 목표에 필요한 구역
string zone_held_id              # 실제로 쥔 구역
string zone_reason
string zone_detail
