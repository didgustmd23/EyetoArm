# Central agent status (E -> screen), topic /central_agent/status (proposed). E design 4 and 10, EC-03. DRAFT.
# Full snapshot, published on change and every 1 s (MQTT: eyetoarm/agent/status, retained). Items, rate and which side the screen reads counts from: EC-03.

uint64 status_seq                # += 1 per publish; receivers drop older snapshots
int64 stamp_ns                   # SIM_TIME
int64 wall_ns                    # wall clock (evaluation logs use both)
string mode                      # OFF | RUNNING | PAUSED | STOPPING
string run_id
bool auto_recovery               # auto recovery switch (plan 2.1), default false
uint32 auto_recovery_used        # 이번 실행에서 상한에 쓴 자동 복구 수: 실패한 것 + 결과를 기다리는 것(성공하면 뺌, E-28)
AgentTask[] tasks                # open tasks + tasks finished in the last few seconds
AgentRobot[] robots              # latest VDA 5050 state per configured robot
PalletInfo[] pallets
ZoneLockState[] zone_locks
PlaceTableEntry[] place_table    # current entries (per-class generation)
# waiting for a user decision ("사용자 승인 대기" on the screen)
string[] blocked_task_ids        # tasks in BLOCKED
bool arm_lock_waiting_user       # arm is locked and auto recovery is not allowed / already used
string arm_lock_cause            # lock_cause from C get_run (EA-01); empty if not locked
