# Mission Manager Command Router 와 Safety

## 1 유지할 기존 계약

CODE_VERIFIED: crazyflie_top_level 의 run/child transaction, crazyflie_autonomy 의 단일 writer·generation·sequence·TTL, crazyflie_safety 의 freshness·dwell/hysteresis, final_landing 의 fresh post-disarm status 확인은 유지할 가치가 있다. 실제 파일·인터페이스는 01 부록. 현재 SafetyMonitorCore 는 coherent mission context 일 때 개입하고 M3 에서 hold_actuation 을 억제한다. M3 카메라 필요조건이 설정에서 false 이므로 이를 실기체 terminal 안전으로 일반화하지 않는다.

## 2 전체 FSM 및 소유권

```mermaid
stateDiagram-v2
 [*] --> SYSTEM_INIT
 SYSTEM_INIT --> PRECHECK
 PRECHECK --> ARM: hardware and config qualified
 ARM --> TAKEOFF: fresh arm confirmation
 TAKEOFF --> MISSION_1: stable measured state
 MISSION_1 --> GATE_1: task evidence
 GATE_1 --> MISSION_2: crossing and handoff complete
 MISSION_2 --> GATE_2
 GATE_2 --> MISSION_3
 MISSION_3 --> CONTACT_VERIFICATION
 CONTACT_VERIFICATION --> DISARM
 DISARM --> COMPLETE: fresh unarmed observation
 MISSION_1 --> PAUSE
 PAUSE --> REQUALIFY: resume request
 REQUALIFY --> MISSION_1: new lease and goal
 REQUALIFY --> RECOVER: qualification failed
 RECOVER --> RETRY: safe retry budget
 RETRY --> REQUALIFY
 RECOVER --> ABORT
 ABORT --> SAFE_TERMINATION
 SAFE_TERMINATION --> COMPLETE: termination evidence recorded
```

도식의 M1 PAUSE 는 예시이며 각 mission 의 pause 가능 구간에서 적용한다. Gate 안/landing terminal 은 단순 pause 금지, 미리 정의한 exit 또는 recovery 로 전이한다. ABORT 완료는 mission success 와 다른 outcome 으로 기록한다. sequence 는 config list 이며 Gate 가 없거나 여러개여도 FSM 코드를 재작성하지 않는다.

PROPOSED 서비스/Action: MissionControl(start,pause,resume,retry,abort) + idempotent request ID; ChildTask Action(goal/config hash/run ID, feedback, terminal evidence); OwnerLease prepare/commit/release. child 두 개가 PREPARED 일 수 있어도 ACTIVE normal owner 는 하나다. safety 는 별도 priority lease 를 갖고 stale normal command 를 재개하지 않는다.

```mermaid
sequenceDiagram
 participant M as Manager
 participant O as Old child
 participant R as Router
 participant N as Next child
 M->>N: Prepare task and config hash
 N-->>M: Ready with goal candidate
 M->>O: Quiesce
 O-->>M: No more normal setpoints
 M->>R: Commit new generation with neutral tube
 R-->>M: Lease acknowledged
 M->>N: Activate generation
 N->>R: Fresh setpoint revision
 R-->>M: Active acknowledged
```

완료 이벤트는 run/child/task/revision 별 latch 하고 재전송을 허용하며 같은 terminal evidence 를 반복수락해 중복 target 완료하지 않는다. 이벤트 손실은 status heartbeat+명시적 query 로 복구한다. 프로세스 재시작은 mission 을 자동 재개하지 않고 actual state·session·owner·config 를 재확인한다. 이전 목표의 position 과 actuator 실제 상태가 일치한다는 보장이 없다.

## 3 공통 Trajectory Manager

Mission-specific Guidance → NavigationGoal → Trajectory Manager → MotionSetpoint → Router → Radio 구조를 권고한다. NavigationGoal 은 frame, target region, yaw, speed/accel/jerk bounds, valid_until, uncertainty requirements, corridor lease 를 포함한다. 목표 도달은 실제 measured state 와 bound 로 확인한다.

| 방식 | 이점 | 위험·사용 권고 |
|---|---|---|
| High-level GoTo | 기내 궤적·낮은 Host 발행부하 | cancel/takeover 명확해야 함; 검증된 넓은 이동 후보 |
| Position streaming | 직접 목표수정 | map jump 와 위치 drift 에 민감; continuity 검사 |
| World velocity+yaw rate | 경로 추종·명시적 제동 | state freshness·주기 의존; 기본 follower 후보 |
| Body velocity+yaw rate | 근거리 visual servo 단순 | yaw epoch mismatch 로 방향오차; ingress 에서 transform |
| position/velocity hybrid | 단계별 장점 | mode priority 충돌; atomic mode transition 필수 |
| waypoint 만 | 현장 설정 쉬움 | 곡선/정지거리 부족; speed profile 포함 trajectory 로 확장 |

GoTo 와 streaming 을 동시에 권한있는 송신원으로 두지 않는다. jerk/acceleration 제한과 목표 revision 을 공통 계층에서 관리한다. Host TTL 만료만으로 기내 GoTo 가 취소된다고 가정하지 않는다. 낮은 수준 명령 재발행 주기는 Radio 부하와 watchdog 실측에 의해 정하고,50Hz 등은 후보로만 평가한다.

## 4 Safety Supervisor

PROPOSED priority: EMERGENCY > ABORT/SAFE_EXIT > RECOVERY > HOLD/REACQUIRE > DEGRADED > NORMAL. CAUTION 은 운용자 표시로 DEGRADED 와 합쳐 초기 상태수를 줄인다. 서로 다른 hazard 가 공존하면 가장 높은 처분을 적용하되 SAFE_EXIT 경로는 현재 corridor 의 context 를 고려한다.

```mermaid
stateDiagram-v2
 NORMAL --> DEGRADED: risk margin decreases
 DEGRADED --> HOLD: stopping remains feasible
 DEGRADED --> REACQUIRE: perception needed
 HOLD --> RECOVERY: safe revised route available
 REACQUIRE --> RECOVERY: bounded independent evidence
 RECOVERY --> NORMAL: requalification and new goal
 HOLD --> ABORT: budget exhausted
 NORMAL --> EMERGENCY: immediate physical hazard
 ABORT --> SAFE_EXIT: feasible termination route
 EMERGENCY --> LATCHED: actual firmware action recorded
```

| 감시영역 | 감시값 | qualification 과 동작 |
|---|---|---|
| 기체 | pose/velocity/attitude·각속도·배터리·EKF quality | invalid field 를 0 으로 대체하지 않음; 상태 불명확시 이동 qualification 취소 |
| Flow/ToF | quality·표면전환·높이·기체 tilt | Flow/EKF drift bound 증가; ToF=world z 로 간주 금지 |
| Radio | session·source/arrival age·누락·송신실패·TTL | link degradation 감속, source stale 이면 새 goal 금지 |
| 영상 | arrival gap·capture age interval·sequence·detector confidence | fps 보다 worst-age 와 uncertainty 로 stage gate |
| 임무 | current stage·bounds·swept clearance·target residual | 잘못된 config/영역을 hazard 로 취급 |
| M3 | 상대속도·prediction age·landing support·escape | terminal qualification 상실시 validated exit |

## 5 단계별 무영상 정책과 임계값 산출

각 단계는 `A_max=min(A_pose,A_geometry,A_stop,A_target)`를 계산한다. A_pose 는 drift/error bound, A_geometry 는 clearance propagation, A_stop 은 남은거리와 braking, A_target 은 표적운동오차로부터 얻는다. 무측정 항목은 TO_BE_MEASURED 로 남기고 실행 profile 의 required value 가 없으면 거부한다.

| 단계 | 계속 이동 조건 | prediction distance | 중단·복구 |
|---|---|---|---|
| M1 넓은 nominal | state/map tube 와 제동여유 유효 | v A_max 이하 | staging 감속·재관측 |
| M1 정렬/접근 | landmark age 와 yaw bound | 접근 corridor 까지만 | 목표정렬 동결·scan |
| M2/Gate approach | entry-stop region 유효 | staging 까지 | 진입 금지 |
| M2/Gate passage | exit 까지 swept tube 사전 qualified | exit bound 내 | committed-exit 또는 safe-stop 선택 |
| M3 FAR | motion covariance 와 intercept 여유 | target CV bound 내 | 재요격/대기 |
| M3 terminal | 전체 descent·escape uncertainty 충족 | support polygon bound 내 | 장기 coast 금지·qualified exit |

정상 복귀는 단순 첫 영상이 아닌 독립 관측 일관성·state freshness·새 trajectory 검증 후 허용한다. automatic retry 는 count/time/distance budget 과 operator 정책에 제한한다.

## 6 완전 Radio 단절의 한계

지상 Supervisor 는 끊긴 Radio 로 정지·착륙을 명령할 수 없다. onboard commander timeout, high-level trajectory continuation, estimator fallback, motor-stop supervisor 동작은 탑재 firmware 별 확인 대상이다. frozen supervisor.c 의 1000ms emergency watchdog 은 enable 조건이 있고 ‘안전착륙’과 다르다. emergency-stop 은 모터정지/추락 위험이 있는 동작이며 일반 HOLD 와 혼동하지 않는다. 검증되지 않은 자동 DISARM 또는 실제 비행 emergency 동작을 이번 문서가 승인하지 않는다.

## 탑재 버전과 구분한 frozen watchdog 확인

CODE_VERIFIED: frozen A4 `src/modules/src/supervisor.c:59`와 60 은 commander WDT warning500ms, shutdown2000ms 를 정의하고 331~335 행에서 setpointAge 로 판정한다. warning 처리의 430~436 행은 XY 를 disable 하고 roll/pitch 를 0 으로, yaw rate 를 0 으로 바꾸며, stop 처리 441~442 행은 nullSetpoint 로 모터를 멈춘다. 이는 제어된 지상착륙 보증이 아니다. high-level commander 가 setpoint 를 계속 생성하는 경우 링크 손실과 setpointAge 는 다른 사건이다. 탑재 firmware 일치성과 실제 조합 동작은 UNKNOWN 이다.

