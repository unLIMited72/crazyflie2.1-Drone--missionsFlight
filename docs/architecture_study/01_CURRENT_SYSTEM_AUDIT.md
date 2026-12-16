# 현재 시스템 감사

2026-11-15 · CODE_VERIFIED는 소스 존재와 동작 경로 확인이며 실기체 성능 인증이 아니다. SIMULATED는 저장된 시뮬레이션 기록의 주장이다. 이번 연구에서는 기존 파일 수정, 빌드, 런처 실행, 하드웨어 연결을 하지 않았다.

## 1 조사 범위와 자료의 우선순위

README, HANDOFF, PROJECT_DETAILED_ANALYSIS_KO의 구조와 해당 실제 소스를 대조했다. 과거 분석 문서의 HEAD와 절대경로는 현재 배포 트리의 재현성 보증이 아니다. 모든 아래 경로는 `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/` 기준이며 근거 부록의 실제 줄 번호로 연결된다. 패키지별 입력/출력 세부 목록과 timer/parameter는 부록에 소스 그대로 인용한다. 자동 생성 메시지 정의도 부록에 포함한다.

```mermaid
flowchart LR
 MuJoCo --> Firmware[Crazyflie A4 firmware]
 MuJoCo --> GAP8
 Firmware --> UART --> GAP8 --> ESP32 --> Gateway
 Gateway --> Image[Image + Metadata + FrameEgoState]
 Firmware --> CRTP --> Assembler --> VehicleState
 Image --> Perception --> Guidance
 VehicleState --> Guidance
 TopLevel --> Owner[CommandRouter owner generation]
 Guidance --> Owner --> Backend --> Firmware
 VehicleState --> Safety --> Owner
```

## 2 구성요소별 판정

| 패키지 | 구현 기능·알고리즘 | 상태·실행 조건 | 실기체 문제 | 권고 |
|---|---|---|---|---|
| crazyflie_top_level | Child start/status, mission sequence, run ID 및 제어권 이전 | STARTUP/M1/M2/M3/FINAL_LANDING/COMPLETE 및 실패 종료 | Gate가 child 내부에 숨고 pause/restart 재검증 계약 부족 | run/generation/idempotency 유지, Gate 독립 Child로 수정 |
| crazyflie_startup | 입력 신선도·ARM 응답·상승·안정화 dwell 확인 | 50ms tick; 기본 camera 불필수, ToF 필수, 목표 높이 1m | 관측 가능성과 estimator convergence가 같은 조건 아님 | 기본 FSM 재사용, EKF/flow/시각 qualification 추가 |
| crazyflie_autonomy | VehicleState aggregation, exclusive owner, TTL·sequence·generation, hover/discrete backend | owner 교체와 안전 지시가 motion보다 우선 | latest 값은 capture state가 아니며 host TTL은 기내 만료 보증 아님 | 단일 writer·epoch 검증 유지, trajectory lease/명령 mode 계약 추가 |
| crazyflie_safety | freshness·속도·자세·센서 감시, dwell/hysteresis | missionPhase + coherent context에서 개입; M3 hold 억제 | 카메라 요구가 M3에서 꺼져 있고 stage별 risk 계약 부족 | 독립 감시 유지, 경로·belief·통신·M3 terminal qualification 추가 |
| crazyflie_final_landing | ToF·속도·접촉 후보 dwell, disarm 이후 새 status 확인 | 50ms tick; handoff와 armed 상태 검사 | ToF만으로 로버 지지 접촉을 증명 못함 | 신선한 armed=false 요구 유지, 접촉증거 모듈로 교체 |
| dynamic_drone_marker_perception | ArUco, iterative/IPPE 계열 PnP, tracker, 이미지/ego join | 카메라 이벤트; ego/meta 동시성 요구 | 324×244 보정과 frame ego 의존; 인쇄 외형을 PnP 크기로 사용 | 검출/pose core 재사용, camera model·시간결합·마커 실측 재설계 |
| dynamic_drone_m1_guidance | marker 순서·정렬·접근·복구·종단 Gate | 관측과 상태 입력, terminal gate in-process | 영상 간격 의존, 고정 marker-route 가정 | route/state 추종+landmark correction으로 수정 |
| dynamic_drone_gate_core | boundary tracking, safe opening·폭 기반 depth, 정렬·commit·거리 clearance | stale timeout과 acquisition/consensus | 고정 pixel threshold/알려진 폭/표면 스타일 의존 | clearance 계산 재사용, 독립 Gate child와 3D polygon으로 확장 |
| dynamic_drone_m2_perception | ring contour/tracking, block gap ground geometry, wall 방향/끝단 | 이미지+ego 이벤트 | wall core의 321 등 pixel 상수와 지면 가정, block≠실제 원기둥 | 기하 core 참조 재사용; 160 해상도/원기둥 관측 검증 후 적용 |
| dynamic_drone_m2_guidance | ring 정렬·passage, block active view, wall 우회, Gate | 상태 tick+새 관측; TTL·stale gates | 기존 링3개+특정 블록/벽 시퀀스는 현장 배치 아님 | 공통 obstacle transaction+plugin 구조로 교체 |
| dynamic_drone_m3_rover_tracker | PnP 후보 선택, height constraint, ego 변환, innovation gate·속도 추정 | frame-associated ego와 영상/marker cache | marker 높이 .6m, pad .285m 및 고정 transform; 지연·ego 오차 | 후보 선택·gating 재사용; capture-time uncertainty와 variable dt filter 추가 |
| dynamic_drone_m3_guidance | FAR/MID/NEAR/PRE_TERMINAL/VISUAL_TRANSFER/TERMINAL·접촉·DISARM | 상태·rover 추정·prediction age 및 safe region | .2m/s 직선 feedforward, 현 제한으로1m/s 추격 불가 | 단계 분리 철학 유지; intercept feasibility와 접촉 검증 재설계 |
| dynamic_drone_camera_gateway | TCP native parser, latest frame queue, Image/meta/ego 공통 ROS stamp | 5ms publish timer; fault injection 별도 | ROS stamp는 발행시각; NanoCockpit v10 수신기와 native protocol을 동일시 불가 | native adapter는 SITL용 유지, 실기체 입력 adapter 분리 |
| dynamic_drone_crtp_adapter | 3개 log block latest assembler, freshness·단위변환·quaternion normalize | state/health timer; 모든 block fresh 조건 | Block별 Host 도착시각으로 조립하며 원 측정시각 이력 아님 | legacy adapter 유지, source-timestamp history 추가 |
| dynamic_drone_crtp_bringup | frozen A4 params·camera·mission launch, competition-v3 graph | profile 선택 | v3는 기존 mission FSM을 로드하지 않는 관측 연결 profile | simulation/real/competition 설정을 분리하여 유지 |

각 package의 구체적 Topic·Service·주기·timeout은 아래 근거 부록과 설정 원문을 따른다. Action 사용 여부는 이름만으로 추정하지 않는다. 현재 기본 구현은 Topic/Service 기반이고 새 NavigationGoal Action은 PROPOSED다.

## 3 좌표와 시간

CODE_VERIFIED: CRTP adapter는 gyro deg/s→rad/s, ToF mm→m, acceleration g→m/s², quaternion normalize를 수행한다. Body FLU와 camera optical을 혼용하면 좌우·yaw 부호가 뒤집힐 수 있다. frame ego 경로와 Radio latest state 경로는 별개다. StateAssembler의 수신 freshness는 각 log block의 동시 측정성을 보장하지 않는다. ROS 공통 stamp로 join됐다는 사실만으로 capture-time 정확성이 생기지 않는다.

## 4 성과와 미검증 범위

SIMULATED: `.local/verification/20261114_201054/result.json`에는 phase 진행, COMPLETE, disarm, rover contact 샘플34개가 있으나 pass_e2e=false이고 `Safety actuation disabled: MISSION_3`가 기록됐다. 기능 완료와 안전 검증 통과를 분리한다. 종료 전환 race라는 설명은 ASSUMPTION이며 확정 원인 아님.

SIMULATED: `.local/arena_integrated_v3/validation.json`은 치수·모델접촉·Spawn 시야 검사 통과 기록이다. marker_detection.json의 다섯 높이 검사는 정적 카메라 pose이며 실기체 이륙 검증이 아니다. tests/competition_marker_pose.cpp 역시 렌더와 합성 square 자료 기반이다. Native 최근 실행의 Operation not permitted 기록은 연결 실행 성공 증거가 아니다. 한 번의 SITL 성공은 반복 성공률을 제공하지 않는다.

## 5 경기장 비교와 권고 기준

운영 조건상 M1/M2 각4×5m, M3 4×7m, 차량322×220×251mm, 속도 기본1m/s(조정가능), 마커 지면70~100cm 계획을 제공한다. 현재 그 폴더에는 XML/URDF/MJCF가 없다. 사용자 설명의 ‘간략 MuJoCo 모델 존재’와 실제 목록이 다르다.

CODE_VERIFIED: frozen vendor/sim_final/world.xml은 기존 큰 경기장과 마커·로버를 포함한다. integrated_v2는 직선 로버·0.2m/s·연장 도로를 쓴다. integrated_v3는 X=0~5/5~10/10~17, Y=±2, ring/pillar/wall 및 연결 gate, 1m/s capsule path다. 기본 spawn(.8,−.75,.1), yaw0, 첫ID1(2.6,−.75,1.05)이며 벽/망 collision box와 시각 mesh가 별개다. 차량은 mocap prescribed motion이며 wheel-driven model이 아니다. 실제 로버 가속도, 접촉 마찰, 마커-패드 transform, 비행고도는 UNKNOWN.

향후 기준은 v3의 공개 치수 + 외부 scenario schema로 권고한다. v1/v2는 회귀 시험용으로 보존한다. v3의 링 크기, Gate 크기, 마커 ID별 배치, 순환 경로, 울타리2.8m, landing pad는 ASSUMPTION이다. 마커21×20cm 전체를 검은 code로 늘린 현재 v3 및 직사각 PnP는 제작 외형을 code 크기로 해석한 것이므로 실기체 기준으로 채택하지 않는다. 검은 정사각 변 길이를 측정해야 한다. 이 연구에서는 모델을 수정하지 않았다.

## 6 재사용 범위

유지: 단일 명령 송신자, request/run/generation/sequence, stale rejection, child heartbeat, 접촉후 새 disarm status 확인, 기하학 clearance와 active view 철학.
수정: 시간계약, radio history, 실기체 상태 quality, stage별 안전정책, marker camera calibration, config registry.
대체: Wi-Fi 완전 ego 의존 기본안, 고정 pixel threshold, 임의 marker 높이·pad offset, 무조건 직선 로버 추격, 영상 사라짐만으로 완료 판단하는 단축 경로.

## 증거 부록 A 실제 소스 인터페이스 및 설정

각 항목은 읽은 소스의 줄 번호다. 전체 구현은 연결된 파일에서 확인한다. 같은 패키지의 core/header/설정도 함께 읽고 후보 설계를 구분했다.

### crazyflie_top_level

[crazyswarm2_ws/src/crazyflie_top_level/config/top_level_m1_m2_m3_v2.yaml]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_top_level/config/top_level_m1_m2_m3_v2.yaml)

```text
1: crazyflie_top_level_node:
2:   ros__parameters:
3:     mission_sequence:
4:     - STARTUP
5:     - MISSION_1
6:     - MISSION_2
7:     - MISSION_3
8:     - FINAL_LANDING
9:     child_endpoints.MISSION_1: /MISSION_1/control
10:     child_endpoints.MISSION_2: /MISSION_2/control
11:     owner_activation_timeout_ms: 2000
12:     child_start_timeout_ms: 2000
13:     child_status_timeout_ms: 2500
14:     abort.min_start_z_m: 0.7
15:     abort.max_start_z_m: 2.5
16:     child_endpoints.MISSION_3: /MISSION_3/control
```

[crazyswarm2_ws/src/crazyflie_top_level/include/crazyflie_top_level/top_level_fsm_core.hpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_top_level/include/crazyflie_top_level/top_level_fsm_core.hpp)

```text
10:   explicit TopLevelFsmCore(std::vector<Phase> sequence);
17:     const std::string & owner, std::uint64_t generation,
21:     const std::string & owner, std::uint64_t generation,
25:     std::uint64_t generation, std::uint64_t backend_session,
49:   std::vector<Phase> sequence_;
60:   std::uint64_t last_status_sequence_{0};
67:   enum class Pending {NONE, START_OWNER, PAUSE_OWNER, RESUME_OWNER, ABORT_FENCE,
```

[crazyswarm2_ws/src/crazyflie_top_level/include/crazyflie_top_level/top_level_node.hpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_top_level/include/crazyflie_top_level/top_level_node.hpp)

```text
33:   std::uint64_t expected_generation_{0}, expected_session_{0};
```

[crazyswarm2_ws/src/crazyflie_top_level/include/crazyflie_top_level/top_level_types.hpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_top_level/include/crazyflie_top_level/top_level_types.hpp)

```text
9: enum class Phase {IDLE, STARTUP, MISSION_1, MISSION_2, MISSION_3, FINAL_LANDING, COMPLETE};
10: enum class Execution {READY, ACTIVATING_OWNER, STARTING_CHILD, RUNNING, PAUSING, PAUSED,
13: enum class ChildState {IDLE, STARTED, RUNNING, PAUSED, STOPPED, COMPLETED, FAILED};
14: enum class OutputKind {ACTIVATE_OWNER, RESUME_ROUTER, CONTROL_CHILD};
22:   std::uint64_t generation{0};
30:   std::uint64_t generation{0};
32:   std::uint64_t sequence{0};
46:   std::uint64_t generation{0};
64:   std::uint64_t failure_status_sequence{0};
```

[crazyswarm2_ws/src/crazyflie_top_level/src/top_level_fsm_core.cpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_top_level/src/top_level_fsm_core.cpp)

```text
8: TopLevelFsmCore::TopLevelFsmCore(std::vector<Phase> sequence) : sequence_(std::move(sequence))
9: {if (!validSequence()) {throw std::invalid_argument("invalid mission sequence");}}
20:   if (sequence_.size() < 2U || sequence_.front() != Phase::STARTUP ||
21:     sequence_.back() != Phase::FINAL_LANDING) {return false;}
22:   std::set<Phase> unique(sequence_.begin(), sequence_.end());
23:   return unique.size() == sequence_.size() && unique.count(Phase::IDLE) == 0U &&
47:   state_.failure_status_sequence = 0; state_.failure_stamp_sec = 0;
51:   state_.phase = sequence_[index_]; requestOwner(); return true;
66:     active_run_id_, state_.generation, "PAUSE"}); return true;
87:       active_run_id_, state_.generation, "RESUME"});
91:       active_run_id_, state_.generation, "RESUME"});
129:   const std::string & owner, std::uint64_t generation, std::uint64_t backend_session,
135:   if (!accepted || owner != state_.active_child || generation == 0U) {
138:   state_.router_owner = owner; state_.generation = generation; state_.backend_session = backend_session;
146:   const std::string & owner, std::uint64_t generation, std::uint64_t backend_session,
152:   if (!accepted || owner != expected || generation == 0U || backend_session != state_.backend_session) {
155:   state_.router_owner = owner; state_.generation = generation; state_.resume_required = false;
169:   child_acknowledged_ = false; completion_consumed_ = false; last_status_sequence_ = 0;
172:     active_run_id_, state_.generation, "START"});
182:     active_run_id_, state_.generation, command});
199:     status.generation != state_.generation || status.control_request_id != pending_control_request_ ||
200:     status.sequence <= last_status_sequence_) {return false;}
202:     if (!early_status_.empty() && status.sequence <= early_status_.back().sequence) {return false;}
211:   index_ = sequence_.size() - 1U;
218:       state_.mission_run_id, state_.generation, "RESUME"});
230:   state_.failure_status_sequence = status.sequence;
263:   if (status.sequence <= last_status_sequence_ || completion_consumed_) {return;}
270:   last_status_sequence_ = status.sequence; state_.child_state = status.state;
318:         index_ + 1U == sequence_.size() - 1U &&
319:         sequence_[index_ + 1U] == Phase::FINAL_LANDING) {
335:     if (++index_ >= sequence_.size()) {
341:     state_.phase = sequence_[index_]; requestOwner();
346:   std::uint64_t generation, std::uint64_t backend_session, const std::string & mode,
358:     m3_disarm_announced_ && owner == "MISSION_3" && generation == state_.generation &&
376:       state_.safety_blocked = true; state_.progress_blocked = true; state_.generation = generation;
384:   if (state_.generation != 0U && previous_session != 0U && backend_session != previous_session) {
439:   switch (value) {case Phase::IDLE:return "IDLE"; case Phase::STARTUP:return "STARTUP";
440:     case Phase::MISSION_1:return "MISSION_1"; case Phase::MISSION_2:return "MISSION_2";
441:     case Phase::MISSION_3:return "MISSION_3"; case Phase::FINAL_LANDING:return "FINAL_LANDING";
442:     case Phase::COMPLETE:return "COMPLETE";} return "UNKNOWN";
```

[crazyswarm2_ws/src/crazyflie_top_level/src/top_level_node.cpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_top_level/src/top_level_node.cpp)

```text
22:     "mission_sequence", {"STARTUP", "MISSION_1", "MISSION_2", "MISSION_3", "FINAL_LANDING"});
37:   required_children_ = get_parameter("mission_sequence").as_string_array();
47:   firmware_sub_=create_subscription<crazyflie_interfaces::msg::Status>("/cf231/status",10,
64:   status_pub_ = create_publisher<crazyflie_autonomy_interfaces::msg::MissionStatus>(
66:   router_sub_ = create_subscription<crazyflie_autonomy_interfaces::msg::RouterStatus>(
71:           message->status_sequence <= router_.status_sequence) {return;}
78:          message->generation!=before.generation || message->execution_mode=="FAULT")) {
81:       if (!terminating_) core_.routerStatus(message->node_instance_id, message->active_owner, message->generation,
86:           router_.generation == expected_generation_ && router_.backend_session == expected_session_ &&
94:   child_sub_ = create_subscription<crazyflie_autonomy_interfaces::msg::ChildStatus>(
99:   vehicle_sub_ = create_subscription<dynamic_drone_crtp_interfaces::msg::CrtpState>(
105:   control_service_ = create_service<crazyflie_autonomy_interfaces::srv::MissionControl>(
150:   heartbeat_ = create_wall_timer(std::chrono::milliseconds(500), [this]() {heartbeat();});
173:           expected_owner_=response->active_owner; expected_generation_=response->generation;
176:             core_.ownerResult(id,response->accepted,response->active_owner,response->generation,
187:       request->expected_generation = output.generation;
195:           expected_owner_=response->active_owner; expected_generation_=response->generation;
198:             core_.resumeResult(id,response->accepted,response->active_owner,response->generation,
211:       request->run_id = output.run_id; request->router_generation = output.generation;
236:       q->router_generation=active_child_request_.generation;
266:   q->expected_generation=router_.generation;q->expected_backend_session=router_.backend_session;
303:   const bool valid = core_.childStatus({message.child_id, message.run_id, message.router_generation,
304:     message.control_request_id, message.status_sequence, parseChildState(message.state), message.reason,
360:   message.router_owner = state.router_owner; message.router_generation = state.generation;
372:   message.failure_status_sequence = state.failure_status_sequence;
373:   message.failure_timestamp.sec = state.failure_stamp_sec;
374:   message.failure_timestamp.nanosec = state.failure_stamp_nanosec;
```

### crazyflie_startup

[crazyswarm2_ws/src/crazyflie_startup/config/startup.yaml]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_startup/config/startup.yaml)

```text
1: crazyflie_startup_node:
2:   ros__parameters:
3:     vehicle_id: "cf231"
4:     precheck_timeout_s: 3.0
5:     countdown_s: 2.0
6:     require_camera: false
7:     require_tof: true
8:     require_flow: false
9:     camera_timeout_s: 1.0
10:     camera_observation_window_s: 1.0
11:     camera_min_frames: 2
12:     tof_timeout_s: 0.5
13:     tof_observation_window_s: 1.0
14:     tof_min_samples: 2
15:     arm_timeout_s: 3.0
16:     takeoff_height_m: 1.0
17:     takeoff_duration_s: 3.0
18:     ascent_start_timeout_s: 4.0
19:     takeoff_timeout_s: 10.0
20:     telemetry_loss_timeout_s: 0.5
21:     altitude_tolerance_m: 0.10
22:     vertical_velocity_tolerance_mps: 0.10
23:     stabilization_dwell_s: 0.5
```

[crazyswarm2_ws/src/crazyflie_startup/include/crazyflie_startup/crtp_state_input.hpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_startup/include/crazyflie_startup/crtp_state_input.hpp)

```text
31:  uint64_t status_sequence{}; uint32_t tof_samples{};
47:   const uint32_t stamp=m.timestamp&0xffffffU;
53:  raw_timeout_(node.declare_parameter("raw_timeout_s",0.3)),
54:  status_timeout_(node.declare_parameter("status_timeout_s",2.5)),
55:  health_timeout_(node.declare_parameter("health_timeout_s",2.5)) {
58:   motion_sub_=node.create_subscription<Raw>(base+"/crtp_motion",qos,[this](Raw::ConstSharedPtr m){
62:   attitude_sub_=node.create_subscription<Raw>(base+"/crtp_attitude",qos,[this](Raw::ConstSharedPtr m){
71:   state_sub_=node.create_subscription<State>(base+"/crtp/state",qos,[this](State::ConstSharedPtr m){state_=*m;state_at_=secondsNow();});
72:   status_sub_=node.create_subscription<Status>(base+"/status",qos,[this](Status::ConstSharedPtr m){
73:    value_.status_at=secondsNow();++value_.status_sequence;
77:   health_sub_=node.create_subscription<std_msgs::msg::Bool>(base+"/crtp/health",rclcpp::QoS(1).reliable().transient_local(),[this](std_msgs::msg::Bool::ConstSharedPtr m){value_.health=m->data;health_at_=secondsNow();});
```

[crazyswarm2_ws/src/crazyflie_startup/include/crazyflie_startup/startup_fsm_core.hpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_startup/include/crazyflie_startup/startup_fsm_core.hpp)

```text
11:     std::uint64_t generation, double now_s);
```

[crazyswarm2_ws/src/crazyflie_startup/include/crazyflie_startup/startup_node.hpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_startup/include/crazyflie_startup/startup_node.hpp)

```text
25:  uint64_t run_session_{0},revision_{0},status_sequence_{0};
```

[crazyswarm2_ws/src/crazyflie_startup/include/crazyflie_startup/startup_types.hpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_startup/include/crazyflie_startup/startup_types.hpp)

```text
8: enum class StartupState {IDLE, PRECHECK, COUNTDOWN, ARM_CHECK, ARMING, TAKEOFF,
10: enum class OutputKind {ARM, TAKEOFF};
13:   double precheck_timeout_s{3.0}, countdown_s{2.0}, arm_timeout_s{3.0};
15:   double ascent_start_timeout_s{4.0}, takeoff_timeout_s{10.0};
16:   double telemetry_loss_timeout_s{0.5};
20:   double camera_timeout_s{1.0}, camera_observation_window_s{1.0};
21:   double tof_timeout_s{0.5}, tof_observation_window_s{1.0};
38:   std::uint64_t generation{0}; std::string failure_reason;
```

[crazyswarm2_ws/src/crazyflie_startup/src/startup_fsm_core.cpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_startup/src/startup_fsm_core.cpp)

```text
9:   const double values[] = {config.precheck_timeout_s, config.countdown_s, config.arm_timeout_s,
10:     config.takeoff_height_m, config.takeoff_duration_s, config.ascent_start_timeout_s,
11:     config.takeoff_timeout_s, config.telemetry_loss_timeout_s, config.altitude_tolerance_m,
13:     config.camera_timeout_s, config.camera_observation_window_s,
14:     config.tof_timeout_s, config.tof_observation_window_s};
19:   std::uint64_t generation, double now_s)
21:   if (run_id == state_.run_id && control_request_id == state_.control_request_id && !run_id.empty()) return generation == state_.generation && state_.state != StartupState::IDLE;
22:   if (state_.state != StartupState::IDLE || run_id.empty() || control_request_id.empty() || generation == 0U) return false;
25:   state_.run_id = run_id; state_.control_request_id = control_request_id; state_.generation = generation;
55:       else if (now_s - state_since_ >= config_.precheck_timeout_s) fail("PRECHECK_TIMEOUT");
69:       else if (now_s - state_since_ >= config_.arm_timeout_s) fail("ARM_TIMEOUT");
72:       if (command_pending_ && now_s-state_since_ >= config_.arm_timeout_s) {fail("TAKEOFF_RESPONSE_TIMEOUT"); return;}
82:         if (now_s - telemetry_invalid_since_ >= config_.telemetry_loss_timeout_s) {
92:         now_s - takeoff_started_ >= config_.ascent_start_timeout_s) {
98:       } else if (now_s - takeoff_started_ >= config_.takeoff_timeout_s) {
106:         if (now_s - telemetry_invalid_since_ >= config_.telemetry_loss_timeout_s) {
118:       else if (now_s - takeoff_started_ >= config_.takeoff_timeout_s) fail("STABILIZATION_TIMEOUT");
```

[crazyswarm2_ws/src/crazyflie_startup/src/startup_node.cpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_startup/src/startup_node.cpp)

```text
10:   c.precheck_timeout_s = node.declare_parameter<double>("precheck_timeout_s", 3.0);
15:   c.camera_timeout_s = node.declare_parameter<double>("camera_timeout_s", 1.0);
18:   c.tof_timeout_s = node.declare_parameter<double>("tof_timeout_s", 0.5);
21:   c.arm_timeout_s = node.declare_parameter<double>("arm_timeout_s", 3.0);
24:   c.ascent_start_timeout_s = node.declare_parameter<double>("ascent_start_timeout_s", 4.0);
25:   c.takeoff_timeout_s = node.declare_parameter<double>("takeoff_timeout_s", 10.0);
26:   c.telemetry_loss_timeout_s = node.declare_parameter<double>("telemetry_loss_timeout_s", 0.5);
36:  request_timeout_=declare_parameter("request_timeout_s",1.5);
38:  status_pub_=create_publisher<crazyflie_autonomy_interfaces::msg::ChildStatus>("/top_level/child_status",20);
40:  control_service_=create_service<Control>("~/control",[this](Control::Request::SharedPtr q,Control::Response::SharedPtr r){control(*q,*r);});
41:  router_sub_=create_subscription<Router>("/crazyflie_autonomy_node/router_status",10,[this](Router::ConstSharedPtr m){
45:  timer_=create_wall_timer(50ms,[this](){tick();});
50:  router_.generation==core_.snapshot().generation&&router_.node_instance_id==run_instance_&&
61:  if(q.run_id==old.run_id&&q.control_request_id==old.control_request_id&&q.router_generation==old.generation&&old.state!=StartupState::IDLE){r.accepted=true;r.reason="duplicate; current state retained";return;}
64:  router_.active_owner!="STARTUP"||router_.generation!=q.router_generation||router_.node_instance_id.empty()||
68:  if(!old.run_id.empty()&&q.router_generation==old.generation&&router_.node_instance_id==run_instance_){r.reason="new authority epoch required";return;}
70:  r.accepted=core_.start(q.run_id,q.control_request_id,q.router_generation,secondsNow());
82:  o.tof_valid=v.tof_valid;o.tof_fresh=v.tof_valid && t-v.tof_at<config_.tof_timeout_s;o.tof_samples=v.tof_samples;
96:   q->owner="STARTUP";q->generation=s.generation;q->command_id=output.command_id;
97:   q->issued_at=now();q->ttl_ms=500;q->target_height_m=output.height_m;q->duration_s=output.duration_s;
99:   auto sent=discrete_->async_send_request(q,[this,revision,run=s.run_id,generation=s.generation,id=output.command_id,kind=output.kind](rclcpp::Client<Discrete>::SharedFuture f){
103:    if(revision!=revision_||!active()||!context()||core_.snapshot().run_id!=run||core_.snapshot().generation!=generation)return;
105:    try{auto r=f.get();if(r->generation!=generation||r->backend_session!=run_session_){core_.externalFailure("RESPONSE_CONTEXT_MISMATCH");return;}
110:   RCLCPP_INFO(get_logger(),"submit %s run=%s generation=%llu",q->action.c_str(),s.run_id.c_str(),static_cast<unsigned long long>(s.generation));
115:  m.stamp=now();m.child_id="STARTUP";m.run_id=s.run_id;m.router_generation=s.generation;
116:  m.control_request_id=stop_control_id_.empty()?s.control_request_id:stop_control_id_;m.status_sequence=++status_sequence_;m.state=state;m.reason=reason;
```

### crazyflie_autonomy

[crazyswarm2_ws/src/crazyflie_autonomy/config/autonomy.yaml]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy/config/autonomy.yaml)

```text
1: crazyflie_autonomy_node:
2:   ros__parameters:
3:     use_sim_time: false
4:     vehicle_id: cf231
5:     ros_hover_yaw_sign: 1.0
6:     raw_timeout_s: 0.3
7:     status_timeout_s: 2.5
8:     health_timeout_s: 2.5
9:     status_log_rate_hz: 1.0
10:     emergency_tof_threshold_m: 0.12
11:     emergency_touchdown_dwell_ms: 500
```

[crazyswarm2_ws/src/crazyflie_autonomy/include/crazyflie_autonomy/autonomy_node.hpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy/include/crazyflie_autonomy/autonomy_node.hpp)

```text
62:     std::uint64_t generation{0};
72:     std::uint64_t expected_generation{0};
77:     std::uint64_t generation{0};
86:     std::uint64_t expected_generation{0};
90:     std::uint64_t generation{0};
119:   std::uint64_t router_status_sequence_{0};
```

[crazyswarm2_ws/src/crazyflie_autonomy/include/crazyflie_autonomy/command_router.hpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy/include/crazyflie_autonomy/command_router.hpp)

```text
57:   // Sensor ingestion only, not a command ingress. Duplicates cannot renew freshness.
```

[crazyswarm2_ws/src/crazyflie_autonomy/include/crazyflie_autonomy/command_router_types.hpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy/include/crazyflie_autonomy/command_router_types.hpp)

```text
12: enum class CommandOwner {NONE, STARTUP, MISSION_1, MISSION_2, MISSION_3, FINAL_LANDING};
13: enum class EffectiveOwner {NONE, NOMINAL, SAFETY};
14: enum class SafetyDirective {NORMAL, HOLD, EMERGENCY_LAND};
15: enum class ExecutionMode
20: enum class RouterResultCode
30:   std::uint64_t generation{0};
38:   std::uint64_t generation{0};
39:   std::uint64_t sequence{0};
47:   std::uint64_t generation{0};
67:   std::chrono::milliseconds tick_period{50};
76:   std::uint64_t generation{0};
```

[crazyswarm2_ws/src/crazyflie_autonomy/include/crazyflie_autonomy/command_types.hpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy/include/crazyflie_autonomy/command_types.hpp)

```text
10: enum class DiscreteAction {ARM, DISARM, TAKEOFF, LAND, NOTIFY_SETPOINTS_STOP};
27: enum class SubmitStatus
54: enum class ServiceOutcome
```

[crazyswarm2_ws/src/crazyflie_autonomy/include/crazyflie_autonomy/router_vehicle_state.hpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy/include/crazyflie_autonomy/router_vehicle_state.hpp)

```text
15:   std::uint64_t status_sequence{0};
```

[crazyswarm2_ws/src/crazyflie_autonomy/src/autonomy_node.cpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy/src/autonomy_node.cpp)

```text
41: const char * freshness(bool valid)
85:   std::uint32_t ttl_ms, std::chrono::steady_clock::time_point & deadline)
87:   if (ttl_ms == 0U || ttl_ms > 5000U) {return false;}
91:   const auto ttl_ns = static_cast<std::int64_t>(ttl_ms) * 1000000LL;
125:   router_status_publisher_ = create_publisher<
127:   activate_owner_service_ = create_service<
134:   submit_motion_service_ = create_service<
141:   submit_discrete_service_ = create_service<
148:   apply_safety_service_ = create_service<
155:   resume_normal_service_ = create_service<
162:   router_status_timer_ = create_wall_timer(
167:   status_timer_ = create_wall_timer(status_period, [this]() {logStatus();});
190:     response.generation = cached.generation;
204:   response.generation = status.generation;
208:     response.active_owner, response.generation, response.backend_session, response.reason});
217:   if (!deadlineFromRos(now(), request.issued_at, request.ttl_ms, deadline)) {
219:     response.reason = "invalid, expired, or future timestamp/TTL";
224:   command.generation = request.generation;
225:   command.sequence = request.sequence;
232:   response.generation = result.generation;
242:     !deadlineFromRos(now(), request.issued_at, request.ttl_ms, deadline))
245:     response.reason = "invalid request_id, timestamp, or TTL";
250:   command.generation = request.generation;
268:   response.generation = result.generation;
280:       cached.expected_generation != request.expected_generation ||
289:     response.generation = cached.generation;
302:       response.generation = status.generation;
307:         request.expected_generation, request.expected_backend_session, response.accepted,
308:         response.effective_directive, response.router_mode, response.generation,
317:   if (request.expected_generation != status.generation) {
318:     finish(false, "router generation mismatch"); return;
341:   // Fence consumers immediately when Safety changes authority/generation.
343:   // old-generation commands and misclassify the safety takeover as a failure.
355:       cached.expected_generation != request.expected_generation ||
360:     response.generation = cached.generation; response.backend_session = cached.backend_session;
366:       response.active_owner = ownerName(status.nominal_owner); response.generation = status.generation;
370:         request.expected_generation, request.expected_backend_session, response.accepted,
371:         response.active_owner, response.generation, response.backend_session,
379:   if (request.expected_generation != status.generation) {
380:     finish(false, "router generation mismatch"); return;
394:   message.status_sequence = ++router_status_sequence_;
396:   message.generation = status.generation;
440:     vehicle_id_.c_str(), freshness(vehicle.height_valid), freshness(vehicle.ready),
441:     freshness(vehicle.status_valid), endpoints ? "AVAILABLE" : "UNAVAILABLE",
```

[crazyswarm2_ws/src/crazyflie_autonomy/src/command_router.cpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy/src/command_router.cpp)

```text
35:   std::uint64_t latest_motion_sequence{0};
45:   std::uint64_t touchdown_status_sequence{0};
46:   std::uint64_t emergency_generation{0}, emergency_session{0};
103:   timer_ = node.create_wall_timer(config.tick_period, [this]() {tick();});
118:     config.tick_period <= std::chrono::milliseconds::zero() ||
145:     return {RouterResultCode::REJECTED_INVALID, state_->status.generation, "NONE cannot execute"};
151:     return {RouterResultCode::REJECTED_MODE, state_->status.generation, "landing is fenced"};
156:     return {RouterResultCode::REJECTED_SAFETY, state_->status.generation,
161:     return {RouterResultCode::REJECTED_INVALID, state_->status.generation, input.reason};
164:     return {RouterResultCode::REJECTED_MODE, state_->status.generation,
169:   ++state_->status.generation;
171:   state_->latest_motion_sequence = 0;
187:       return {RouterResultCode::REJECTED_INVALID, state_->status.generation,
196:       return {RouterResultCode::BACKEND_FAILURE, state_->status.generation,
200:   return {RouterResultCode::ACCEPTED, state_->status.generation, "owner activated"};
208:       return RouterResult{code, state_->status.generation, detail};
213:   if (command.generation != state_->status.generation) {
214:     return reject(RouterResultCode::REJECTED_GENERATION, "motion generation is stale");
219:   if (!validHover(command.setpoint) || command.sequence <= state_->latest_motion_sequence) {
240:   state_->latest_motion_sequence = command.sequence;
245:   return {RouterResultCode::ACCEPTED, state_->status.generation, "latest motion selected"};
256:         return RouterResult{code, state_->status.generation, detail};
261:     if (request.generation != state_->status.generation) {
262:       return reject(RouterResultCode::REJECTED_GENERATION, "discrete generation is stale");
287:       if (key.first == request.generation && key.second == request.request_id) {
291:     state_->remembered_discrete.emplace_back(request.generation, request.request_id);
347:     return {RouterResultCode::BACKEND_FAILURE, state_->status.generation, submit.detail};
352:   return {RouterResultCode::ACCEPTED, state_->status.generation, "discrete submitted"};
362:       RouterResultCode::REJECTED_SAFETY, state_->status.generation,
370:       return {RouterResultCode::ACCEPTED, state_->status.generation,
377:       ++state_->status.generation;
380:       state_->emergency_generation = state_->status.generation;
391:       return {RouterResultCode::ACCEPTED, state_->status.generation,
401:     return {RouterResultCode::ACCEPTED, state_->status.generation,
413:     return {RouterResultCode::REJECTED_INVALID, state_->status.generation,
418:   ++state_->status.generation;
420:   state_->latest_motion_sequence = 0;
428:       return {RouterResultCode::BACKEND_FAILURE, state_->status.generation,
434:     return {RouterResultCode::ACCEPTED, state_->status.generation, "Safety HOLD active"};
446:   state_->emergency_generation = state_->status.generation;
471:     return {RouterResultCode::BACKEND_FAILURE, state_->status.generation,
474:   return {RouterResultCode::ACCEPTED, state_->status.generation,
487:     return {RouterResultCode::REJECTED_MODE, state_->status.generation,
492:     return {RouterResultCode::REJECTED_INVALID, state_->status.generation, input.reason};
495:     return {RouterResultCode::BACKEND_FAILURE, state_->status.generation, "streaming fence closed"};
502:   ++state_->status.generation;
505:   state_->latest_motion_sequence = 0;
508:   return {RouterResultCode::ACCEPTED, state_->status.generation,
598:     ++state_->status.generation;
612:     state_->latest_motion_sequence = 0;
625:   if (state_->last_tick && tick_now - *state_->last_tick < state_->config.tick_period / 2) {
681:   if (s.status.execution_mode != ExecutionMode::FAULT) ++s.status.generation;
698:     s->status.generation != s->emergency_generation ||
726:   if (!stable) {s->touchdown_since.reset(); s->touchdown_status_sequence = 0; return;}
728:     s->touchdown_since = now; s->touchdown_status_sequence = v.status_sequence;
731:     v.status_sequence <= s->touchdown_status_sequence) return;
```

[crazyswarm2_ws/src/crazyflie_autonomy/src/crazyflie_command_client.cpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy/src/crazyflie_command_client.cpp)

```text
121:   hover_publisher_ = node.create_publisher<crazyflie_interfaces::msg::Hover>(
132:   timeout_timer_ = node.create_wall_timer(std::chrono::milliseconds(20), [weak_state, now_function]() {
```

[crazyswarm2_ws/src/crazyflie_autonomy/src/crtp_router_state_input.cpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy/src/crtp_router_state_input.cpp)

```text
12: : CrtpRouterStateInput(node.declare_parameter("raw_timeout_s", 0.3),
13:     node.declare_parameter("status_timeout_s", 2.5), node.declare_parameter("health_timeout_s", 2.5)) {
16:   motion_sub_ = node.create_subscription<crazyflie_interfaces::msg::LogDataGeneric>(
18:   attitude_sub_ = node.create_subscription<crazyflie_interfaces::msg::LogDataGeneric>(
20:   status_sub_ = node.create_subscription<crazyflie_interfaces::msg::Status>(
22:   state_sub_ = node.create_subscription<dynamic_drone_crtp_interfaces::msg::CrtpState>(
24:   health_sub_ = node.create_subscription<std_msgs::msg::Bool>(prefix + "/crtp/health",
28:   // A duplicate firmware log packet cannot renew source freshness. 24-bit wrap is allowed.
29:   const auto stamp = m.timestamp & 0xffffffU;
60:   status_at_ = now_(); state_.status_received = *status_at_; ++state_.status_sequence;
```

### crazyflie_safety

[crazyswarm2_ws/src/crazyflie_safety/config/safety_m1_m2_ring.yaml]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_safety/config/safety_m1_m2_ring.yaml)

```text
1: crazyflie_safety_monitor_node:
2:   ros__parameters:
3:     actuation_enabled: true
4:     phase_source: router
5:     use_sim_time: false
6:     freshness.raw_timeout_s: 0.3
7:     freshness.health_timeout_s: 2.5
8:     freshness.status_timeout_s: 2.5
9:     delivery.retry_interval_s: 0.25
10:     delivery.request_timeout_s: 0.75
11:     evaluation_rate_hz: 20.0
12:     status_heartbeat_s: 0.5
13:     topics.tof: /cf231/tof_surface_fast
14:     topics.flow: /cf231/flow_diagnostics
15:     freshness.projection_timeout_s: 0.15
16:     freshness.context_timeout_s: 1.0
17:     motion.horizontal_velocity.degraded_mps: 0.90
18:     motion.horizontal_velocity.hold_mps: 1.10
19:     motion.horizontal_velocity.emergency_mps: 1.50
20:     motion.vertical_velocity_up.degraded_mps: 0.60
21:     motion.vertical_velocity_up.hold_mps: 0.80
22:     motion.vertical_velocity_up.emergency_mps: 1.00
23:     motion.vertical_velocity_down.degraded_mps: 0.50
24:     motion.vertical_velocity_down.hold_mps: 0.70
25:     motion.vertical_velocity_down.emergency_mps: 1.00
26:     motion.attitude.degraded_rad: 0.3491
27:     motion.attitude.hold_rad: 0.5236
28:     motion.attitude.emergency_rad: 0.7854
29:     motion.yaw_rate.hold_rad_s: 2.0944
30:     motion.yaw_rate.emergency_rad_s: 3.1416
31:     motion.recovery_ratio: 0.80
32:     timing.hold_entry_dwell_s: 0.50
33:     timing.emergency_entry_dwell_s: 0.10
34:     timing.hold_recovery_dwell_s: 1.0
35:     emergency.automatic_threshold_enabled: true
36:     sensor_loss.pose.emergency_age_s: 1.50
37:     sensor_loss.kinematics.emergency_age_s: 0.75
38:     sensor_loss.status.emergency_age_s: 3.00
39:     sensor_loss.camera.degraded_age_s: 0.40
40:     sensor_loss.camera.hold_age_s: 1.50
41:     sensor_loss.camera.emergency_age_s: 4.50
42:     sensor_loss.camera.first_frame_grace_s: 1.50
43:     sensor_loss.tof.emergency_age_s: 0.90
44:     sensor_loss.flow.emergency_age_s: 0.90
45:     required_sensors.mission_1.camera: true
46:     required_sensors.mission_1.tof: false
47:     required_sensors.mission_1.flow: false
48:     required_sensors.mission_2.camera: true
49:     required_sensors.mission_2.tof: true
50:     required_sensors.mission_2.flow: true
51:     required_sensors.mission_3.camera: false
52:     required_sensors.mission_3.tof: false
53:     required_sensors.mission_3.flow: false
```

[crazyswarm2_ws/src/crazyflie_safety/include/crazyflie_safety/safety_monitor_node.hpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_safety/include/crazyflie_safety/safety_monitor_node.hpp)

```text
36:   double projection_timeout_s_{0.15};
37:   double context_timeout_s_{1.0};
56:   std::uint64_t camera_session_{0}, camera_capture_tick_{0}, camera_sequence_gaps_{0};
57:   std::uint32_t camera_sequence_{0};
63:   std::uint64_t request_sequence_{0}, status_sequence_{0};
```

[crazyswarm2_ws/src/crazyflie_safety/include/crazyflie_safety/safety_types.hpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_safety/include/crazyflie_safety/safety_types.hpp)

```text
9: enum class Phase {UNKNOWN, IDLE, STARTUP, MISSION_1, MISSION_2, MISSION_3, FINAL_LANDING, COMPLETE};
10: enum class HealthLevel {UNKNOWN, NORMAL, DEGRADED, HOLD_REQUIRED, EMERGENCY_REQUIRED};
11: enum class Directive {NONE, NORMAL, HOLD, EMERGENCY_LAND};
```

[crazyswarm2_ws/src/crazyflie_safety/include/crazyflie_safety/state_input.hpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_safety/include/crazyflie_safety/state_input.hpp)

```text
34:   bool ingest(uint32_t timestamp, const std::vector<float>& data, double now, bool attitude) {
35:     timestamp &= 0xffffffU;
36:     if (stamp) {const auto d=(timestamp-*stamp)&0xffffffU; if (!d || d>=0x800000U) return false;}
37:     stamp=timestamp; valid=data.size()==6;
```

[crazyswarm2_ws/src/crazyflie_safety/src/safety_monitor_core.cpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_safety/src/safety_monitor_core.cpp)

```text
261:   switch (v) {case Phase::IDLE:return "IDLE"; case Phase::STARTUP:return "STARTUP";
262:     case Phase::MISSION_1:return "MISSION_1"; case Phase::MISSION_2:return "MISSION_2";
263:     case Phase::MISSION_3:return "MISSION_3"; case Phase::FINAL_LANDING:return "FINAL_LANDING";
264:     case Phase::COMPLETE:return "COMPLETE"; case Phase::UNKNOWN:return "UNKNOWN";} return "UNKNOWN";
```

[crazyswarm2_ws/src/crazyflie_safety/src/safety_monitor_node.cpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_safety/src/safety_monitor_node.cpp)

```text
69:   raw_timeout_ = declare_parameter<double>("freshness.raw_timeout_s", 0.3);
70:   health_timeout_ = declare_parameter<double>("freshness.health_timeout_s", 2.5);
71:   status_timeout_ = declare_parameter<double>("freshness.status_timeout_s", 2.5);
73:   request_timeout_ = declare_parameter<double>("delivery.request_timeout_s", 0.75);
77:   projection_timeout_s_ = declare_parameter<double>("freshness.projection_timeout_s", 0.15);
78:   context_timeout_s_ = declare_parameter<double>("freshness.context_timeout_s", 1.0);
85:   if (!positive(evaluation_rate) || !positive(projection_timeout_s_) ||
86:     !positive(context_timeout_s_) || !positive(status_heartbeat_s_))
94:   vehicle_sub_ = create_subscription<dynamic_drone_crtp_interfaces::msg::CrtpState>(
99:   motion_sub_ = create_subscription<crazyflie_interfaces::msg::LogDataGeneric>(
101:       motion_.ingest(m->timestamp, m->values, secondsNow(), false);
103:   attitude_sub_ = create_subscription<crazyflie_interfaces::msg::LogDataGeneric>(
105:       if (attitude_.ingest(m->timestamp, m->values, secondsNow(), true) &&
110:   health_sub_ = create_subscription<std_msgs::msg::Bool>(prefix + "/crtp/health",
114:   firmware_status_sub_ = create_subscription<crazyflie_interfaces::msg::Status>(
116:   router_sub_ = create_subscription<crazyflie_autonomy_interfaces::msg::RouterStatus>(
120:           router_.generation != message->generation || router_.backend_session != message->backend_session)) {
128:   camera_sub_ = create_subscription<dynamic_drone_camera_interfaces::msg::CameraFrameMetadata>(
141:         camera_sequence_ = message->frame_sequence;
146:         const std::uint32_t delta = message->frame_sequence - camera_sequence_;
149:         if (delta > 1U) {camera_sequence_gaps_ += delta - 1U;}
152:       camera_sequence_ = message->frame_sequence;
156:   tof_sub_ = create_subscription<crazyflie_interfaces::msg::LogDataGeneric>(
162:   flow_sub_ = create_subscription<crazyflie_interfaces::msg::LogDataGeneric>(
169:   status_pub_ = create_publisher<crazyflie_autonomy_interfaces::msg::SafetyStatus>("~/status", 10);
174:   evaluation_timer_ = create_wall_timer(period, [this]() {evaluate();});
194:   return have_router_ && std::chrono::duration<double>(Steady::now()-router_at_).count()<context_timeout_s_;
208:     std::chrono::duration<double>(now_steady-vehicle_at_).count()<projection_timeout_s_;
283:   request->request_id=node_instance_id_+"-"+std::to_string(++request_sequence_);
285:   request->expected_generation=router_.generation; request->expected_backend_session=router_.backend_session;
318:   message.status_sequence = ++status_sequence_;
329:   message.observed_generation = have_router_ ? router_.generation : 0U;
```

### crazyflie_final_landing

[crazyswarm2_ws/src/crazyflie_final_landing/config/final_landing_integrated_v2.yaml]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_final_landing/config/final_landing_integrated_v2.yaml)

```text
1: crazyflie_final_landing_node:
2:   ros__parameters:
3:     vehicle_id: "cf231"
4:     m3_verify_and_disarm: true
5:     integrated_m3_handoff: true
6:     entry_check_timeout_s: 3.0
7:     require_close_handoff: true
8:     handoff_max_tof_m: 0.12
9:     landing_timeout_s: 4.0
10:     tof_timeout_s: 0.5
11:     touchdown_tof_threshold_m: 0.10
12:     vertical_speed_tolerance_mps: 0.05
13:     # The faster curved-terminal qualification remained in physical pad
14:     # contact (ToF 19--25 mm and near-zero Vz) for over 3 s, but its bounded
15:     # handoff estimate stayed at 0.162 m/s.  In M3 verify mode, accept that
16:     # measured contact regime promptly instead of leaving thrust on until the
17:     # moving rover drags the craft off-pad. Other ToF/Vz/freshness/dwell gates
18:     # remain mandatory; the normal static-landing profile remains at 0.10.
19:     horizontal_speed_tolerance_mps: 0.18
20:     # The last velocity-valid sample precedes the planned FoV loss.  Allow the
21:     # bounded terminal/contact interval plus the measured ~0.13 s owner
22:     # transfer, while still rejecting an unqualified long-blind handoff.
23:     m3_relative_velocity_max_age_s: 0.55
24:     # On a moving pad, keeping thrust after the independent ToF/Vz/relative-
25:     # speed gates have settled lets the rover drag the airframe. Five 20 Hz
26:     # samples prove stability while permitting prompt disarm.
27:     touchdown_dwell_s: 0.25
28:     disarm_timeout_s: 3.0
29:     require_disarm_confirmation: true
30:     sim_allow_touchdown_complete_without_disarm_confirmation: false
```

[crazyswarm2_ws/src/crazyflie_final_landing/include/crazyflie_final_landing/final_landing_fsm_core.hpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_final_landing/include/crazyflie_final_landing/final_landing_fsm_core.hpp)

```text
22:   std::uint64_t touchdown_status_sequence_{0};
```

[crazyswarm2_ws/src/crazyflie_final_landing/include/crazyflie_final_landing/final_landing_node.hpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_final_landing/include/crazyflie_final_landing/final_landing_node.hpp)

```text
25:  double m3_completed_at_{-1}; uint64_t m3_completed_generation_{0}, previous_generation_{0};
35:  uint64_t run_session_{0},revision_{0},status_sequence_{0};
```

[crazyswarm2_ws/src/crazyflie_final_landing/include/crazyflie_final_landing/final_landing_types.hpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_final_landing/include/crazyflie_final_landing/final_landing_types.hpp)

```text
8: enum class State {IDLE, ENTRY_CHECK, LAND_REQUEST, DESCENT_MONITOR, TOUCHDOWN_CHECK,
10: enum class OutputKind {LAND, DISARM};
17:   double entry_check_timeout_s{3.0};
21:   double descent_start_timeout_s{4.0}, landing_timeout_s{10.0}, tof_timeout_s{0.5};
24:   double touchdown_dwell_s{0.5}, disarm_timeout_s{3.0};
31:   std::uint64_t status_sequence{0};
41:   std::uint64_t generation{0}; std::uint32_t land_request_count{0}, disarm_request_count{0};
```

[crazyswarm2_ws/src/crazyflie_final_landing/src/final_landing_fsm_core.cpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_final_landing/src/final_landing_fsm_core.cpp)

```text
9:   const double values[] = {config.entry_check_timeout_s, config.handoff_max_tof_m,
10:     config.land_target_height_m, config.land_duration_s, config.descent_start_timeout_s,
11:     config.landing_timeout_s, config.tof_timeout_s, config.touchdown_tof_threshold_m,
13:     config.touchdown_dwell_s, config.disarm_timeout_s};
23:   std::uint64_t generation, double now)
25:   if (run == state_.run_id && control == state_.control_request_id && !run.empty()) return generation == state_.generation && state_.state != State::IDLE;
26:   if (state_.state != State::IDLE || run.empty() || control.empty() || generation == 0U) return false;
28:   stable_since_ = -1.0; touchdown_status_sequence_ = 0;
29:   state_.run_id = run; state_.control_request_id = control; state_.generation = generation;
56:     case State::IDLE: case State::COMPLETED: case State::FAILED: return;
57:     case State::ENTRY_CHECK:
68:       else if (now - state_since_ >= config_.entry_check_timeout_s) fail("ENTRY_CHECK_TIMEOUT");
70:     case State::LAND_REQUEST: if(now-state_since_>=config_.disarm_timeout_s) fail("LAND_RESPONSE_TIMEOUT"); return;
71:     case State::DESCENT_MONITOR:
78:       } else if (now - landing_started_ >= config_.descent_start_timeout_s) fail("DESCENT_TIMEOUT");
79:       if (now - landing_started_ >= config_.landing_timeout_s) fail("LANDING_TIMEOUT");
81:     case State::TOUCHDOWN_CHECK: {
85:         if (now - landing_started_ >= config_.landing_timeout_s) fail("TOUCHDOWN_TIMEOUT");
102:       else if (stable_since_ < 0.0) {stable_since_ = now; touchdown_status_sequence_ = input_.status_sequence;}
104:       if (state_.touchdown_dwell_s >= config_.touchdown_dwell_s && input_.status_sequence > touchdown_status_sequence_) {
106:       } else if (now - landing_started_ >= config_.landing_timeout_s) fail("TOUCHDOWN_TIMEOUT");
108:     case State::DISARM_REQUEST: if(now-disarm_started_>=config_.disarm_timeout_s) fail("DISARM_RESPONSE_TIMEOUT"); return;
109:     case State::DISARM_VERIFY:
112:       } else if (now - state_since_ >= config_.disarm_timeout_s) {
140:   switch (state) {case State::IDLE:return "IDLE"; case State::ENTRY_CHECK:return "ENTRY_CHECK";
141:     case State::LAND_REQUEST:return "LAND_REQUEST"; case State::DESCENT_MONITOR:return "DESCENT_MONITOR";
142:     case State::TOUCHDOWN_CHECK:return "TOUCHDOWN_CHECK"; case State::DISARM_REQUEST:return "DISARM_REQUEST";
143:     case State::DISARM_VERIFY:return "DISARM_VERIFY"; case State::COMPLETED:return "COMPLETED";
144:     case State::FAILED:return "FAILED";} return "UNKNOWN";
```

[crazyswarm2_ws/src/crazyflie_final_landing/src/final_landing_node.cpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_final_landing/src/final_landing_node.cpp)

```text
11:   c.entry_check_timeout_s = node.declare_parameter<double>("entry_check_timeout_s", 3.0);
16:   c.descent_start_timeout_s = node.declare_parameter<double>("descent_start_timeout_s", 4.0);
17:   c.landing_timeout_s = node.declare_parameter<double>("landing_timeout_s", 10.0);
18:   c.tof_timeout_s = node.declare_parameter<double>("tof_timeout_s", 0.5);
23:   c.disarm_timeout_s = node.declare_parameter<double>("disarm_timeout_s", 3.0);
35:  handoff_sub_=create_subscription<crazyflie_autonomy_interfaces::msg::ChildStatus>(
39:        m3_completed_at_=secondsNow();m3_completed_generation_=m->router_generation;
44:  request_timeout_=declare_parameter("request_timeout_s",1.5);
50:  status_pub_=create_publisher<crazyflie_autonomy_interfaces::msg::ChildStatus>("/top_level/child_status",20);
52:  control_service_=create_service<Control>("~/control",[this](Control::Request::SharedPtr q,Control::Response::SharedPtr r){control(*q,*r);});
53:  router_sub_=create_subscription<Router>("/crazyflie_autonomy_node/router_status",10,[this](Router::ConstSharedPtr m){
54:   if((m->active_owner=="STARTUP"||m->active_owner=="MISSION_1"||m->active_owner=="MISSION_2"||m->active_owner=="MISSION_3")){previous_owner_=m->active_owner;previous_generation_=m->generation;}
58:  rover_sub_=create_subscription<RoverState>(
70:  timer_=create_wall_timer(50ms,[this](){tick();});
75:  router_.generation==core_.snapshot().generation&&router_.node_instance_id==run_instance_&&
86:  if(q.run_id==old.run_id&&q.control_request_id==old.control_request_id&&q.router_generation==old.generation&&old.state!=State::IDLE){r.accepted=true;r.reason="duplicate; current state retained";return;}
89:  router_.active_owner!="FINAL_LANDING"||router_.generation!=q.router_generation||router_.node_instance_id.empty()||
95:      previous_generation_==m3_completed_generation_&&m3_completed_at_>=0&&
109:  if(!old.run_id.empty()&&q.router_generation==old.generation&&router_.node_instance_id==run_instance_){r.reason="new authority epoch required";return;}
111:  r.accepted=core_.start(q.run_id,q.control_request_id,q.router_generation,secondsNow());
133:  o.armed=v.armed;o.flying=v.flying;o.status_received_s=v.status_at;o.status_sequence=v.status_sequence;
134:  o.tof_valid=v.tof_valid;o.tof_fresh=v.tof_valid && t-v.tof_at<config_.tof_timeout_s;o.tof_m=v.tof;o.tof_received_s=v.tof_at;
146:    static_cast<unsigned long>(o.status_sequence),s.touchdown_dwell_s);
159:   q->owner="FINAL_LANDING";q->generation=s.generation;q->command_id=output.command_id;
160:   q->issued_at=now();q->ttl_ms=500;q->target_height_m=output.height_m;q->duration_s=output.duration_s;
162:   auto sent=discrete_->async_send_request(q,[this,revision,run=s.run_id,generation=s.generation,id=output.command_id,kind=output.kind](rclcpp::Client<Discrete>::SharedFuture f){
166:    if(revision!=revision_||!active()||!context()||core_.snapshot().run_id!=run||core_.snapshot().generation!=generation)return;
168:    try{auto r=f.get();if(r->generation!=generation||r->backend_session!=run_session_){core_.externalFailure("RESPONSE_CONTEXT_MISMATCH");return;}
173:   RCLCPP_INFO(get_logger(),"submit %s run=%s generation=%llu",q->action.c_str(),s.run_id.c_str(),static_cast<unsigned long long>(s.generation));
178:  m.stamp=now();m.child_id="FINAL_LANDING";m.run_id=s.run_id;m.router_generation=s.generation;
179:  m.control_request_id=stop_control_id_.empty()?s.control_request_id:stop_control_id_;m.status_sequence=++status_sequence_;m.state=state;m.reason=reason;
```

### dynamic_drone_marker_perception

[crazyswarm2_ws/src/dynamic_drone_marker_perception/config/camera_sim.yaml]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_marker_perception/config/camera_sim.yaml)

```text
1: %YAML:1.0
2: camera_name: cf231_mujoco_fpv
3: image_width: 324
4: image_height: 244
5: distortion_model: plumb_bob
6: camera_matrix:
7:   rows: 3
8:   cols: 3
9:   data: [174.23405682253795, 0.0, 161.5,
10:          0.0, 174.23405682253798, 121.5,
11:          0.0, 0.0, 1.0]
12: distortion_coefficients:
13:   rows: 1
14:   cols: 5
15:   data: [0.0, 0.0, 0.0, 0.0, 0.0]
16: camera_to_body_rotation:
17:   rows: 3
18:   cols: 3
19:   data: [0.0, 0.0, 1.0,
20:          -1.0, 0.0, 0.0,
21:          0.0, -1.0, 0.0]
22: camera_to_body_translation:
23:   rows: 1
24:   cols: 3
25:   data: [0.03, 0.0, 0.0]
26: camera_frame_id: cf231_camera_optical
27: body_frame_id: cf231_body_flu
28: calibration_source: "MuJoCo fpv camera 324x244 fovy=70deg; zero-distortion pinhole"
29: 
```

[crazyswarm2_ws/src/dynamic_drone_marker_perception/config/marker_perception.yaml]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_marker_perception/config/marker_perception.yaml)

```text
1: marker_perception_node:
2:   ros__parameters:
3:     dictionary: DICT_4X4_50
4:     marker_ids: [0, 1, 2, 3]
5:     marker_sizes_m: [0.30, 0.30, 0.30, 0.30]
6:     primary_solver: iterative
7:     corner_refinement: false
8:     max_reprojection_error_px: 3.0
9:     min_normalized_area: 0.0001
10:     min_depth_m: 0.05
11:     max_depth_m: 10.0
12:     join_timeout_s: 0.025
13:     max_pending_frames: 8
14:     max_ego_age_us: 100000
15:     publish_debug_image: false
16:     tracker.position_alpha: 0.65
17:     tracker.velocity_alpha: 0.40
18:     tracker.max_frame_gap_s: 0.25
19:     tracker.max_predict_s: 0.20
20:     tracker.lost_timeout_s: 0.50
21:     tracker.max_pose_jump_m: 1.0
22: 
```

[crazyswarm2_ws/src/dynamic_drone_marker_perception/include/dynamic_drone_marker_perception/frame_association.hpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_marker_perception/include/dynamic_drone_marker_perception/frame_association.hpp)

```text
11:   uint32_t frame_sequence = 0;
16:     return session_id == other.session_id && frame_sequence == other.frame_sequence &&
21: enum class JoinDecision {Wait, ReadyWithEgo, ReadyWithoutEgo, Expire};
25:   double ego_wait_s, double stale_timeout_s)
31:   if (age_s > stale_timeout_s) {return JoinDecision::Expire;}
```

[crazyswarm2_ws/src/dynamic_drone_marker_perception/include/dynamic_drone_marker_perception/frame_order.hpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_marker_perception/include/dynamic_drone_marker_perception/frame_order.hpp)

```text
8: enum class FrameOrder {First, Forward, NewSession, Duplicate, Backward};
13:   FrameOrder observe(uint64_t session, uint32_t sequence, uint64_t tick)
16:       set(session, sequence, tick); return FrameOrder::First;
19:       set(session, sequence, tick); return FrameOrder::NewSession;
21:     if (sequence == sequence_ && tick == tick_) {return FrameOrder::Duplicate;}
22:     if (sequence <= sequence_ || tick <= tick_) {return FrameOrder::Backward;}
23:     set(session, sequence, tick); return FrameOrder::Forward;
28:   void set(uint64_t session, uint32_t sequence, uint64_t tick)
29:   {seen_ = true; session_ = session; sequence_ = sequence; tick_ = tick;}
32:   uint32_t sequence_ = 0;
```

[crazyswarm2_ws/src/dynamic_drone_marker_perception/include/dynamic_drone_marker_perception/marker_tracker.hpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_marker_perception/include/dynamic_drone_marker_perception/marker_tracker.hpp)

```text
12: enum class TrackingState : uint8_t {Uninitialized, Measured, PredictOnly, Lost, NumericalFailure};
29:   double lost_timeout_s = 0.50;
```

[crazyswarm2_ws/src/dynamic_drone_marker_perception/src/marker_perception_node.cpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_marker_perception/src/marker_perception_node.cpp)

```text
131:     tracker_config.lost_timeout_s = declare_parameter<double>("tracker.lost_timeout_s", 0.50);
134:     join_timeout_s_ = declare_parameter<double>("join_timeout_s", 0.025);
137:     if (join_timeout_s_ <= 0 || max_pending_ < 2 || max_ego_age_us_ == 0) {
149:     image_sub_ = create_subscription<Image>(
152:     ego_sub_ = create_subscription<Ego>(
155:     metadata_sub_ = create_subscription<Metadata>(
158:     output_pub_ = create_publisher<Array>(
161:       debug_pub_ = create_publisher<Image>(
164:     diagnostics_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
165:     drain_timer_ = create_wall_timer(std::chrono::milliseconds(5), [this]() {drain();});
166:     diagnostics_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {diagnostics();});
198:         static_cast<bool>(item.ego), age, join_timeout_s_,
199:         std::max(join_timeout_s_ * 4.0, 0.2));
214:       metadata.session_id, metadata.frame_sequence, metadata.capture_end_tick_us} ==
215:            NativeFrameIdentity{ego.session_id, ego.frame_sequence, ego.capture_end_tick_us};
261:       metadata->session_id, metadata->frame_sequence, metadata->capture_end_tick_us);
280:     output.frame_sequence = metadata->frame_sequence;
442:   double join_timeout_s_ = 0.0;
```

[crazyswarm2_ws/src/dynamic_drone_marker_perception/src/marker_tracker.cpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_marker_perception/src/marker_tracker.cpp)

```text
14:     config_.lost_timeout_s < config_.max_predict_s || config_.max_pose_jump_m <= 0)
57:   if (dt > config_.max_frame_gap_s || measurement_dt > config_.lost_timeout_s ||
111:   if (age > config_.lost_timeout_s) {velocity_valid_ = false;}
```

### dynamic_drone_m1_guidance

[crazyswarm2_ws/src/dynamic_drone_m1_guidance/config/m1_guidance_integrated_gate.yaml]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m1_guidance/config/m1_guidance_integrated_gate.yaml)

```text
1: m1_guidance_node:
2:   ros__parameters:
3:     # Integrated arena profile. Marker-route parameters retain the validated
4:     # M1 defaults; completion now requires the in-process common Gate Core.
5:     terminal_gate.enabled: true
6:     terminal_gate.geometry.known_opening_width_m: 1.50
7:     terminal_gate.geometry.gate_depth_m: 0.140
8:     terminal_gate.geometry.minimum_depth_m: 0.55
9:     terminal_gate.geometry.maximum_depth_m: 8.0
10:     terminal_gate.camera.fx_px: 174.23405682253795
11:     terminal_gate.camera.cx_px: 161.5
12:     terminal_gate.camera.offset_body_x_m: 0.030
13:     terminal_gate.vehicle.collision_diameter_m: 0.145
14:     terminal_gate.vehicle.rotor_envelope_diameter_m: 0.1469
15:     terminal_gate.safe_opening.side_clearance_m: 0.150
16:     terminal_gate.safe_opening.boundary_error_px: 3.0
17:     terminal_gate.detection.minimum_confidence: 0.58
18:     terminal_gate.detection.acquisition_frames: 3
19:     terminal_gate.detection.local_search_radius_px: 10
20:     terminal_gate.detection.maximum_prediction_frames: 2
21:     terminal_gate.yaw.gain: 0.85
22:     terminal_gate.yaw.limit_radps: 0.12
23:     terminal_gate.yaw.tolerance_px: 6.0
24:     terminal_gate.lateral.gain: 0.55
25:     terminal_gate.lateral.limit_mps: 0.10
26:     terminal_gate.lateral.tolerance_px: 5.0
27:     terminal_gate.corridor.hold_error_px: 12.0
28:     terminal_gate.corridor.realign_margin_px: 8.0
29:     terminal_gate.alignment_dwell_s: 0.60
30:     terminal_gate.approach.far_width_px: 90.0
31:     terminal_gate.approach.mid_width_px: 130.0
32:     terminal_gate.approach.near_stop_width_px: 155.0
33:     terminal_gate.approach.far_speed_mps: 0.36
34:     terminal_gate.approach.mid_speed_mps: 0.24
35:     terminal_gate.approach.near_speed_mps: 0.14
36:     terminal_gate.height.header_max_v_px: 92.0
37:     terminal_gate.height.gain_m_per_px: 0.0025
38:     terminal_gate.height.offset_limit_m: 0.18
39:     terminal_gate.timing.stale_timeout_s: 0.25
40:     terminal_gate.timing.timeout_s: 120.0
41:     terminal_gate.passage.ready_width_px: 185.0
42:     terminal_gate.passage.commit_dwell_s: 0.60
43:     terminal_gate.passage.expected_fov_exit_width_px: 260.0
44:     terminal_gate.passage.fov_exit_dwell_s: 0.12
45:     terminal_gate.passage.maximum_prediction_s: 6.0
46:     # Extra travel after the complete vehicle envelope clears the far gate face.
47:     terminal_gate.post_gate_clearance_m: 0.40
48:     terminal_gate.passage.distance_uncertainty_m: 0.0
49:     terminal_gate.passage.stop_deceleration_mps2: 0.20
50:     terminal_gate.passage.minimum_commit_safe_margin_px: 18.0
51:     terminal_gate.passage.minimum_safe_margin_px: 12.0
52:     terminal_gate.passage.maximum_lateral_speed_mps: 0.06
53:     terminal_gate.passage.maximum_yaw_rate_radps: 0.06
```

[crazyswarm2_ws/src/dynamic_drone_m1_guidance/include/dynamic_drone_m1_guidance/core.hpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m1_guidance/include/dynamic_drone_m1_guidance/core.hpp)

```text
12: enum class State
28: enum class RecoveryAction {NONE, WAIT, YAW_SWEEP, BACKOFF, REACQUIRE_CONFIRM};
29: enum class TurnMode {SEARCH_NEXT_MARKER, RELATIVE_ANGLE};
103:   std::uint32_t sequence{0};
158:   std::uint64_t generation{0};
```

[crazyswarm2_ws/src/dynamic_drone_m1_guidance/include/dynamic_drone_m1_guidance/node.hpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m1_guidance/include/dynamic_drone_m1_guidance/node.hpp)

```text
69:   std::uint64_t status_sequence_{0};
70:   std::uint64_t motion_sequence_{0};
78:   std::uint32_t ttl_ms_{200};
```

[crazyswarm2_ws/src/dynamic_drone_m1_guidance/include/dynamic_drone_m1_guidance/observation_adapter.hpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m1_guidance/include/dynamic_drone_m1_guidance/observation_adapter.hpp)

```text
45:   std::uint32_t sequence_{0};
```

[crazyswarm2_ws/src/dynamic_drone_m1_guidance/src/core.cpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m1_guidance/src/core.cpp)

```text
168:     case State::WAITING: return "WAITING";
169:     case State::SEARCH_TARGET: return "SEARCH_TARGET";
170:     case State::ALIGN_TARGET: return "ALIGN_TARGET";
171:     case State::APPROACH_TARGET: return "APPROACH_TARGET";
172:     case State::ARRIVAL_CONFIRM: return "ARRIVAL_CONFIRM";
173:     case State::RECOVER_TARGET: return "RECOVER_TARGET";
174:     case State::ADVANCE_TARGET: return "ADVANCE_TARGET";
175:     case State::YAW_SCAN: return "YAW_SCAN";
176:     case State::FINAL_TURN: return "FINAL_TURN";
177:     case State::TERMINAL_GATE: return "TERMINAL_GATE";
178:     case State::COMPLETED: return "COMPLETED";
179:     case State::FAILED: return "FAILED";
264:   if (request.run.empty() || request.request.empty() || request.generation == 0U || !std::isfinite(now)) {
268:     return request.command == context_.command && request.generation == context_.generation;
272:       (request.run == context_.run || request.generation <= context_.generation))) {return false;}
293:   if (request.run != context_.run || request.generation < context_.generation) {return false;}
```

[crazyswarm2_ws/src/dynamic_drone_m1_guidance/src/node.cpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m1_guidance/src/node.cpp)

```text
127:   parameter("turn.scan_timeout_s", config.scan_timeout);
130:   parameter("turn.final_timeout_s", config.final_turn_timeout);
134:   parameter("timing.search_timeout_s", config.search_timeout);
135:   parameter("timing.mission_timeout_s", config.mission_timeout);
141:   parameter("recovery.timeout_s", config.recovery_timeout);
147:   parameter("recovery.backoff_timeout_s", config.backoff_timeout);
202:   parameter("terminal_gate.timing.stale_timeout_s", config.stale_timeout_s);
215:   parameter("terminal_gate.timing.timeout_s", config.timeout_s);
243:   const int ttl = declare_parameter<int>("command_ttl_ms", 200);
244:   if (ttl <= 0 || ttl > 5000) {throw std::invalid_argument("command_ttl_ms must be in [1,5000]");}
245:   ttl_ms_ = static_cast<std::uint32_t>(ttl);
246:   status_ = create_publisher<crazyflie_autonomy_interfaces::msg::ChildStatus>(
248:   diagnostics_ = create_publisher<std_msgs::msg::String>("/mission1/diagnostics", 20);
249:   service_ = create_service<Child>(
254:   router_sub_ = create_subscription<crazyflie_autonomy_interfaces::msg::RouterStatus>(
268:   ego_sub_ = create_subscription<dynamic_drone_camera_interfaces::msg::FrameEgoState>(
273:   image_sub_ = create_subscription<sensor_msgs::msg::Image>(
280:   metadata_sub_ = create_subscription<dynamic_drone_camera_interfaces::msg::CameraFrameMetadata>(
287:   observations_sub_ = create_subscription<Observations>(
294:   timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {tick();});
361:       metadata->frame_sequence != ego->frame_sequence ||
410:       {metadata->session_id, metadata->frame_sequence, metadata->capture_end_tick_us},
423:     {request.command, request.run_id, request.control_request_id, request.router_generation}, steady());
424:   response.reason = response.accepted ? "accepted, not completed" : "invalid run/generation/state";
434:     if (request.command == "START") {status_sequence_ = 0; motion_sequence_ = 0;}
458:   message.router_generation = context.generation;
460:   message.status_sequence = ++status_sequence_;
472:     router_.active_owner == "MISSION_1" && router_.generation == context.generation &&
511:     } else if (current - gate_frame_at_ <= gate_config_.stale_timeout_s) {
539:       request->generation = context.generation;
540:       request->sequence = ++motion_sequence_;
542:       request->ttl_ms = ttl_ms_;
555:           if (!response->accepted || response->generation != core_.context().generation) {
571:          << ",\"generation\":" << context.generation << ",\"router_gate\":" << router_permits
575:          << ",\"frame_sequence\":" << observation.native.sequence
```

[crazyswarm2_ws/src/dynamic_drone_m1_guidance/src/observation_adapter.cpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m1_guidance/src/observation_adapter.cpp)

```text
32:   sequence_ = 0U;
43:   result.track.native = {message.session_id, message.frame_sequence, message.capture_end_tick_us};
51:     (message.frame_sequence <= sequence_ || message.capture_end_tick_us <= tick_))
60:   sequence_ = message.frame_sequence;
```

### dynamic_drone_gate_core

[crazyswarm2_ws/src/dynamic_drone_gate_core/include/dynamic_drone_gate_core/gate_core.hpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_gate_core/include/dynamic_drone_gate_core/gate_core.hpp)

```text
16:   std::uint32_t sequence{0};
82:   double stale_timeout_s{0.25};
95:   double timeout_s{120.0};
```

[crazyswarm2_ws/src/dynamic_drone_gate_core/src/gate_core.cpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_gate_core/src/gate_core.cpp)

```text
25:       height_gain_m_per_px, height_offset_limit_m, stale_timeout_s, ready_width_px,
29:       maximum_lateral_speed_mps, maximum_yaw_rate_radps, timeout_s})
123:   if (last_measurement_age_ > config_.stale_timeout_s) {
305:   if (now - started_at_ > config_.timeout_s) {fail("GATE_TIMEOUT"); return output_;}
306:   if (identity.session == 0U || identity.sequence == 0U || identity.capture_tick_us == 0U) {
309:   if (last_identity_.session == identity.session && identity.sequence <= last_identity_.sequence) {
343:   if (now - started_at_ > config_.timeout_s) {
```

[crazyswarm2_ws/src/dynamic_drone_gate_core/src/gate_detector.cpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_gate_core/src/gate_detector.cpp)

```text
324:   if (!feature.measured || !std::isfinite(age_s) || age_s < 0 || age_s > config_.stale_timeout_s ||
```

### dynamic_drone_m2_perception

[crazyswarm2_ws/src/dynamic_drone_m2_perception/config/m2_perception_final.yaml]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_perception/config/m2_perception_final.yaml)

```text
1: m2_perception_node:
2:   ros__parameters:
3:     processing:
4:       opencv_threads: 1
5:     topics:
6:       image: /cf231/camera/image_raw
7:       metadata: /cf231/camera/frame_meta
8:       ego: /cf231/camera/frame_ego_state
9:       observations: /cf231/perception/m2/ring_observations
10:     frame:
11:       max_ego_age_us: 250000
12:     camera:
13:       fx: 174.23
14:       fy: 174.23
15:       cx: 161.5
16:       cy: 121.5
17:     ring:
18:       expected_count: 3
19:       centerline_diameter_m: 1.19
20:       inner_diameter_m: 1.1
21:     detector:
22:       min_radius_px: 12
23:       max_radius_px: 160
24:       hough_min_distance_px: 18
25:       hough_param1: 90.0
26:       hough_param2: 35.0
27:       contrast_threshold: 18.0
28:       minimum_available_fraction: 0.25
29:       minimum_support_fraction: 0.24
30:       minimum_available_support: 0.44
31:       minimum_upper_support: 0.55
32:     tracker:
33:       confirmation_frames: 3
34:       bearing_gate_rad: 0.16
35:       elevation_gate_rad: 0.18
36:       depth_ratio_gate: 0.9
37:       map_distance_gate_m: 0.55
38:       lost_timeout_s: 0.75
39:       retention_s: 8.0
40:       smoothing: 0.35
41:     block_gap:
42:       enabled: true
43:       known_gap_enabled: true
44:       known_gap_m: 1.5
45:       gap_tolerance_m: 0.3
46:     walls:
47:       enabled: true
```

[crazyswarm2_ws/src/dynamic_drone_m2_perception/include/dynamic_drone_m2_perception/ring_tracker_core.hpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_perception/include/dynamic_drone_m2_perception/ring_tracker_core.hpp)

```text
20:   double lost_timeout_s{0.75};
```

[crazyswarm2_ws/src/dynamic_drone_m2_perception/include/dynamic_drone_m2_perception/types.hpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_perception/include/dynamic_drone_m2_perception/types.hpp)

```text
9: enum class TrackState : std::uint8_t
```

[crazyswarm2_ws/src/dynamic_drone_m2_perception/src/node.cpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_perception/src/node.cpp)

```text
83:     wall_pub_ = create_publisher<dynamic_drone_m2_interfaces::msg::WallObservation>(
85:     block_pub_ = create_publisher<dynamic_drone_m2_interfaces::msg::BlockGapObservation>(
95:     publisher_ = create_publisher<Output>(
98:     image_sub_ = create_subscription<Image>(image_topic_, sensor_qos,
103:     ego_sub_ = create_subscription<Ego>(ego_topic_, sensor_qos,
108:     metadata_sub_ = create_subscription<Metadata>(metadata_topic_,
174:     config.lost_timeout_s = declare_parameter<double>(
175:       "tracker.lost_timeout_s", config.lost_timeout_s);
198:     message.frame_sequence = metadata.frame_sequence;
202:       metadata.frame_sequence == ego.frame_sequence &&
218:       last_sequence_ = 0U;
225:     if (metadata.frame_sequence <= last_sequence_) {return;}
226:     last_sequence_ = metadata.frame_sequence;
285:         msg.frame_sequence = metadata.frame_sequence; msg.capture_end_tick_us = metadata.capture_end_tick_us;
302:           wm.header=image.header;wm.session_id=metadata.session_id;wm.frame_sequence=metadata.frame_sequence;
386:   std::uint32_t last_sequence_{0U};
```

[crazyswarm2_ws/src/dynamic_drone_m2_perception/src/ring_tracker_core.cpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_perception/src/ring_tracker_core.cpp)

```text
19:     depth_ratio_gate <= 0.0 || map_distance_gate_m <= 0.0 || lost_timeout_s <= 0.0 ||
20:     retention_s <= lost_timeout_s ||
147:     if (!track.measured_this_frame && age > config_.lost_timeout_s &&
```

### dynamic_drone_m2_guidance

[crazyswarm2_ws/src/dynamic_drone_m2_guidance/config/m2_guidance_terminal_gate_block_active_view.yaml]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_guidance/config/m2_guidance_terminal_gate_block_active_view.yaml)

```text
1: m2_guidance_node:
2:   ros__parameters:
3:     command_ttl_ms: 200
4:     ring:
5:       expected_count: 3
6:       inner_diameter_m: 1.1
7:     initial_scan:
8:       stabilization_s: 1.0
9:       angle_deg: 45.0
10:       yaw_gain: 1.2
11:       yaw_rate_limit_radps: 0.3
12:       tolerance_deg: 2.0
13:       dwell_s: 0.25
14:       timeout_s: 18.0
15:       facing_dwell_s: 0.2
16:       require_all_rings: false
17:       progressive_discovery: true
18:     observation:
19:       timeout_s: 0.3
20:       reacquire_timeout_s: 8.0
21:       minimum_confidence: 0.55
22:     alignment:
23:       prefer_fixed_heading: true
24:       facing_yaw_rate_limit_radps: 0.12
25:       standoff_m: 1.4
26:       depth_tolerance_m: 0.15
27:       lateral_tolerance_m: 0.09
28:       vertical_tolerance_m: 0.09
29:       speed_tolerance_mps: 0.15
30:       dwell_s: 0.3
31:       forward_gain: 0.4
32:       lateral_gain: 0.4
33:       vertical_gain: 0.5
34:       velocity_damping: 0.8
35:       approach_vx_limit_mps: 0.25
36:       lateral_speed_limit_mps: 0.3
37:       height_delta_limit_m: 0.25
38:     passage:
39:       enabled: true
40:       vehicle_envelope_m: 0.22
41:       clearance_margin_m: 0.12
42:       speed_mps: 0.45
43:       camera_offset_m: 0.03
44:       post_clearance_m: 0.45
45:       maximum_distance_m: 3.0
46:       maximum_prediction_s: 6.0
47:       braking_speed_mps: 0.12
48:       braking_dwell_s: 0.3
49:     height:
50:       minimum_m: 0.25
51:       maximum_m: 2.4
52:     development:
53:       publish_child_completed_on_ring_stage: false
54:       full_m2_completion_enabled: true
55:     block_gap:
56:       adaptive_clearance: true
57:       rear_active_observation: true
58:       observation_yaw_limit_radps: 0.12
59:       observation_yaw_span_rad: 0.26
60:       observation_floor_limit_v: 220.0
61:       enabled: true
62:       passage_enabled: true
63:       standoff_m: 2.5
64:       post_clearance_m: 0.15
65:       prediction_timeout_s: 12.0
```

[crazyswarm2_ws/src/dynamic_drone_m2_guidance/include/dynamic_drone_m2_guidance/block_core.hpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_guidance/include/dynamic_drone_m2_guidance/block_core.hpp)

```text
14:   double dwell_s{0.35}, observation_timeout_s{0.25}, acquisition_timeout_s{35.0};
18:   double prediction_timeout_s{12.0}, maximum_distance_m{4.0};
23:   std::uint64_t session{0};std::uint32_t sequence{0};
30: enum class BlockState {IDLE, ACQUIRE, ALIGN, APPROACH, READY, PASSAGE, BRAKE, COMPLETE, FAILED, PAUSED};
59:   std::uint64_t session_{0}, tick_{0};std::uint32_t sequence_{0};
```

[crazyswarm2_ws/src/dynamic_drone_m2_guidance/include/dynamic_drone_m2_guidance/core.hpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_guidance/include/dynamic_drone_m2_guidance/core.hpp)

```text
11: enum class State
40:   double scan_timeout_s{18.0};
44:   double observation_timeout_s{0.30};
45:   double reacquire_timeout_s{8.0};
80:   std::uint32_t frame_sequence{0};
171:   std::uint32_t alignment_sequence_{0};
```

[crazyswarm2_ws/src/dynamic_drone_m2_guidance/include/dynamic_drone_m2_guidance/terminal_gate_config.hpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_guidance/include/dynamic_drone_m2_guidance/terminal_gate_config.hpp)

```text
49:   parameter("terminal_gate.timing.stale_timeout_s", config.stale_timeout_s);
62:   parameter("terminal_gate.timing.timeout_s", config.timeout_s);
```

[crazyswarm2_ws/src/dynamic_drone_m2_guidance/include/dynamic_drone_m2_guidance/wall_core.hpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_guidance/include/dynamic_drone_m2_guidance/wall_core.hpp)

```text
8:   double scan_angle{0.7853981633974483}, scan_rate{.25}, timeout_s{90};
23:   std::uint64_t session{0};std::uint32_t sequence{0};
28: enum class WallState {IDLE,STABILIZE,SCAN,SELECT,ALIGN,APPROACH,READY,PASSAGE,BRAKE,COMPLETE,FAILED,PAUSED};
49:   double x_{0},y_{0},pvx_{0},pvy_{0};std::uint64_t tick_{0},session_{0};std::uint32_t sequence_{0};
```

[crazyswarm2_ws/src/dynamic_drone_m2_guidance/src/block_core.cpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_guidance/src/block_core.cpp)

```text
9:     observation_timeout_s,acquisition_timeout_s,vehicle_radius_m,boundary_error_m,tracking_margin_m,
10:     camera_offset_m,post_clearance_m,rear_error_m,prediction_timeout_s,maximum_distance_m,
69:         if (now-passage_since_>c_.prediction_timeout_s || std::abs(yaw_error)>.12 ||
90:           if (o.valid&&o.measured&&now-o.received_s<=c_.observation_timeout_s&&o.session==session_&&
101:         if (now-passage_since_>c_.prediction_timeout_s+4) {fail("BLOCK_BRAKE_TIMEOUT");}
104:           now-o.received_s<=c_.observation_timeout_s&&std::isfinite(o.front)&&
107:         if (now-started_>c_.acquisition_timeout_s) {fail("BLOCK_ACQUISITION_TIMEOUT");}
110:           const bool current=o.measured&&o.session!=0&&now-o.received_s<=c_.observation_timeout_s;
126:           if (now-started_>1 && o.measured && now-o.received_s<=c_.observation_timeout_s &&
140:           const bool new_frame=o.session!=session_||o.sequence>sequence_;
142:           if (new_frame) {session_=o.session;sequence_=o.sequence;}
188:               (c_.prediction_timeout_s-1.)*c_.passage_speed);
211:             if (!aligned || (last_measurement_>=0 && now-last_measurement_>c_.observation_timeout_s)) {dwell_=-1;}
220:                   if (target_>c_.maximum_distance_m || target_/c_.passage_speed+1>c_.prediction_timeout_s) {
```

[crazyswarm2_ws/src/dynamic_drone_m2_guidance/src/core.cpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_guidance/src/core.cpp)

```text
20:     scan_timeout_s <= 0.0 || facing_dwell_s < 0.0 || observation_timeout_s <= 0.0 ||
21:     reacquire_timeout_s <= 0.0 || !std::isfinite(facing_yaw_rate_limit) || facing_yaw_rate_limit <= 0 || facing_yaw_rate_limit > .30 ||
49:   alignment_sequence_ = 0;
125:       ring.age_s > config_.observation_timeout_s || ring.confidence < config_.minimum_confidence ||
172:     case State::STABILIZE:
178:     case State::SCAN_POSITIVE: {
185:       if (now_s - state_since_ > config_.scan_timeout_s) {fail("INITIAL_SCAN_POSITIVE_TIMEOUT");}
188:     case State::SCAN_NEGATIVE: {
201:       if (now_s - state_since_ > config_.scan_timeout_s) {fail("INITIAL_SCAN_NEGATIVE_TIMEOUT");}
204:     case State::RETURN_CENTER: {
212:       if (now_s - state_since_ > config_.scan_timeout_s) {fail("INITIAL_SCAN_RETURN_TIMEOUT");}
215:     case State::SELECT_TARGET: {
233:     case State::FACE_TARGET: {
238:         target->age_s <= config_.observation_timeout_s &&
250:       if (now_s - state_since_ > config_.reacquire_timeout_s) {
255:     case State::ALIGN_TARGET: {
257:       if (target == nullptr || !target->measured || target->age_s > config_.observation_timeout_s ||
262:         if (now_s - state_since_ > config_.reacquire_timeout_s) {
291:         target->frame_sequence > alignment_sequence_);
293:         now_s - alignment_measurement_s_ > config_.observation_timeout_s) {
298:         alignment_sequence_ = target->frame_sequence;
323:     case State::PASSAGE: {
340:     case State::BRAKE:
351:     case State::REACQUIRE: {
358:       } else if (now_s - state_since_ > config_.reacquire_timeout_s) {
380:     case State::WAITING: return "WAITING";
381:     case State::STABILIZE: return "STABILIZE";
382:     case State::SCAN_POSITIVE: return "SCAN_POSITIVE";
383:     case State::SCAN_NEGATIVE: return "SCAN_NEGATIVE";
384:     case State::RETURN_CENTER: return "RETURN_CENTER";
385:     case State::SELECT_TARGET: return "SELECT_TARGET";
386:     case State::FACE_TARGET: return "FACE_TARGET";
387:     case State::ALIGN_TARGET: return "ALIGN_TARGET";
388:     case State::PASSAGE: return "PASSAGE";
389:     case State::BRAKE: return "BRAKE";
390:     case State::REACQUIRE: return "REACQUIRE";
391:     case State::RING_STAGE_COMPLETE: return "RING_STAGE_COMPLETE";
392:     case State::FAILED: return "FAILED";
393:     case State::PAUSED: return "PAUSED";
```

[crazyswarm2_ws/src/dynamic_drone_m2_guidance/src/node.cpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_guidance/src/node.cpp)

```text
66:     const int ttl = declare_parameter<int>("command_ttl_ms", 200);
67:     if (ttl <= 0 || ttl > 5000) {throw std::invalid_argument("command_ttl_ms must be in [1,5000]");}
68:     ttl_ms_ = static_cast<std::uint32_t>(ttl);
85:     bc.prediction_timeout_s = declare_parameter<double>("block_gap.prediction_timeout_s", bc.prediction_timeout_s);
86:     bc.acquisition_timeout_s = declare_parameter<double>("block_gap.acquisition_timeout_s", bc.acquisition_timeout_s);
100:     wc.timeout_s=declare_parameter<double>("walls.timeout_s",90.0);
106:     wall_sub_=create_subscription<dynamic_drone_m2_interfaces::msg::WallObservation>(
109:         if(m->session_id==wall_observation_.session&&m->frame_sequence<=wall_observation_.sequence) {return;}
110:         WallObservation o;o.session=m->session_id;o.sequence=m->frame_sequence;o.received_s=steadySeconds();
123:     block_sub_ = create_subscription<dynamic_drone_m2_interfaces::msg::BlockGapObservation>(
126:         if (m->session_id == block_observation_.session && m->frame_sequence <= block_observation_.sequence) {return;}
127:         block_observation_ = {m->session_id,m->frame_sequence,m->valid,m->measured_this_frame,
146:     gate_image_sub_ = create_subscription<sensor_msgs::msg::Image>(
152:     gate_meta_sub_ = create_subscription<dynamic_drone_camera_interfaces::msg::CameraFrameMetadata>(
158:     status_pub_ = create_publisher<crazyflie_autonomy_interfaces::msg::ChildStatus>(
160:     diagnostics_pub_ = create_publisher<std_msgs::msg::String>("/mission2/diagnostics", 20);
161:     control_service_ = create_service<Child>(
165:     router_sub_ = create_subscription<crazyflie_autonomy_interfaces::msg::RouterStatus>(
179:     ego_sub_ = create_subscription<Ego>(
187:     observation_sub_ = create_subscription<Observations>(
191:     timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {tick();});
220:     config.scan_timeout_s = declare_parameter<double>(
221:       "initial_scan.timeout_s", config.scan_timeout_s);
227:     config.observation_timeout_s = declare_parameter<double>(
228:       "observation.timeout_s", config.observation_timeout_s);
229:     config.reacquire_timeout_s = declare_parameter<double>(
230:       "observation.reacquire_timeout_s", config.reacquire_timeout_s);
316:       observation_sequence_ = 0U;
319:     if (message.frame_sequence <= observation_sequence_) {return;}
320:     observation_sequence_ = message.frame_sequence;
325:       ring.frame_sequence = message.frame_sequence;
349:       request.router_generation == generation_;
354:       generation_ = request.router_generation;
362:       status_sequence_ = 0U;
363:       motion_sequence_ = 0U;
371:     if (!same_run) {response.reason = "invalid run/generation"; return;}
417:     message.router_generation = generation_;
419:     message.status_sequence = ++status_sequence_;
432:       router_.active_owner == "MISSION_2" && router_.generation == generation_ &&
446:     if (current - observations_at_ > config_.observation_timeout_s) {
495:            << ",\"observation_sequence\":" << observation_sequence_
533:       << ",\"observation_sequence\":" << block_observation_.sequence
543:       gate_frames_.clear();gate_session_=0;gate_sequence_=0;gate_last_capture_tick_us_=0;gate_last_snapshot_tick_ms_=0;
583:     gate_frames_.clear();gate_session_=0;gate_sequence_=0;
599:       metadata->frame_sequence != ego->frame_sequence ||
619:       gate_preview_->reset();preview_consensus_=0;preview_feature_.reset();gate_sequence_=0;
621:     if (metadata->frame_sequence <= gate_sequence_) {continue;}
626:     gate_session_=metadata->session_id;gate_sequence_=metadata->frame_sequence;
671:       {metadata->session_id, metadata->frame_sequence, metadata->capture_end_tick_us},
681:     if(!gate_paused_ && gateCommitted() && current-gate_frame_at_>gate_config_.stale_timeout_s) {
685:     if(!gate_paused_ && !o.completed && !o.failed && current-gate_frame_at_>gate_config_.stale_timeout_s) {
711:       <<",\"observation_session\":"<<gate_session_<<",\"observation_sequence\":"<<gate_sequence_<<"}";
721:     request->generation = generation_;
722:     request->sequence = ++motion_sequence_;
724:     request->ttl_ms = ttl_ms_;
738:           if (!response->accepted || response->generation != generation_) {
762:   std::uint32_t gate_sequence_{0};
786:   std::uint64_t generation_{0U};
789:   std::uint32_t observation_sequence_{0U};
790:   std::uint64_t status_sequence_{0U};
791:   std::uint64_t motion_sequence_{0U};
793:   std::uint32_t ttl_ms_{200U};
```

[crazyswarm2_ws/src/dynamic_drone_m2_guidance/src/wall_core.cpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_guidance/src/wall_core.cpp)

```text
12:   for(double a:{scan_angle,scan_rate,timeout_s,lateral_speed,forward_speed,passage_speed,radius,boundary_error,tracking_margin,prediction_s,post_clearance,rear_error,observation_descent_limit_m,observation_descent_rate_mps,observation_near_depth_m,floor_limit_v,camera_fy,camera_cy}) {
31:   session_=0;sequence_=0;target_=progress_=margin_=0;last_direct_=-1e9;reason_.clear();
75:       (session_==0||o.session==session_)&&o.sequence>sequence_) {
76:       session_=o.session;sequence_=o.sequence;
114:     if(now-started_>c_.timeout_s && state_!=WallState::COMPLETE) {fail("WALL_STAGE_TIMEOUT");}
```

### dynamic_drone_m3_rover_tracker

[crazyswarm2_ws/src/dynamic_drone_m3_rover_tracker/config/m3_rover_tracker.yaml]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m3_rover_tracker/config/m3_rover_tracker.yaml)

```text
1: m3_rover_tracker_node:
2:   ros__parameters:
3:     target_marker_id: 0
4:     geometry_version: m3-rover-g1
5:     input_topic: /cf231/perception/aruco/observations
6:     ego_topic: /cf231/camera/frame_ego_state
7:     image_topic: /cf231/camera/image_raw
8:     output_topic: /cf231/perception/m3/rover_state
9:     max_ego_state_age_us: 100000
10:     max_ego_cache: 32
11:     max_image_cache: 12
12: 
13:     # M3-only pose refinement. The common M1/M3 detector remains unchanged.
14:     pnp_refinement_enabled: true
15:     pnp_iterative_enabled: true
16:     pnp_ippe_enabled: true
17:     pnp_ippe_square_enabled: true
18:     temporal_candidate_selection_enabled: true
19:     corner_subpixel_enabled: true
20:     subpixel_window_px: 3
21:     subpixel_iterations: 20
22:     subpixel_epsilon: 0.01
23:     # Subpixel fitting is unstable when a 0.30 m code is only ~10 pixels wide.
24:     min_subpixel_marker_edge_px: 14.0
25:     pnp_reprojection_scale_px: 0.5
26:     pnp_temporal_translation_scale_m: 0.10
27:     pnp_temporal_rotation_scale_rad: 0.35
28:     pnp_max_reprojection_error_px: 3.0
29:     pnp_min_depth_m: 0.05
30:     pnp_max_depth_m: 10.0
31:     pnp_max_temporal_gap_s: 0.25
32: 
33:     # G1 XML ground geometry: Rover origin is on z=0, marker centre z=0.60,
34:     # landing target centre z=0.285. EKF height is used; ToF is not used
35:     # because it may return the rover pad rather than the arena floor.
36:     height_constraint_enabled: true
37:     height_gate_enabled: true
38:     height_correction_enabled: true
39:     marker_ground_height_m: 0.60
40:     landing_pad_ground_height_m: 0.285
41:     height_sigma_m: 0.08
42:     pnp_vertical_sigma_m: 0.20
43:     max_height_residual_m: 0.45
44:     max_height_correction_m: 0.75
45:     height_cost_scale_m: 0.20
46:     # A near-horizontal sightline cannot reliably turn vertical height into
47:     # range. Fall back to visual PnP when the geometry is ill-conditioned.
48:     min_height_ray_vertical_cosine: 0.10
49: 
50:     # First-order half-pixel range uncertainty: sigma ~= 0.5 * range / edge_px.
51:     pixel_position_sigma_scale: 0.50
52: 
53:     rover_speed_nominal_mps: 0.20
54:     # A/B validation showed slightly worse velocity RMSE when enabled. Keep the
55:     # measured 0.20 m/s prior available, but OFF in the selected configuration.
56:     speed_prior_enabled: false
57:     speed_prior_weight: 0.35
58:     position_gain: 0.65
59:     velocity_gain: 0.12
60:     innovation_gate_m: 0.03
61:     uncertainty_gate_sigma: 2.5
62:     reference_position_sigma_m: 0.05
63:     minimum_position_gain: 0.12
64:     max_position_uncertainty_m: 0.30
65:     velocity_gate_mps: 0.65
```

[crazyswarm2_ws/src/dynamic_drone_m3_rover_tracker/include/dynamic_drone_m3_rover_tracker/pose_refinement.hpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m3_rover_tracker/include/dynamic_drone_m3_rover_tracker/pose_refinement.hpp)

```text
17: enum class PoseSource : uint8_t {Common = 0, Iterative = 1, Ippe = 2, IppeSquare = 3};
```

[crazyswarm2_ws/src/dynamic_drone_m3_rover_tracker/include/dynamic_drone_m3_rover_tracker/rover_tracker.hpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m3_rover_tracker/include/dynamic_drone_m3_rover_tracker/rover_tracker.hpp)

```text
11: enum class TrackState : uint8_t {Uninitialized, Reacquiring, Measured, PredictOnly, Lost};
12: enum class MotionState : uint8_t {Unknown, Stopped, Accelerating, Cruising, Decelerating, Reversing};
13: enum class RejectReason : uint8_t
38:   double prediction_timeout_s = 0.30;
39:   double tracking_timeout_s = 0.60;
```

[crazyswarm2_ws/src/dynamic_drone_m3_rover_tracker/src/m3_rover_tracker_node.cpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m3_rover_tracker/src/m3_rover_tracker_node.cpp)

```text
215:     config.prediction_timeout_s = declare_parameter<double>("prediction_timeout_s", 0.30);
216:     config.tracking_timeout_s = declare_parameter<double>("tracking_timeout_s", 0.60);
234:     image_sub_ = create_subscription<Image>(
239:     ego_sub_ = create_subscription<Ego>(ego_topic_, sensor_qos, [this](Ego::ConstSharedPtr msg) {
240:       const Identity id{msg->session_id, msg->frame_sequence, msg->capture_end_tick_us};
244:     observation_sub_ = create_subscription<Observations>(
247:     state_pub_ = create_publisher<RoverState>(
249:     diagnostics_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
250:     diagnostics_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {publishDiagnostics();});
265:     const Identity identity{array.session_id, array.frame_sequence, array.capture_end_tick_us};
349:     output.frame_sequence = array.frame_sequence;
```

[crazyswarm2_ws/src/dynamic_drone_m3_rover_tracker/src/rover_tracker.cpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m3_rover_tracker/src/rover_tracker.cpp)

```text
32:     config_.max_frame_gap_s <= 0.0 || config_.prediction_timeout_s < 0.0 ||
33:     config_.tracking_timeout_s < config_.prediction_timeout_s ||
140:   if (usable && age > config_.tracking_timeout_s) {
145:     const double bounded_age = direction_sign_ == 0 ? config_.tracking_timeout_s : age;
186:   // made a normal vertical MID descent look like a sequence of pose jumps.
202:     if (age <= config_.prediction_timeout_s && measurement.ego.valid) {
210:       if (age > config_.tracking_timeout_s) {velocity_valid_ = false; motion_state_ = MotionState::Unknown;}
249:     } else if (age <= config_.prediction_timeout_s && velocity_valid_ && measurement.ego.valid) {
273:     measurement_dt <= config_.tracking_timeout_s)
```

### dynamic_drone_m3_guidance

[crazyswarm2_ws/src/dynamic_drone_m3_guidance/config/m3_guidance_integrated_v2.yaml]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m3_guidance/config/m3_guidance_integrated_v2.yaml)

```text
1: m3_guidance_node:
2:   ros__parameters:
3:     shadow_mode: false
4:     shadow_autostart: false
5:     actuation_enabled: true
6:     terminal_prediction_enabled: true
7:     terminal_descent_enabled: true
8:     touchdown_enabled: true
9:     touchdown_candidate_dwell_s: 0.04
10:     touchdown_candidate_clearance_m: 0.01
11:     disarm_enabled: true
12:     handoff_to_final_landing: false
13:     transfer_coast_timeout_s: 0.25
14:     max_horizontal_speed_mps: 0.8
15:     far_max_speed_mps: 0.8
16:     mid_max_speed_mps: 0.4
17:     near_max_speed_mps: 0.3
18:     preterminal_max_speed_mps: 0.2
19:     terminal_max_speed_mps: 0.5
20:     terminal_closing_max_mps: 0.15
21:     terminal_curve_enabled: true
22:     terminal_curve_target_x_m: -0.03
23:     terminal_curve_position_gain: 5.0
24:     terminal_curve_brake_clearance_m: 0.085
25:     max_acceleration_mps2: 0.25
26:     terminal_acceleration_mps2: 0.5
27:     closing_stopping_margin_m: 0.02
28:     approach_height_m: 1.0
29:     marker_ground_height_m: 0.6
30:     camera_translation_body_x_m: 0.03
31:     camera_translation_body_y_m: 0.0
32:     camera_translation_body_z_m: 0.0
33:     mid_height_alignment_enabled: true
34:     min_safe_camera_height_m: 0.5
35:     max_safe_camera_height_m: 1.2
36:     height_alignment_tolerance_m: 0.07
37:     height_alignment_hold_s: 0.5
38:     baseline_near_standoff_x_m: 0.85
39:     near_standoff_x_m: 0.85
40:     visual_transfer_enabled: true
41:     visual_transfer_entry_x_m: 0.12
42:     visual_transfer_rate_mps: 0.12
43:     visual_transfer_vertical_rate_mps: 0.08
44:     visual_transfer_height_m: 0.45
45:     visual_transfer_max_speed_mps: 0.4
46:     visual_transfer_min_border_px: 5.0
47:     visual_transfer_tolerance_m: 0.06
48:     visual_transfer_deep_entry_enabled: false
49:     visual_transfer_deep_entry_tolerance_m: 0.02
50:     transfer_closing_max_mps: 0.2
51:     transfer_final_gain: 0.45
52:     terminal_position_gain: 0.22
53:     safe_region_enabled: true
54:     pad_length_m: 0.5
55:     pad_width_m: 0.4
56:     contact_footprint_radius_m: 0.07
57:     contact_vertical_offset_m: 0.02
58:     safe_region_structural_margin_m: 0.02
59:     safe_region_hysteresis_m: 0.01
60:     rover_speed_nominal_mps: 0.2
61:     rover_feedforward_min_speed_mps: 0.08
62:     use_motion_feedforward: true
63:     allow_motion_direction_reversal: false
64:     straight_course_motion_axis_enabled: true
65:     straight_course_motion_axis_x: 1.0
```

[crazyswarm2_ws/src/dynamic_drone_m3_guidance/include/dynamic_drone_m3_guidance/core.hpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m3_guidance/include/dynamic_drone_m3_guidance/core.hpp)

```text
17: enum class Phase {
36: enum class ObservationUse {
42: enum class TofSurface {
48: enum class FovState {
69:   double initial_scan_timeout_s = 30.0;
75:   double observation_timeout_s = 0.25;
76:   double reacquire_timeout_s = 1.5;
150:   double terminal_timeout_s = 0.3;
166:   double mid_coast_timeout_s = 0.25;
167:   double near_coast_timeout_s = 0.18;
168:   double transfer_coast_timeout_s = 0.12;
176:   std::uint64_t frame_session = 0, frame_sequence = 0;
266:   std::uint64_t axis_session = 0, axis_sequence = 0;
```

[crazyswarm2_ws/src/dynamic_drone_m3_guidance/src/core.cpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m3_guidance/src/core.cpp)

```text
5:   case Phase::IDLE:
7:   case Phase::PRECHECK:
9:   case Phase::SEARCH:
11:   case Phase::FAR_APPROACH:
13:   case Phase::MID_HEIGHT_ALIGNMENT:
15:   case Phase::NEAR_FOLLOW:
17:   case Phase::PRE_TERMINAL:
19:   case Phase::TERMINAL_PREDICTION:
21:   case Phase::TERMINAL_DESCENT:
23:   case Phase::TOUCHDOWN_CONFIRM:
25:   case Phase::DISARM:
27:   case Phase::COMPLETED:
29:   case Phase::REACQUIRE:
31:   case Phase::SAFE_TERMINATE:
33:   case Phase::FAILED:
35:   case Phase::VISUAL_TRANSFER:
63:          (1.0 <= this->initial_scan_timeout_s &&
64:           this->initial_scan_timeout_s <= 60.0)))) {
116:   if (((this->terminal_timeout_s <= 0.0) || (this->terminal_timeout_s > 0.5))) {
165:   coast = Vec{this->mid_coast_timeout_s, this->near_coast_timeout_s,
166:               this->transfer_coast_timeout_s};
197:   axis_session = axis_sequence = 0;
231:   axis_session = axis_sequence = 0;
269:           (o.age_s <= this->c.observation_timeout_s));
275:           (pose_age <= this->c.observation_timeout_s));
321:     return this->c.mid_coast_timeout_s;
324:     return this->c.near_coast_timeout_s;
328:     return this->c.transfer_coast_timeout_s;
662:     if (((o.now_s - this->last_detection) > this->c.reacquire_timeout_s)) {
693:         if (((o.now_s - this->scan_started) > this->c.initial_scan_timeout_s)) {
730:             this->c.observation_timeout_s))) {
901:     horizon = this->c.terminal_timeout_s;
1076:          (pose_age <= this->c.transfer_coast_timeout_s))) {
1091:   horizontal_budget = ((relative_authority * this->c.terminal_timeout_s) +
1094:       (this->c.max_terminal_descent_rate_mps * this->c.terminal_timeout_s);
1184:         (this->c.terminal_timeout_s + this->c.terminal_contact_completion_s);
1197:          (age > this->c.terminal_timeout_s) && (age <= completion_limit) &&
1208:         age > c.terminal_timeout_s && age <= completion_limit &&
1213:     uncertainty_age = (contact_completion ? this->c.terminal_timeout_s : age);
1218:     valid = (((age <= this->c.terminal_timeout_s) || contact_completion || planned_descent) &&
1441:     axis_sequence = 0;
1443:   if (o.frame_sequence <= axis_sequence)
1445:   axis_sequence = o.frame_sequence;
```

[crazyswarm2_ws/src/dynamic_drone_m3_guidance/src/node.cpp]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m3_guidance/src/node.cpp)

```text
70:     status_pub = create_publisher<Status>(status_topic, 10);
71:     child_pub = create_publisher<ChildStatus>("/top_level/child_status", 20);
72:     rover_sub = create_subscription<RoverState>(
77:     crtp_sub = create_subscription<CrtpState>("/cf231/crtp/state", 10,
82:     firmware_sub = create_subscription<FirmwareStatus>(
87:     router_sub = create_subscription<RouterStatus>(
93:     control_service = create_service<ChildControl>(
103:         create_wall_timer(std::chrono::milliseconds(50), [this] { tick(); });
132:   uint64_t generation = 0, sequence = 0, status_sequence = 0,
154:            router->generation == expected && router->backend_available &&
168:         q.router_generation == generation) {
174:       if (active || !router_context(q.router_generation)) {
185:       generation = q.router_generation;
186:       sequence = 0;
339:     o.frame_sequence = m.frame_sequence;
384:         !router_context(generation) ||
389:     q->generation = generation;
390:     q->sequence = ++sequence;
392:     q->ttl_ms = 200;
403:             if (r->accepted && r->generation == generation)
451:     q->generation = generation;
452:     q->command_id = sequence + 1;
455:     q->ttl_ms = 500;
476:       // Keep the same owner/generation while waiting for backend confirmation.
478:           router->active_owner == "MISSION_3" && router->generation == generation &&
504:     if (active && !router_context(generation))
568:     msg.router_generation = generation;
570:     msg.status_sequence = ++status_sequence;
```

### dynamic_drone_camera_gateway

[crazyswarm2_ws/src/dynamic_drone_camera_gateway/config/camera_gateway.yaml]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_camera_gateway/config/camera_gateway.yaml)

```text
1: camera_gateway_node:
2:   ros__parameters:
3:     host: 127.0.0.1
4:     port: 5000
5:     vehicle_id: cf231
6:     frame_id: cf231_camera_optical
7:     socket_timeout_s: 2.0
8:     connect_retry_s: 1.0
9:     publish_queue_depth: 2
10:     diagnostics_period_s: 1.0
11:     test_fault_injection_enabled: false
```

[crazyswarm2_ws/src/dynamic_drone_camera_gateway/dynamic_drone_camera_gateway/camera_gateway_node.py]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_camera_gateway/dynamic_drone_camera_gateway/camera_gateway_node.py)

```text
29:             'socket_timeout_s', 2.0).value)
53:         self.image_pub = self.create_publisher(
55:         self.meta_pub = self.create_publisher(
57:         self.ego_pub = self.create_publisher(
59:         self.diag_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
60:         self.fault_service = self.create_service(
76:         self.last_sequence = 0
87:         self.publish_timer = self.create_timer(0.005, self._publish_latest)
88:         self.diagnostic_timer = self.create_timer(diagnostic_period, self._publish_diagnostics)
133:                         self.last_sequence = row['frame_sequence']
209:         meta.frame_sequence = row['frame_sequence']
225:         ego.frame_sequence = row['frame_sequence']
232:             ego.receiver_sequence = association['receiver_sequence']
236:                 ego.state_sequence = native['state_sequence']
239:                 ego.reset_generation = native['reset_generation']
242:                 ego.imu_sequence = native['imu_sequence']
243:                 ego.tof_sequence = native['tof_sequence']
283:                 'last_frame_sequence': self.last_sequence,
```

[crazyswarm2_ws/src/dynamic_drone_camera_gateway/dynamic_drone_camera_gateway/native_protocol.py]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_camera_gateway/dynamic_drone_camera_gateway/native_protocol.py)

```text
18:     'magic', 'version', 'kind', 'timestamp_source', 'event_type', 'encoding',
19:     'flags', 'reserved', 'session_id', 'frame_sequence', 'raw_tick_us',
110:         session_id=session, frame_sequence=frame,
114:         state_receive_age_at_frame_us=age, receiver_sequence=rx_seq,
125:     boot, sequence, tick, imu, tof = values[3:8]
126:     generation, imu_seq, tof_seq, flags, imu_age, tof_age, estimator = values[8:15]
128:     if not boot or not sequence or estimator != 2 or flags & ~63 or imu > tick or tof > tick:
136:         stm32_boot_id=boot, state_sequence=sequence, snapshot_tick_ms=tick,
137:         clock_domain_id=3, reset_generation=generation,
139:         imu_sequence=imu_seq, tof_sequence=tof_seq,
161:         key = (row['session_id'], row['frame_sequence'])
278:             if begin['frame_sequence'] != self.previous['frame_sequence'] + 1:
279:                 raise ProtocolError('sequence')
283:                 raise ProtocolError('timestamp')
335:                 gap = end['frame_sequence'] - self.previous['frame_sequence'] - 1
```

### dynamic_drone_crtp_adapter

[crazyswarm2_ws/src/dynamic_drone_crtp_adapter/config/crtp_adapter.yaml]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_crtp_adapter/config/crtp_adapter.yaml)

```text
1: /cf231/crtp_interface:
2:   ros__parameters:
3:     use_sim_time: false
4:     vehicle: cf231
5:     telemetry_timeout_s: 1.0
6:     state_publish_rate_hz: 20.0
7:     health_publish_rate_hz: 1.0
8:     motion_topic: /cf231/crtp_motion
9:     attitude_topic: /cf231/crtp_attitude
10:     accel_topic: /cf231/crtp_accel
11:     state_topic: /cf231/crtp/state
12:     health_topic: /cf231/crtp/health
```

[crazyswarm2_ws/src/dynamic_drone_crtp_adapter/dynamic_drone_crtp_adapter/node.py]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_crtp_adapter/dynamic_drone_crtp_adapter/node.py)

```text
20:         timeout_s = float(self.declare_parameter('telemetry_timeout_s', 1.0).value)
37:         self._assembler = StateAssembler(timeout_s)
60:         self.create_subscription(LogDataGeneric, self._motion_topic,
62:         self.create_subscription(LogDataGeneric, self._attitude_topic,
64:         self.create_subscription(LogDataGeneric, self._accel_topic,
66:         self._state_publisher = self.create_publisher(CrtpState, state_topic, state_qos)
67:         self._health_publisher = self.create_publisher(Bool, health_topic, health_qos)
69:         self.create_timer(1.0 / state_rate_hz, self._publish_state)
70:         self.create_timer(1.0 / health_rate_hz, self._publish_health)
74:             f'{self._attitude_topic}, {self._accel_topic}], timeout={timeout_s:.3f}s')
```

[crazyswarm2_ws/src/dynamic_drone_crtp_adapter/dynamic_drone_crtp_adapter/state_assembler.py]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_crtp_adapter/dynamic_drone_crtp_adapter/state_assembler.py)

```text
31:     """Stores the latest valid shape of each block and evaluates freshness."""
33:     def __init__(self, timeout_s: float):
34:         if not math.isfinite(timeout_s) or timeout_s <= 0.0:
35:             raise ValueError('timeout_s must be finite and positive')
36:         self.timeout_s = timeout_s
80:         return 0.0 <= age <= self.timeout_s
```

### dynamic_drone_crtp_bringup

[crazyswarm2_ws/src/dynamic_drone_crtp_bringup/config/crazyflies_sitl_a4_frozen.yaml]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_crtp_bringup/config/crazyflies_sitl_a4_frozen.yaml)

```text
1: fileversion: 3
2: 
3: robots:
4:   cf231:
5:     enabled: true
6:     uri: udp://127.0.0.1:20050
7:     initial_position: [0.0, 0.0, 0.0]
8:     type: cf21_sitl
9: 
10: robot_types:
11:   cf21_sitl:
12:     motion_capture:
13:       tracking: none
14:       marker: default_single_marker
15:       dynamics: default
16:     big_quad: false
17:     battery:
18:       voltage_warning: 3.8
19:       voltage_critical: 3.7
20: 
21: all:
22:   firmware_logging:
23:     enabled: true
24:     default_topics:
25:       status:
26:         frequency: 4
27:     custom_topics:
28:       crtp_motion:
29:         frequency: 20
30:         vars: [kalman.statePX, kalman.statePY, kalman.statePZ, gyro.x, gyro.y, gyro.z]
31:       crtp_attitude:
32:         frequency: 20
33:         vars: [stateEstimate.qx, stateEstimate.qy, stateEstimate.qz, stateEstimate.qw,
34:                stateEstimate.z, range.zrange]
35:       crtp_accel:
36:         frequency: 20
37:         vars: [acc.x, acc.y, acc.z]
38:       tof_surface_fast:
39:         frequency: 50
40:         vars: [tofSurface.raw, tofSurface.corrected, tofSurface.innovation,
41:                tofSurface.corrInnov, tofSurface.accepted, tofSurface.surface]
42:       tof_surface_stats:
43:         frequency: 10
44:         vars: [tofSurface.inferredH, tofSurface.rejects, tofSurface.switches]
45:       vertical_control:
46:         frequency: 50
47:         vars: [posCtl.targetZ, posCtl.targetVZ, stabilizer.thrust]
48:       flow_diagnostics:
49:         frequency: 20
50:         vars: [kalman_pred.predNX, kalman_pred.predNY, kalman_pred.measNX,
51:                kalman_pred.measNY]
52:   firmware_params:
53:     commander:
54:       enHighLevel: 1
55:     stabilizer:
56:       estimator: 2
57:       controller: 1
58:     tofSurface:
59:       # Common frozen SITL A4 v3: set once before STARTUP; never switched per mission.
60:       mode: 3
61:       padHeight: 0.30
62:       innovGate: 0.12
63:       surfTol: 0.06
64:       maxTransVz: 0.35
65:       confirmN: 3
```

[crazyswarm2_ws/src/dynamic_drone_crtp_bringup/config/marker_perception_competition_v3.yaml]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_crtp_bringup/config/marker_perception_competition_v3.yaml)

```text
1: marker_perception_node:
2:   ros__parameters:
3:     dictionary: DICT_4X4_50
4:     marker_ids: [0, 1, 2, 3, 4, 5]
5:     # The legacy marker_size_m observation field carries width.
6:     marker_sizes_m: [0.21, 0.21, 0.21, 0.21, 0.21, 0.21]
7:     marker_heights_m: [0.20, 0.20, 0.20, 0.20, 0.20, 0.20]
8:     primary_solver: iterative
9:     corner_refinement: false
10:     max_reprojection_error_px: 3.0
11:     min_normalized_area: 0.0001
12:     min_depth_m: 0.05
13:     max_depth_m: 10.0
14:     join_timeout_s: 0.025
15:     max_pending_frames: 8
16:     max_ego_age_us: 100000
17:     publish_debug_image: true
18:     tracker.position_alpha: 0.65
19:     tracker.velocity_alpha: 0.40
20:     tracker.max_frame_gap_s: 0.25
21:     tracker.max_predict_s: 0.20
22:     tracker.lost_timeout_s: 0.50
23:     tracker.max_pose_jump_m: 1.0
24: 
```

[crazyswarm2_ws/src/dynamic_drone_crtp_bringup/launch/m1_m2_m3_v2.launch.py]($WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_crtp_bringup/launch/m1_m2_m3_v2.launch.py)

```text
1: """Full Startup/M1/M2/M3 v2 sequence, existing owner contracts."""
```

## 증거 부록 B 메시지와 서비스 원문

### crazyswarm2_ws/src/crazyflie_autonomy_interfaces/msg/ChildStatus.msg

```text
builtin_interfaces/Time stamp
string child_id
string run_id
uint64 router_generation
string control_request_id
uint64 status_sequence
string state
string reason

```

### crazyswarm2_ws/src/crazyflie_autonomy_interfaces/msg/MissionStatus.msg

```text
builtin_interfaces/Time stamp
string top_level_instance
string mission_run_id
string active_phase
string execution_state
string active_child
string child_state
string router_owner
uint64 router_generation
uint64 backend_session
string safety_observed
bool progress_blocked
bool user_paused
bool safety_blocked
bool abort_pending
string termination_reason
string last_error
bool failure_termination_active
string failed_child
string failed_run_id
string child_failure_reason
string failure_origin_phase
string landing_outcome
uint64 failure_status_sequence
builtin_interfaces/Time failure_timestamp

```

### crazyswarm2_ws/src/crazyflie_autonomy_interfaces/msg/RouterStatus.msg

```text
builtin_interfaces/Time stamp
string node_instance_id
uint64 status_sequence
string active_owner
uint64 generation
uint64 backend_session
string execution_mode
string safety_directive
bool resume_required
bool pending_transition
bool backend_available
string last_error

```

### crazyswarm2_ws/src/crazyflie_autonomy_interfaces/msg/SafetyStatus.msg

```text
builtin_interfaces/Time stamp
string node_instance_id
uint64 status_sequence
string current_phase
string health_level
string decision
bool actuation_enabled
string active_reason
string observed_router_owner
uint64 observed_generation
uint64 observed_backend_session
string observed_router_mode
string last_application_result

```

### crazyswarm2_ws/src/crazyflie_autonomy_interfaces/msg/VehicleState.msg

```text
builtin_interfaces/Time stamp
string node_instance_id
string vehicle_id
bool pose_valid
bool kinematics_valid
bool status_valid
bool body_velocity_valid
float64 z_world_m
float64 vx_world_mps
float64 vy_world_mps
float64 vz_world_mps
float64 roll_rad
float64 pitch_rad
float64 yaw_rad
float64 yaw_rate_rad_s
float64 pose_age_s
float64 kinematics_age_s
float64 status_age_s
bool armed
bool flying
uint32 supervisor_info

```

### crazyswarm2_ws/src/crazyflie_autonomy_interfaces/srv/ActivateOwner.srv

```text
string request_id
string target_owner
---
bool accepted
string active_owner
uint64 generation
uint64 backend_session
string reason

```

### crazyswarm2_ws/src/crazyflie_autonomy_interfaces/srv/ApplySafety.srv

```text
string request_id
string directive
string reason
uint64 expected_generation
uint64 expected_backend_session
---
bool accepted
string effective_directive
string router_mode
uint64 generation
uint64 backend_session
bool resume_required
string reason

```

### crazyswarm2_ws/src/crazyflie_autonomy_interfaces/srv/ChildControl.srv

```text
string control_request_id
string child_id
string run_id
uint64 router_generation
string command
---
bool accepted
string run_id
string reason

```

### crazyswarm2_ws/src/crazyflie_autonomy_interfaces/srv/MissionControl.srv

```text
string request_id
string command
---
bool accepted
string reason
string run_id

```

### crazyswarm2_ws/src/crazyflie_autonomy_interfaces/srv/ResumeNormal.srv

```text
string request_id
string target_owner
uint64 expected_generation
uint64 expected_backend_session
---
bool accepted
string active_owner
uint64 generation
uint64 backend_session
bool resume_required
string reason

```

### crazyswarm2_ws/src/crazyflie_autonomy_interfaces/srv/SubmitDiscrete.srv

```text
string request_id
string owner
uint64 generation
uint64 command_id
string action
builtin_interfaces/Time issued_at
uint32 ttl_ms
float64 target_height_m
float64 duration_s
---
bool accepted
string result_code
uint64 generation
uint64 backend_session
string reason

```

### crazyswarm2_ws/src/crazyflie_autonomy_interfaces/srv/SubmitMotion.srv

```text
string owner
uint64 generation
uint64 sequence
builtin_interfaces/Time issued_at
uint32 ttl_ms
float64 vx_body_heading_mps
float64 vy_body_heading_mps
float64 yaw_rate_radps
float64 height_m
---
bool accepted
string result_code
uint64 generation
string reason

```

### crazyswarm2_ws/src/dynamic_drone_camera_interfaces/msg/CameraFrameMetadata.msg

```text
# One validated native image frame. Header stamp is the ROS gateway publish
# time, not camera capture time. Native time remains session-local GAP8 time.
std_msgs/Header header
uint64 session_id
uint32 frame_sequence
uint32 raw_tick_us
uint64 capture_end_tick_us
uint32 image_signature
uint32 width
uint32 height
string encoding
bool image_valid
bool state_available
bool association_valid
# time.monotonic_ns() in the gateway host; never interpret as ROS epoch time.
uint64 host_receive_monotonic_ns

```

### crazyswarm2_ws/src/dynamic_drone_camera_interfaces/msg/FrameEgoState.msg

```text
# Ego-state copied into the exact camera frame buffer at final DMA completion.
# Match frames with session_id, frame_sequence, and capture_end_tick_us.
std_msgs/Header header
uint64 session_id
uint32 frame_sequence
uint64 capture_end_tick_us
bool state_available
bool association_valid
uint64 gap8_state_receive_tick_us
uint64 state_receive_age_at_frame_us
uint64 receiver_sequence

uint64 stm32_boot_id
uint64 state_sequence
uint64 snapshot_tick_ms
uint32 clock_domain_id
uint32 reset_generation
uint64 imu_receive_tick_ms
uint64 tof_receive_tick_ms
uint32 imu_sequence
uint32 tof_sequence
uint32 imu_age_ms
uint32 tof_age_ms
uint32 flags
uint32 estimator_type
bool state_valid
bool tof_valid

# Body FLU, metres/second.
geometry_msgs/Vector3 velocity_body
# Body FLU, radians/second.
geometry_msgs/Vector3 angular_rate_body
# XYZW quaternion rotating Body FLU into Local World.
geometry_msgs/Quaternion orientation
# EKF Local World +Z height, metres.
float32 ekf_height
# Downward Body -Z range, metres.
float32 tof_distance
# Body FLU specific force, metres/second^2.
geometry_msgs/Vector3 specific_force_body

```

### crazyswarm2_ws/src/dynamic_drone_crtp_interfaces/msg/CrtpState.msg

```text
# Host-assembled CRTP telemetry state. The header timestamp is the ROS publish
# time, not a firmware sensor measurement time.
std_msgs/Header header

# Body FLU, metres/second.
geometry_msgs/Vector3 velocity_body

# Body FLU, radians/second.
geometry_msgs/Vector3 angular_rate_body

# XYZW quaternion rotating Body FLU into the local world frame.
geometry_msgs/Quaternion orientation

# EKF local-world +Z height, metres.
float32 ekf_height

# Downward Body -Z range, metres.
float32 tof_distance

# Accelerometer specific force in Body FLU, metres/second^2.
geometry_msgs/Vector3 specific_force_body

# True only when all three required CRTP log blocks have valid, fresh data.
bool valid

# Independent basic numeric validity for the current ToF field.
bool tof_valid

```

### crazyswarm2_ws/src/dynamic_drone_m2_interfaces/msg/BlockGapObservation.msg

```text
std_msgs/Header header
uint64 session_id
uint32 frame_sequence
uint64 capture_end_tick_us
uint64 snapshot_tick_ms
bool measured_this_frame
# Valid front pair and floor-derived opening; not passage approval.
bool valid
bool left_rear_observed
bool right_rear_observed
bool floor_clipped_pair
# Raw downward ToF used only for bounded observation manoeuvre clearance.
bool downward_range_valid
float64 downward_range_m
# Camera-origin yaw-aligned level FLU geometry; not World coordinates.
float64 front_depth_m
float64 rear_depth_m
float64 lateral_left_m
float64 opening_width_m
# Roll/pitch rectified image coordinates.
float64 left_inner_u
float64 right_inner_u
float64 processing_ms
string reason

```

### crazyswarm2_ws/src/dynamic_drone_m2_interfaces/msg/RingObservation.msg

```text
uint8 TRACK_TENTATIVE=0
uint8 TRACK_CONFIRMED=1
uint8 TRACK_TEMPORARILY_LOST=2
uint8 TRACK_REACQUIRED=3
uint8 TRACK_VISITED=4
uint8 TRACK_INVALID=5

uint32 track_id
bool measured_this_frame
bool geometry_valid
bool full_visibility
uint8 track_state
float32 center_u_px
float32 center_v_px
float32 radius_px
float32 diameter_px
float32 visible_arc_fraction
float32 brightness_support
float32 geometry_score
float32 confidence
float32 approximate_depth_m
float32 lateral_left_m
float32 vertical_up_m
float32 horizontal_bearing_rad
float32 vertical_bearing_rad
float32 scan_relative_bearing_rad
float32 observation_age_s

```

### crazyswarm2_ws/src/dynamic_drone_m2_interfaces/msg/RingObservationArray.msg

```text
std_msgs/Header header
uint64 session_id
uint32 frame_sequence
uint64 capture_end_tick_us
uint64 snapshot_tick_ms
bool image_valid
bool association_valid
bool ego_valid
uint32 visible_ring_count
uint32 confirmed_ring_count
uint32 duplicate_candidate_count
RingObservation[] observations

```

### crazyswarm2_ws/src/dynamic_drone_m2_interfaces/msg/WallObservation.msg

```text
std_msgs/Header header
uint64 session_id
uint32 frame_sequence
uint64 capture_end_tick_us
uint32 snapshot_tick_ms
bool measured_this_frame
bool valid
float64 capture_yaw_rad
float64 front_x
float64 front_y
float64 normal_x
float64 normal_y
int32 gray
bool[2] endpoint_observed
bool[2] passage_valid
bool[2] clipped
bool[2] rear_observed
float64[2] edge_x
float64[2] edge_y
float64[2] outer_x
float64[2] outer_y
float64[2] rear_x
float64[2] rear_y
float64[2] width_m
int32[2] edge_u
int32[2] outer_u
float64 processing_ms
string reason

```

### crazyswarm2_ws/src/dynamic_drone_marker_interfaces/msg/M3GuidanceStatus.msg

```text
uint8 PHASE_IDLE=0
uint8 PHASE_PRECHECK=1
uint8 PHASE_SEARCH=2
uint8 PHASE_FAR_APPROACH=3
uint8 PHASE_MID_ALIGNMENT=4
uint8 PHASE_NEAR_FOLLOW=5
uint8 PHASE_PRE_TERMINAL=6
uint8 PHASE_TERMINAL_PREDICTION=7
uint8 PHASE_TERMINAL_DESCENT=8
uint8 PHASE_TOUCHDOWN_CONFIRM=9
uint8 PHASE_DISARM=10
uint8 PHASE_COMPLETED=11
uint8 PHASE_REACQUIRE=12
uint8 PHASE_SAFE_TERMINATE=13
uint8 PHASE_FAILED=14
uint8 PHASE_VISUAL_TRANSFER=15

uint8 OBSERVATION_OBSERVED=0
uint8 OBSERVATION_SHORT_COAST=1
uint8 OBSERVATION_REACQUIRE=2
uint8 OBSERVATION_LOST=3

uint8 TOF_SURFACE_UNKNOWN=0
uint8 TOF_SURFACE_GROUND_LIKELY=1
uint8 TOF_SURFACE_TRANSITION=2
uint8 TOF_SURFACE_PAD_LIKELY=3

uint8 FOV_FULLY_VISIBLE=0
uint8 FOV_PARTIALLY_VISIBLE=1
uint8 FOV_EXPECTED_EXIT=2
uint8 FOV_UNEXPECTED_LOSS=3

std_msgs/Header header
string run_id
uint64 router_generation
uint8 phase
string phase_name
string reason
bool shadow_mode
bool guidance_valid
bool detection_valid
bool pose_valid
bool landing_target_valid
bool motion_direction_valid
bool feedforward_enabled
bool terminal_ready
bool prediction_valid
float32 observation_age_s
float32 marker_edge_px
float32 image_error_x
float32 image_error_y
geometry_msgs/Point target_landing_position_body
geometry_msgs/Vector3 position_error_body
geometry_msgs/Vector3 rover_feedforward_body
geometry_msgs/Vector3 relative_closing_velocity_body
geometry_msgs/Vector3 commanded_velocity_body
float32 commanded_height_m
float32 commanded_yaw_rate_radps
float32 prediction_age_s
float32 predicted_terminal_error_bound_m
float32 camera_center_height_m
float32 marker_ground_height_m
float32 camera_marker_height_error_m
float32 desired_standoff_m
float32 terminal_horizontal_remaining_m
float32 terminal_vertical_remaining_m
uint8 observation_use_state
float32 coast_age_s
float32 propagated_position_uncertainty_m
uint8 tof_surface_state
bool tof_valid
float32 tof_distance_m
float32 tof_jump_m
float32 ekf_height_innovation_m
bool height_reference_stable
float32 height_reference_surface_offset_m
float32 ground_relative_height_target_m
bool safe_landing_region_valid
float32 safe_landing_region_margin_m
float32 safe_landing_region_half_x_m
float32 safe_landing_region_half_y_m
uint8 marker_fov_state
float32 reconstructed_tof_sensor_height_m
float32 pad_relative_clearance_m
uint64 accepted_motion_commands
uint64 rejected_motion_commands

```

### crazyswarm2_ws/src/dynamic_drone_marker_interfaces/msg/MarkerObservation.msg

```text
uint8 UNINITIALIZED=0
uint8 MEASURED=1
uint8 PREDICT_ONLY=2
uint8 LOST=3
uint8 NUMERICAL_FAILURE=4

int32 marker_id
float32 marker_size_m
bool observed_this_frame
bool measurement_used
bool pose_valid
bool velocity_valid

# Canonical ArUco corner order returned by OpenCV: top-left, top-right,
# bottom-right, bottom-left in image pixels. Point32.z is always zero.
geometry_msgs/Point32[4] image_corners
geometry_msgs/Point32 image_center

# Raw PnP pose. pose_camera transforms marker coordinates into the camera
# optical frame. pose_body transforms marker coordinates into Body FLU.
geometry_msgs/Pose raw_pose_camera
geometry_msgs/Pose raw_pose_body

# Temporally filtered marker pose in Body FLU. During PREDICT_ONLY this is a
# bounded prediction and observed_this_frame remains false.
geometry_msgs/Pose filtered_pose_body

# Target-minus-vehicle translational velocity expressed in Body FLU.
geometry_msgs/Vector3 relative_velocity_body
# Estimated target velocity expressed in Body FLU when valid ego velocity is
# available: relative_velocity_body + vehicle velocity_body.
geometry_msgs/Vector3 target_velocity_body
# The same two vectors rotated into Local World using the frame-associated
# Body-FLU-to-Local-World quaternion. These are velocities, not positions.
geometry_msgs/Vector3 relative_velocity_local_world
geometry_msgs/Vector3 target_velocity_local_world

float32 optical_depth_m
float32 distance_m
uint8 tracking_state
builtin_interfaces/Duration time_since_last_detection

float32 reprojection_error_px
float32 normalized_area
float32 border_margin_px
float32 ambiguity_reprojection_gap_px


```

### crazyswarm2_ws/src/dynamic_drone_marker_interfaces/msg/MarkerObservationArray.msg

```text
uint8 FRAME_ACCEPTED=0
uint8 FRAME_REJECTED_ASSOCIATION=1
uint8 FRAME_REJECTED_IMAGE=2
uint8 FRAME_REJECTED_TIME=3

# Gateway publication time. This is not camera capture time.
std_msgs/Header header
uint64 session_id
uint32 frame_sequence
# Session-local GAP8 monotonic time and the authoritative tracking clock.
uint64 capture_end_tick_us
uint8 frame_status
bool image_valid
bool ego_state_available
bool ego_state_valid
bool association_valid
string camera_frame_id
string body_frame_id
MarkerObservation[] observations
int32[] unknown_ids
int32[] duplicate_ids


```

### crazyswarm2_ws/src/dynamic_drone_marker_interfaces/msg/RoverState.msg

```text
uint8 TRACK_UNINITIALIZED=0
uint8 TRACK_REACQUIRING=1
uint8 TRACK_MEASURED=2
uint8 TRACK_PREDICT_ONLY=3
uint8 TRACK_LOST=4

uint8 MOTION_UNKNOWN=0
uint8 MOTION_STOPPED=1
uint8 MOTION_ACCELERATING=2
uint8 MOTION_CRUISING=3
uint8 MOTION_DECELERATING=4
uint8 MOTION_REVERSING=5

uint8 POSE_SOURCE_COMMON_PNP=0
uint8 POSE_SOURCE_ITERATIVE=1
uint8 POSE_SOURCE_IPPE=2
uint8 POSE_SOURCE_IPPE_SQUARE=3

uint8 REJECT_NONE=0
uint8 REJECT_INVALID_POSE=1
uint8 REJECT_INVALID_EGO=2
uint8 REJECT_STALE_EGO=3
uint8 REJECT_FRAME_MISMATCH=4
uint8 REJECT_HEIGHT_INCONSISTENT=5
uint8 REJECT_INNOVATION_REJECTED=6
uint8 REJECT_TIMING_INVALID=7
uint8 REJECT_SESSION_RESET=8
uint8 REJECT_REACQUISITION_PENDING=9
uint8 REJECT_NUMERICAL_FAILURE=10

# Gateway publication time inherited from the exact camera FrameBundle.
std_msgs/Header header
uint64 session_id
uint32 frame_sequence
uint64 capture_end_tick_us
int32 marker_id

bool observed_this_frame
bool detection_valid
bool marker_pose_valid
bool ego_state_valid
bool position_valid
bool velocity_valid
bool landing_target_valid
bool innovation_rejected
bool speed_prior_used
bool corner_refined
bool height_constraint_used
bool height_correction_used
bool motion_direction_valid
bool prediction_valid
uint8 measurement_rejection_reason

# Detection-only fields remain valid when planar PnP is rejected. They are
# copied from the ID-0 observation associated with this exact native frame.
geometry_msgs/Point32[4] image_corners
geometry_msgs/Point32 image_center
float32 normalized_center_x
float32 normalized_center_y
float32 border_margin_px
float32 optical_depth_m
float32 distance_m

float32 marker_quality
float32 last_measurement_age_s
float32 prediction_age_s
uint8 tracking_state
uint8 rover_motion_state

# All poses transform the named object frame into Drone Body FLU.
geometry_msgs/Pose raw_marker_pose_body
geometry_msgs/Pose refined_marker_pose_body
geometry_msgs/Pose filtered_rover_pose_body
geometry_msgs/Pose landing_target_pose_body

# Rover-reference target-minus-drone velocity and Rover velocity, Body FLU.
geometry_msgs/Vector3 relative_velocity_body
geometry_msgs/Vector3 estimated_rover_velocity_body

# Estimator transparency fields; these are not separate measurements.
geometry_msgs/Point predicted_position_body
geometry_msgs/Vector3 innovation_body
float32 innovation_norm_m
float32 estimation_quality
float32 processing_latency_ms

# M3-only pose refinement transparency. These fields describe how the marker
# measurement was produced; they are not additional independent sensors.
uint8 pose_source
uint8 pnp_candidate_count
uint8 selected_candidate_index
float32 raw_reprojection_error_px
float32 refined_reprojection_error_px
float32 pixel_width_px
float32 pixel_height_px
float32 pixel_area_px2
float32 height_residual_m
float32 height_correction_m
float32 height_ray_vertical_cosine
float32 temporal_translation_error_m
float32 pose_selection_cost
float32 position_uncertainty_m
float32 effective_innovation_gate_m
float32 effective_position_gain

```

## 증거 부록 C 입력 fingerprint

- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_crtp_bringup/setup.py` SHA256 `d6260b46326268c5b8219de803bff7594a5697f722d836f3152a4db8550455c2`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_crtp_bringup/package.xml` SHA256 `e29de15453c6e67581e1a2c76eb907b56adc9ce3829677ca7886985328fc5206`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_crtp_bringup/dynamic_drone_crtp_bringup/__init__.py` SHA256 `ab55b6280b50d6f8691ff4fbfb4097e860680fc27efcf97992e6e3e975395864`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_crtp_bringup/config/marker_perception_competition_v3.yaml` SHA256 `e47f88bcfc4f11b36c8a713e6d9ebe4d3b1b701cb229b123323997b7f5fa991a`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_crtp_bringup/config/crazyflies_sitl_a4_frozen.yaml` SHA256 `1f0fc1fbe7e1eca8b39ecda592a6afd88ae4ea246a71a99ee4231c26b02e479c`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_crtp_bringup/launch/safety_monitor.launch.py` SHA256 `b9dc6903df09cdc66ef76c5145e0fb9f9b8a9770357a9b10d3c08a04bca7a565`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_crtp_bringup/launch/mission_stack.launch.py` SHA256 `788e454259d77f56f1265094aec309e45c7f025a00eaa497b8869be6181f59d1`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_crtp_bringup/launch/camera_gateway.launch.py` SHA256 `81b57d495aa30459ae48bc0db775838278c6a254f60ea479d44d617e09ffbd62`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_crtp_bringup/launch/top_level.launch.py` SHA256 `aaf3f6330cbcf57f52e8ede239377ba6a2d34efe290192c6263b5e994fac77a7`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_crtp_bringup/launch/m3_rover_tracker.launch.py` SHA256 `1ef8ebbea8d32382c74051dab204e59d4f7ef5f52248af2a73b9f24304af0ac1`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_crtp_bringup/launch/command_router.launch.py` SHA256 `9029466a72ae20619ee2cb2a3b345c361a829e116550bacf471ded0b7be918ae`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_crtp_bringup/launch/m1_m2_m3_v2.launch.py` SHA256 `08e82cc1d668a68e1791c7a2aba379f74273db3d4af313397207170a651e3c0d`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_crtp_bringup/launch/marker_perception.launch.py` SHA256 `b2f8da127a0c008c0b37d2ff053d44d0dfeb226dbc0b539a0f00677dcd2aca04`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_crtp_bringup/launch/crtp_interface.launch.py` SHA256 `2e02d2a051211029421a982048ae7b30704427d6ff7548b5b8d54c3afb615a71`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_crtp_bringup/launch/m2_m3_v2.launch.py` SHA256 `d91dab1ddd7c345b7bf6920c70553689513c072d7c38b1480da2e38edc6573d2`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_crtp_bringup/launch/flight_lifecycle.launch.py` SHA256 `90c83b365ccc1fc2f455f4d8f197c2b2f31c19985f0a3d8b347e7a6bc51bb169`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_crtp_bringup/launch/competition_v3.launch.py` SHA256 `2a7fb76aeb734c6d809e73ddca0965da14983a7f2160b907aeef5302278a2bdf`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy/package.xml` SHA256 `01472981b868ba30d7a0c177639878b4688323f165006628cbab04f6462e3a55`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy/config/autonomy.yaml` SHA256 `79cd59f1cad38941798e68c6089ce610d873e97ec997bc217cadde2d031634e7`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy/include/crazyflie_autonomy/router_vehicle_state.hpp` SHA256 `2cc29593304f97fc44a6e07c1795e8eb85503d4632883dc20af38e9c323ccf95`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy/include/crazyflie_autonomy/autonomy_node.hpp` SHA256 `99ae8d2433e11d347216af47a8bf374ee6b19c2b28ce21b29526b4afc9b71b82`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy/include/crazyflie_autonomy/crtp_router_state_input.hpp` SHA256 `0b515eb585c4e706a6e5927717b13cbd21e282b71324a87b091327c88d8a68f2`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy/include/crazyflie_autonomy/command_types.hpp` SHA256 `857cf2f098d0d2ce6285e8d380244480a6e4e8c821eefa961c717de4329eef1f`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy/include/crazyflie_autonomy/command_router_types.hpp` SHA256 `d05d60b3bc1d4143a69e5ffe4dee809f89fdb7cd9d7a5933124fdf21c4c824f8`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy/include/crazyflie_autonomy/crazyflie_command_client.hpp` SHA256 `f0b56dda1c88756fdd95d017cdebafbb65bd8ee1d86902497d30efb3c78237eb`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy/include/crazyflie_autonomy/command_router.hpp` SHA256 `9d53516b398113c13615a3f7e0f143c12b55bedbc3391b950ed2c319b501b092`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy/src/autonomy_main.cpp` SHA256 `51ef53ee7d83c50738d81d437b15f2e1b5dd6a793274cff700c6b8f14972282c`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy/src/crtp_router_state_input.cpp` SHA256 `7fb5eb188e93add50e9a9f8f80d7d2e1cd80636e8431ff34588a7d59bc6a029d`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy/src/autonomy_node.cpp` SHA256 `41e98260e1c0e6c4539ba6de7712c1b175c874b759323b98f9f44d370ee9157d`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy/src/crazyflie_command_client.cpp` SHA256 `00441e9a8333786b2437a983660747f2b5243950cf37192aa0e92c497302efa5`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy/src/command_router.cpp` SHA256 `f98fec28bcd6d55b173b39540166e7e6669a77a015845540e0568e7410136572`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_guidance/package.xml` SHA256 `fe6c9b693d3fc17d2d396961d0bdbee4d1f687513026ad38a1b8cf421f1c37b0`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_guidance/config/m2_guidance_terminal_gate_block_active_view.yaml` SHA256 `7e00277f5e1e78d12093e826014f425716f7e7be82bdf9a2c179513a64790497`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_guidance/include/dynamic_drone_m2_guidance/core.hpp` SHA256 `5d05aa4cb74178ea81140640b1e52bd78b373a6862b8b3a6eba7e9a91420246e`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_guidance/include/dynamic_drone_m2_guidance/block_core.hpp` SHA256 `8d097360454ac157b0335fc259c9853d62b88e2cb12fdebe4a2fe5b764d4613e`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_guidance/include/dynamic_drone_m2_guidance/terminal_gate_config.hpp` SHA256 `4c26f213f580eb1e6d8f9f9ecdad808ce50f1fc801ad6aacd12299c150931ccf`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_guidance/include/dynamic_drone_m2_guidance/wall_core.hpp` SHA256 `89c1689930388adee44ae03502cb8e925ca802b1b5e4139615c488125bb3b411`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_guidance/launch/m2_guidance.launch.py` SHA256 `770882379933a83bc0e88d6c783423d415d0141faac2bcb6351d5fcc07a2e48e`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_guidance/src/core.cpp` SHA256 `341333ce0b72774099ee10bb5776ac06709899886d74d2ee449f2df95ec89efd`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_guidance/src/node.cpp` SHA256 `d3d7b4234421a656f9eb5d2bd4fdc8976344afcfa4412864e1b1841e021877ab`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_guidance/src/wall_core.cpp` SHA256 `19323d7afd35392f003a600caa5094d8c6ff9827b79d109a211d0b5a0d43965c`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_guidance/src/block_core.cpp` SHA256 `6d9ee9c30a78d8953bc724f9e8371f551eee24513a62eb143d80f84217f992cf`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m3_rover_tracker/package.xml` SHA256 `75e8d506dcd63d1e4500c688c9aed013c70edb88310c403545a499502bffb447`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m3_rover_tracker/config/m3_rover_tracker.yaml` SHA256 `82f9a87c7c308db5779b5b01e1513a408559706429693eb9932024bce0c3cf5d`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m3_rover_tracker/include/dynamic_drone_m3_rover_tracker/rover_tracker.hpp` SHA256 `4c8139bb255dbeb14d8e9fdd85304ca6ddbb9f73182c6b4dde52af80b180297b`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m3_rover_tracker/include/dynamic_drone_m3_rover_tracker/pose_refinement.hpp` SHA256 `5baf308fa8f0d5211d90e3844815c1f54a65450400a8526ba1c08da0615cbfac`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m3_rover_tracker/launch/m3_rover_tracker.launch.py` SHA256 `6fd1d32f1bfe09406a9f75941308bef04e886ef553b26e03b9bbabea57799b0d`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m3_rover_tracker/src/m3_rover_tracker_node.cpp` SHA256 `3474738c6afa0011c7534185980cc6ab443ed41b5ca4242f6897a7caffbd9e23`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m3_rover_tracker/src/rover_tracker.cpp` SHA256 `7e7fd1f4bf264f1cc58547f8b565c3526fee0a3e40f9e2823e0ad5f3ca41a88d`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m3_rover_tracker/src/pose_refinement.cpp` SHA256 `4a13e8cff7b4e63436244dba7f3e884d239977a3f32e9c9378fc05ed25571e1b`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_camera_interfaces/package.xml` SHA256 `a3be23c54d9e49bafce3d0087525ca8cd1d55c6d6a979ddcf16e4f5ff4622ea7`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_camera_interfaces/msg/FrameEgoState.msg` SHA256 `88129f9f9ce5241574b042a84826dfa06d2427df9ba0634af0d4e378ab13558a`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_camera_interfaces/msg/CameraFrameMetadata.msg` SHA256 `8833bb834128127b6e11a3ee4a4b579cb1060b7260d59e4e3c1d2a293f513452`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_camera_gateway/setup.py` SHA256 `3a3b6b173f335ba89aefe3c65109a928a4ff539da406f176a3edbcafa09d526f`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_camera_gateway/package.xml` SHA256 `09bc1fbae2bb1fc9d2418487161938fa31df3721a587a47239eeba2614a88cf7`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_camera_gateway/config/camera_gateway.yaml` SHA256 `262df043ead6b1cada003af08535237b00e0bc9c054b542655dc7fac04acf464`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_camera_gateway/dynamic_drone_camera_gateway/camera_gateway_node.py` SHA256 `131d52b5947c6df8f5262cd36e477ca906fb533fa30c0f7deba1f06a881edb4b`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_camera_gateway/dynamic_drone_camera_gateway/__init__.py` SHA256 `f9b61df3e3fc478f5ca490ff6c6564db23f050e61c045301c6e4a5e56c9b5d68`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_camera_gateway/dynamic_drone_camera_gateway/native_protocol.py` SHA256 `41b45177c292a4d1e3280ad976ef01db7d070937cfc04e93fc452532f364801c`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_camera_gateway/launch/camera_gateway.launch.py` SHA256 `e1ad06ac9ea055c6fd0c1fa583f22658d57912c2203cbc3c3a002fa6b05134d6`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_marker_interfaces/package.xml` SHA256 `5e385b5bad39c7fbea901c1d73707e0cd1dff90c78fc203e00c3492284f0152d`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_marker_interfaces/msg/MarkerObservation.msg` SHA256 `9dd6616f8f5bf2ea24ddaa169e0d642e72c81502cb992aa99449171b4d370c6a`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_marker_interfaces/msg/MarkerObservationArray.msg` SHA256 `29ad60158f2562d0a6c1251aeb70af607fff2cecf2e861f1ca67e972fc76ae5c`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_marker_interfaces/msg/M3GuidanceStatus.msg` SHA256 `15c9b9e5ceafc6310b9f4ecfe05727cc91e0951601ccb26e835880331ffa70dd`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_marker_interfaces/msg/RoverState.msg` SHA256 `03d106e4d89fd17f8e272916324d8ab0b2f61a2fd56c2129ce06b0f2c0109942`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_interfaces/package.xml` SHA256 `f2946eb4d66db4650eafc0d3de41e06838f8ba31a63e796cb204083b92a270c9`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_interfaces/msg/BlockGapObservation.msg` SHA256 `12e18f3d77fd2bfc166f09caae4d7fe1cd511be1e72cfe056c25797c6fc36d14`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_interfaces/msg/WallObservation.msg` SHA256 `0d313ae8f1b4716e73e622f6a3e87745d47537c8a81c1cc87f4de92bbbc6c2f0`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_interfaces/msg/RingObservationArray.msg` SHA256 `0c9f5632855ad94de67854c64f7d5428b4bd5394425d96be17205711d39d98a6`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_interfaces/msg/RingObservation.msg` SHA256 `3aac2e355a180fe7e3c4eacc641f89d65c6eaf2ecd6b432ee916780bb5f9c5ca`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m1_guidance/package.xml` SHA256 `a54d9d90b88eff68aae0ab0bded081579f0090493064e539a65ffa4981a61469`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m1_guidance/config/m1_guidance_integrated_gate.yaml` SHA256 `fe1bb60148d684ca416a293bd33efa4303934307c6a583004848293bb83da039`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m1_guidance/include/dynamic_drone_m1_guidance/node.hpp` SHA256 `131adcdd01f2f464f070da2c3c10d8d5c1dac7a69f435505602f5f9684e38cec`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m1_guidance/include/dynamic_drone_m1_guidance/core.hpp` SHA256 `e1778697bfa0d1f371a96b65459dc57857a4f419b2135f3599ea17c970a66742`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m1_guidance/include/dynamic_drone_m1_guidance/observation_adapter.hpp` SHA256 `3eae9d26f9cf321acb524770ca83e766100a52e80e0fde612226fc00b83d238b`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m1_guidance/src/core.cpp` SHA256 `2cea27566fcc38bcd85dd6824eed7ccd297f804d38405928a628a2eb640ec2da`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m1_guidance/src/observation_adapter.cpp` SHA256 `f4e3bbd15d07b0f0cc5dfe6fae5ef4ae556467e068665442aabd666cbf817c1b`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m1_guidance/src/node.cpp` SHA256 `184f3e8826a5d5141d660a9deabd49271915df927a444eebb8c019c1b01fa0b1`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m1_guidance/src/main.cpp` SHA256 `2a7a013b3c9e27a6c5c8f9d7766c04c4528e8f4119fa4cb0b98f37c0e0397b26`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_crtp_interfaces/package.xml` SHA256 `65a3c158b0d412add98a3a1f917ef0e880fc4506128a46bf7cb5dc31ceeb7f6b`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_crtp_interfaces/msg/CrtpState.msg` SHA256 `2497e6e6b93b9d480dbcadf910a116672c3e18cdf4ed4029f1e4d3ff6804bc94`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_marker_perception/package.xml` SHA256 `bfdb5d781016d96d9fb9148a915f1c4520ce685d48367c8a1ec2a25c336868f3`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_marker_perception/config/marker_perception.yaml` SHA256 `4eed7a3e51e7e5b7738d0cf592bd6adfdb71e7b5b231a08df0ea899aee81da4d`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_marker_perception/config/camera_sim.yaml` SHA256 `2ae64d4e57849c49e92e7972f727fbfed903645c237531c6d531e05da5ed2ce6`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_marker_perception/include/dynamic_drone_marker_perception/aruco_core.hpp` SHA256 `5328ec4c7f8c603f6b4a97eb491cfedcdaa96fb41ff3d8e075901c1060c78a33`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_marker_perception/include/dynamic_drone_marker_perception/frame_order.hpp` SHA256 `f002fed6f83d7a519118b9790a91db1fe0aa4906b5299875319744b2413088d5`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_marker_perception/include/dynamic_drone_marker_perception/calibration.hpp` SHA256 `de967f9307552a4748f4dca59775fb75a06c828d0ae8d9317a15de839a2d4dde`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_marker_perception/include/dynamic_drone_marker_perception/marker_tracker.hpp` SHA256 `88d06c78fc9a9d71d6cc0606f69bdb71f1f12c6a42c95baa64ba5689071de6ed`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_marker_perception/include/dynamic_drone_marker_perception/frame_association.hpp` SHA256 `a8a4f7710e7c94bc13003a4571f58ac9371620112179cce634a0a407897fe963`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_marker_perception/launch/marker_perception.launch.py` SHA256 `6f44936b7d895beb2c60d1701943a56d0835adeccf74f0f546c2ee28d306292b`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_marker_perception/src/marker_perception_node.cpp` SHA256 `14fb28d179157c5d6a3b423716419691067f2f5ceeb8e327a77c3eb7770eb245`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_marker_perception/src/marker_tracker.cpp` SHA256 `81f731787a6537b0aaee083a9cba18a8af819b8f4a420ee8f7ed5adb7627e0f1`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_marker_perception/src/aruco_core.cpp` SHA256 `e067300bc0313560c1078c9440c76770ee09c8ab815d8e8d8f2d2ed7857313fc`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_marker_perception/src/calibration.cpp` SHA256 `324a0455919797457c13e2bf7125212a49ca924c25abe7ba1248ef7898eea445`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_crtp_adapter/setup.py` SHA256 `280284f493768527669c94bed4643ff9a2db7a7e14c707da56653bc817603e5f`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_crtp_adapter/package.xml` SHA256 `6ff50fa2894ae33b3190dea20176d831fd607c3d64947c0dca23c81b8fbd1509`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_crtp_adapter/config/crtp_adapter.yaml` SHA256 `d1151545cd81030999035ce6367d94788009484e3dc0593d89b5d9cd892a098b`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_crtp_adapter/dynamic_drone_crtp_adapter/node.py` SHA256 `380fd4e0e496283215c8a3716eaa513913002ba3102712e9205a5c4f4393573c`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_crtp_adapter/dynamic_drone_crtp_adapter/__init__.py` SHA256 `d50ba72f39150f0157ba7fa1efedbce0ecced460188dd68868e7000e598a6803`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_crtp_adapter/dynamic_drone_crtp_adapter/state_assembler.py` SHA256 `5c043c08231b3a8fadf3fda4e0020c0bc4d63b02dc91f14a287792843d3f8a21`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy_interfaces/package.xml` SHA256 `bb8d4ee35258aadf3a03810eef729f7dace2cb2ddf9f46f9e5ff0d0394c1c069`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy_interfaces/srv/ChildControl.srv` SHA256 `fc51de1b85851c2c678d48f6ebcea565742cb9642e6f81a884ec6690e891611e`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy_interfaces/srv/ApplySafety.srv` SHA256 `dc91a08ae3e4ed08896d9ef6954c5a1f9968a1761f9030fda3ef9cfca8671c36`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy_interfaces/srv/MissionControl.srv` SHA256 `b804c5e60c3d5b0a745b6456619984da9dfb33167c60e3cbb6cbd2fcd7f97cc0`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy_interfaces/srv/SubmitMotion.srv` SHA256 `b91e4c430cf31091d204a95e9342a545cc09335fc003f96abca67ee83d3be162`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy_interfaces/srv/ResumeNormal.srv` SHA256 `f8797d0afe86b9f079de6cb31f4038659858e776660343f02d31f2fee49e3b8b`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy_interfaces/srv/ActivateOwner.srv` SHA256 `eb191a08f7e35d8accb42c6ffd8434130c62780f574824c76d3d0d332c4269a8`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy_interfaces/srv/SubmitDiscrete.srv` SHA256 `43bf59861032c389458f1b329b13e1635795fc00570c85739005b9f169bb6687`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy_interfaces/msg/MissionStatus.msg` SHA256 `3869417d2052c3925242e8aaf23e0607e44b15fda4420f9460c6e2d13a46cb8a`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy_interfaces/msg/ChildStatus.msg` SHA256 `210d3e6ee2a46b86505bb164dc3dd212f46af89ff6afbad1ace34bb95df5bd6e`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy_interfaces/msg/VehicleState.msg` SHA256 `60a055e268a0bd3b4083d724535ae45553e71f359038bda63f100e7a7031c9bf`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy_interfaces/msg/SafetyStatus.msg` SHA256 `bae2c194d45f9ea3e0e9e17878ab4a658774363a6a646fb92021cdb8a301943d`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_autonomy_interfaces/msg/RouterStatus.msg` SHA256 `498845d3a28c6191efdfe7a42a1d379428c2fac67c6e899eef673470fce2b023`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_final_landing/package.xml` SHA256 `f3768a55b39882691c2632507b1743749bc6d7931edcf19821fc5d2ffbee85e9`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_final_landing/config/final_landing_integrated_v2.yaml` SHA256 `6cbcd49536330f7b502ef49152b3272dccfde36c8d8905a06d5f65acea1c2e76`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_final_landing/include/crazyflie_final_landing/final_landing_fsm_core.hpp` SHA256 `182b47f8c016e03f9efeb3ed6c701ec61a57c3c6377d61ae34e8b96baa29e375`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_final_landing/include/crazyflie_final_landing/final_landing_types.hpp` SHA256 `a0c2033db46b53ff57c16c093550d243c21fd642b36efa552e5e90bb48bce2e5`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_final_landing/include/crazyflie_final_landing/final_landing_node.hpp` SHA256 `b9e2fc896919b54072e50462b7bdb096c315601fbe470ffb223fe710dba6a616`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_final_landing/src/final_landing_node.cpp` SHA256 `95ea071420f09ac2622990f6da66a651839e459b3e3e102e1e3d53e13939e53e`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_final_landing/src/final_landing_fsm_core.cpp` SHA256 `0c194f8dad7ed48c61a03e51d44882bed0afee59061f933462e96d13416a7ad3`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_final_landing/src/final_landing_main.cpp` SHA256 `b8186ff7bb0934b41c55033e2299315ee7a4f381aed2e24b2aa3dd5962d3a6f7`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_gate_core/package.xml` SHA256 `3106553f6962e3f663fcc4cc3d588931f929a6efb09183f25b5a4031f7121fc7`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_gate_core/include/dynamic_drone_gate_core/gate_core.hpp` SHA256 `d019ef2173d3bdc4b6ab09e6d88a7d35cb865fadcf1e1dc4b5d5ac01eb3dea5d`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_gate_core/src/gate_core.cpp` SHA256 `4629fb570e9ea253c3d8813588b9a00956d209677bc46711d6240ea2d6cc7a8f`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_gate_core/src/gate_detector.cpp` SHA256 `c1285854ef0cb441d4594c4557ddd1f0166d7d3abde768730ff33b3d1134f235`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m3_guidance/package.xml` SHA256 `4c96cdb25499f72e4a8b7de0ffedf351e73607476e14e0e534a6c6e1a79c0d67`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m3_guidance/config/m3_guidance_integrated_v2.yaml` SHA256 `d0f83802449cff13811372a18c2f71647686bb3d006cc7aa29d2bf60f04abb74`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m3_guidance/include/dynamic_drone_m3_guidance/core.hpp` SHA256 `bc19fe282a728e62a83da2c152d2e4f34f33eded43bb9c2b75d18aba2b26df22`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m3_guidance/launch/m3_guidance.launch.py` SHA256 `4101ec85e676a007c50483b8e5852076bd5ea82d5320ec050adc973d6b76ecaa`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m3_guidance/src/core.cpp` SHA256 `b6cd7ee355443788c5058a5162ef4b1edc225544ef8509a141825d7c49d31728`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m3_guidance/src/node.cpp` SHA256 `1f972269e01dabbac3e87da5c381abe2d7be1573f6e0a8ac1789c15318bd7c8a`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_perception/package.xml` SHA256 `87646f914ea0c903c4d217087107c4db562153ac41ef14b0e0a4f6450abbfa6e`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_perception/config/m2_perception_final.yaml` SHA256 `9346346f12e2a0b6261aa2d65c21f38d620d91a7df170da67c396ca1f0095a95`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_perception/include/dynamic_drone_m2_perception/types.hpp` SHA256 `5d818033c6a35a8224fe1265fe3b58a2b45e101712adf356c30aecc6db8864c7`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_perception/include/dynamic_drone_m2_perception/ring_detector_core.hpp` SHA256 `c6f0604cd9dc6293aa4c6463db0635cce145dbd9c10eb80c6247ac64e796ce38`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_perception/include/dynamic_drone_m2_perception/ring_tracker_core.hpp` SHA256 `32f2980f3c217684d00290a7ae35d12813615f3e8d383275ea0849f64d732b94`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_perception/include/dynamic_drone_m2_perception/block_geometry_core.hpp` SHA256 `a19d54bec83a3065faad11eed1a158b2e750d59f11ab6b0914f02f6117dbe338`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_perception/include/dynamic_drone_m2_perception/wall_geometry_core.hpp` SHA256 `8bc1a5ace2e7f240cf1a6dc7966605ddc9c8d878302248fcdf82924b291f0a6d`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_perception/launch/m2_perception.launch.py` SHA256 `38bc64886d84db677c2ac03f8f3742230124e1e445ccbddc3a6e88af518f34d9`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_perception/src/block_geometry_core.cpp` SHA256 `f255e6f718e0b05623af074665e585f0514a557ea1794a19c9dafffcf2ff8c1d`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_perception/src/ring_tracker_core.cpp` SHA256 `3a478726b90d4b4cdb10cecdc7257b31964b5e4c8feadc6cff5e7e13e9001b12`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_perception/src/node.cpp` SHA256 `84a0546171b1798d79bd245247e304a3c21f052d761547b27520de028af7d252`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_perception/src/wall_geometry_core.cpp` SHA256 `c36d0ecf20eddf556789ec77584db818db05973c8bd737cfedec2a6542cfa77d`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/dynamic_drone_m2_perception/src/ring_detector_core.cpp` SHA256 `ee3c9995dd1a85e63d458bd001aea809fa0712894f7aec05da19f588ef0f81e4`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_top_level/package.xml` SHA256 `a063286271161091b8a92f829a61577db1dcb5e67a85b3505f7b578dec27dab0`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_top_level/config/top_level_m1_m2_m3_v2.yaml` SHA256 `f7f64d41a7e0931ac325f78c32977a479046951be43c8068590cd0048bbb2e92`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_top_level/include/crazyflie_top_level/top_level_node.hpp` SHA256 `14d3c7fa66228827a47aeb6051c9899c3e96907810a8aeb54185015be6524d36`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_top_level/include/crazyflie_top_level/top_level_types.hpp` SHA256 `a23f400bc559bb40b1e806ed3a91ca5c4e04cfe5c14b3fa3d3b8f3ce8881da10`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_top_level/include/crazyflie_top_level/top_level_fsm_core.hpp` SHA256 `9c817463426051137089713b87044348daee84413d3a35b66978b30b2d5dc19b`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_top_level/src/top_level_fsm_core.cpp` SHA256 `88c9e09f12e2ea1f5157c547cdf232280c16e7cfb587d9be306db9bb8ef4f8c3`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_top_level/src/top_level_node.cpp` SHA256 `5932b8b6c9e402bcc608e868e286c363a0fbb1f0a9d9564df48df4c9c317ed7b`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_top_level/src/top_level_main.cpp` SHA256 `c95a0316f695fac1be4a635700592cf0e638e7ff6f41b3361a026322429b173f`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyswarm2/crazyflie_interfaces/package.xml` SHA256 `d6987eac44bd91d670360f9f585e8dea14072bbbe6bf74874d56fac1da4d9a0b`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyswarm2/crazyflie_interfaces/srv/UpdateParams.srv` SHA256 `eb849536cd5b03ef81a25e2c862fdd69af764a64f7aa5fb79ab03fe4b6232ec9`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyswarm2/crazyflie_interfaces/srv/Takeoff.srv` SHA256 `e3b9c43bd7a3e7d1dde2381f817277b333de5c2f71c6647921ee94c32f471d5d`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyswarm2/crazyflie_interfaces/srv/GoTo.srv` SHA256 `65b438f6a09e86c91bcb028fb7b16bd6803a06c57f008e2ce06840fafb5396f4`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyswarm2/crazyflie_interfaces/srv/Arm.srv` SHA256 `239f9f5a53602b81d75b1e43912840720fb769f10353cb0158d5e565b9d642a0`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyswarm2/crazyflie_interfaces/srv/Stop.srv` SHA256 `40e8db5b6d24f1d943625df72d59ee2d7fafbaf53156c01eaed28dde1dd1effe`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyswarm2/crazyflie_interfaces/srv/AddLogging.srv` SHA256 `0f096649bb03efcc2e5851dcdf0563df7afbbff40d7f8bb924fafcaa2fc27de3`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyswarm2/crazyflie_interfaces/srv/RemoveLogging.srv` SHA256 `d6950c7250191d97375563579a3d342390f98c3860dc29ba78e86dfabb8b0ee1`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyswarm2/crazyflie_interfaces/srv/StartTrajectory.srv` SHA256 `8059352f28e5868332b847e2b13ca6ba318c28c1337377f6dbdc750d0b3df991`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyswarm2/crazyflie_interfaces/srv/NotifySetpointsStop.srv` SHA256 `3b4a4df3265a6df22e85427632e0f2562a75fc7d605a703cf09173e27a7d1c5d`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyswarm2/crazyflie_interfaces/srv/SetGroupMask.srv` SHA256 `40e8db5b6d24f1d943625df72d59ee2d7fafbaf53156c01eaed28dde1dd1effe`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyswarm2/crazyflie_interfaces/srv/Land.srv` SHA256 `e3b9c43bd7a3e7d1dde2381f817277b333de5c2f71c6647921ee94c32f471d5d`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyswarm2/crazyflie_interfaces/srv/UploadTrajectory.srv` SHA256 `1a52da3ebcdbbc39289d1a654893d6f40d3920a95e67defc43da3d46cfbda3fb`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyswarm2/crazyflie_interfaces/msg/Hover.msg` SHA256 `520192d5ab46f3ffbedb26b88d8f08dfc49cfb1a58e76ee72c3a01af30eb854e`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyswarm2/crazyflie_interfaces/msg/ConnectionStatisticsArray.msg` SHA256 `02ae5d6e34f4ece580fa6a5ec6d4669e9e94e4aae593ef10424057493077df7e`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyswarm2/crazyflie_interfaces/msg/LogDataGeneric.msg` SHA256 `e6fd92a8a683d4f0b181d079cf4acc3fe811a5b1a2c44cdda9539632cd5e2b11`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyswarm2/crazyflie_interfaces/msg/FullState.msg` SHA256 `20fd4e33fe6c26d4809e14faba390768d8365d3ec5c5594a72ec67feb14e5f7f`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyswarm2/crazyflie_interfaces/msg/LogBlock.msg` SHA256 `ee3b6797644cff5a276173f6380322253ce2e499f4a6d9b2480ec212c6e1afef`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyswarm2/crazyflie_interfaces/msg/ConnectionStatistics.msg` SHA256 `a96f9115f177e109a995f64cbdafce2dba55c2b822381df25308f485f6a7509d`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyswarm2/crazyflie_interfaces/msg/VelocityWorld.msg` SHA256 `5dbdb6ebfae8df567690d7b875613e32aaacb30ee1d98a9176a54224561423b0`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyswarm2/crazyflie_interfaces/msg/Position.msg` SHA256 `d43f29a067bc6f172ea16a83b540937e6a2a1c3223ab38a79321e0ad3b590b17`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyswarm2/crazyflie_interfaces/msg/Status.msg` SHA256 `3bac2b83d7b94cbb2c7c55dc72b6bed3687fe3ce288d3f4089cd181c1289061a`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyswarm2/crazyflie_interfaces/msg/TrajectoryPolynomialPiece.msg` SHA256 `4bdbca272b9b7db1d162121b9e8926c4f34324199aca9e4287f6cc140cb3f9eb`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyswarm2/crazyflie_interfaces/msg/AttitudeSetpoint.msg` SHA256 `58c487381fbf2c962aa171f9ca770cd3e6fbac51b76e32cf0d7070b161588573`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyswarm2/crazyflie/package.xml` SHA256 `12412528042b281d39baca49c166684f4d38e095f9b8ac1790180ec1ce7bd384`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyswarm2/crazyflie/config/motion_capture.yaml` SHA256 `e0251a535af520dc51622dba87f9395fb64b8c908aa871e003845c3ef19f532c`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyswarm2/crazyflie/config/server.yaml` SHA256 `52bfea3869781c3d0d08ee0879699d7abff35b7949074d7202c95af71838762d`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyswarm2/crazyflie/launch/launch.py` SHA256 `dd54d880e5cb4d547a03ae14bf8758a15a76b36a60eedd6fa8282ae2754f7b8a`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyswarm2/crazyflie/scripts/crazyflie_server.py` SHA256 `e7788ed9dcfdd789200fcb4eeaa7d0c42cd2ef44d415d9c0a204689bbbd27e34`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_safety/package.xml` SHA256 `5b8ab2fdebd94ea53b8d829e8c3b1f201f1652a574949db26c1960374a3cdd77`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_safety/config/safety_m1_m2_ring.yaml` SHA256 `21136093209e0c0eb38d5e2454cf64fa7864a0fc42cc22ee85c5e78bdea5eacc`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_safety/include/crazyflie_safety/state_input.hpp` SHA256 `a3e7a8a9b6ab0354b66cecdb0f3e4a769c12420552ab3a6a60c539f83eb536e3`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_safety/include/crazyflie_safety/safety_monitor_core.hpp` SHA256 `b448a85e48618bb47f874b25e8786508392247a0c5669b25549c9d8a1fe5fb36`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_safety/include/crazyflie_safety/safety_monitor_node.hpp` SHA256 `1bdf236de1e958ff18251e5b7e376ac3ba879dd94b9c3dcf58b9df6cbc349548`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_safety/include/crazyflie_safety/safety_types.hpp` SHA256 `832d2729f33c64b2f7bcf4470c6d7d0ecd57b1d65da2199da5f90707466ab119`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_safety/src/safety_monitor_core.cpp` SHA256 `13388abdfc487e37a34199c613d05c2c336517bb3435662cde3a9b014ef457d9`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_safety/src/safety_monitor_node.cpp` SHA256 `7f9f73d62d4e69c01bf8819bbc9eb9fe0e20f9007c04e7073caee0a97b75be0d`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_safety/src/safety_monitor_main.cpp` SHA256 `73f268f3949fb17e8e177bbe1afdbe35a9aa57e9e574a1b9622d878ac773c292`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_startup/package.xml` SHA256 `eeedab729adb93c4a14cdb1d5e844706feef3310b38cbec8b439d2df3c6825d8`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_startup/config/startup.yaml` SHA256 `4e76012df8d7fd46d3aec40e148ecbb1adc486d0521f5d3f34b4272967456eaa`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_startup/include/crazyflie_startup/startup_node.hpp` SHA256 `58b81dd08c9b34177bbd94746c1403a0c5aaf0e52139ee1e97c8cbf06c23dd39`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_startup/include/crazyflie_startup/startup_types.hpp` SHA256 `9f5436ed52310242ed260361e3056cad9e8afb0e350efc7ba3c65b7670aa0a37`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_startup/include/crazyflie_startup/startup_fsm_core.hpp` SHA256 `242d56bb9b3adb9e0ee370b4352408bebb60d2c7381177e62114d37aca7e0ca5`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_startup/include/crazyflie_startup/crtp_state_input.hpp` SHA256 `016e7a4e5619f1ff316d9b843ad7bc113fce64aa135e5eecacb348ba972cbf8d`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_startup/src/startup_node.cpp` SHA256 `59f649828ba31473be12d9d300ad207692a8d4ff2e4e8756ca54a399937e059a`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_startup/src/startup_main.cpp` SHA256 `5ed54d67772858ddc56ad27d536c5e7e06fbf47570fbc80f938b79fadad6631b`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/crazyswarm2_ws/src/crazyflie_startup/src/startup_fsm_core.cpp` SHA256 `3b24b9e66a7c082224a291e70a950d32fb2c60cdc014f0e4054f8395fc038fa2`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/virtual_aideck/runtime/arena/provenance.json` SHA256 `35cc0cce6ceae0863133080a3299cf61c9427fd94953a7a226c056bf70919a68`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/virtual_aideck/runtime/arena/rover_adapter.py` SHA256 `aaf4d2f91451081e503ac616543739f369eece387e1dec333b8e9db720461c2c`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/virtual_aideck/runtime/arena/__init__.py` SHA256 `264ed417d0b4c2dfa8814b07271d4d66a004df0f5921d51f8be738cd5b04df60`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/virtual_aideck/runtime/arena/competition.py` SHA256 `ae0df671ec97438dd980322b3290f7d92e4fce82c6a6b7300ab1808f18db1688`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/virtual_aideck/runtime/arena/config.py` SHA256 `e677cd869e1ee7f3d79be2456152af3b0b3ac44f2cebc07efc12a2eceadb339e`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/virtual_aideck/runtime/arena/competition_layout.json` SHA256 `5829baf73447d6f7408cf6db5ebb6d79fdafe7861d6fe43630a8d394f926b924`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/virtual_aideck/runtime/arena/model_builder.py` SHA256 `14827aa73b7628b70dcdd41e0eac85591ab19f07dd96dbc4d95144928ba6b6eb`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/virtual_aideck/runtime/arena/competition_reference.json` SHA256 `d838f7c16b0e0e8f42d097b38e402de3393e671b85f251085068596053163e1e`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/virtual_aideck/runtime/arena/ownership.json` SHA256 `7eac808b35506e0508793a9276fd36042fcd1ec9755edf94b566507d956bb782`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/virtual_aideck/runtime/arena/vendor/sim_final/FINAL_FREEZE_MANIFEST.json` SHA256 `9b06f6aebf6c8970eaa0154bce7e44335ae43da131f41c78296b684455cd34fb`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/virtual_aideck/runtime/arena/vendor/sim_final/world.xml` SHA256 `42f99721550c676a9721f2479e416819fd01df3222e1832b3fef24e82360b295`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/virtual_aideck/runtime/arena/vendor/sim_final/config.json` SHA256 `4b3ae2c3b1e023686e2ff42bfd6ca2f9bf440030b2bddefe5e9f8e8f39c603db`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/virtual_aideck/runtime/arena/motion/__init__.py` SHA256 `e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/virtual_aideck/runtime/arena/motion/stadium.py` SHA256 `d58fbd4dea8d487b294258cd95cb83b210220958b96e38c9cd95fd87f9c27bfc`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/virtual_aideck/runtime/arena/motion/vehicle.py` SHA256 `94888a6c704bc22275b40f8be8a170dd4358dc845e405e5d83dad43b927250e9`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/virtual_aideck/runtime/arena/motion/paths.py` SHA256 `2a85405f457e9157c65b4e5c8905f22ee3e9373c9b17688f9138a5efa1e155f1`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/virtual_aideck/config/arena_mission1.json` SHA256 `063e3b8abd881576300c43cc159bed54717a113f32de74a93a879279c4d4dbaa`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/virtual_aideck/config/baseline.json` SHA256 `f2c99bb606b6821b02be69c14ab3a7f945eae59d56a1f6763927321231b8192b`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/virtual_aideck/config/arena_integrated_v2.json` SHA256 `6396fb35f7507fc6de0691fe9a46be35d9285ef20d513bee815bc4aa0df8b11b`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/virtual_aideck/config/arena_mission2.json` SHA256 `b3dfa7df617e93516703a644716f4871ca16aabf23a6b054c9063872bb18bdba`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/virtual_aideck/config/arena_mission3_straight.json` SHA256 `32545140a87b169c01f26645d1f5a8f757f0a87dcec8f3928cfb3c1599c893fc`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/virtual_aideck/config/arena_integrated_v3.json` SHA256 `b2ed9d7e37673cefd6441d9f36dce88dfe3a2ce93339983964b152dcc05de991`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/virtual_aideck/config/runtime.json` SHA256 `bca24b1daac3225522cc6f32874ff3d81d2c588dad9b07d8c0f9e632680656ea`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/virtual_aideck/config/legacy_camera.json` SHA256 `8d201cb20d15e42d73ae5dbc966675969b7ffc7438ee0b42e403dad30f4293b2`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/virtual_aideck/config/arena_mission3.json` SHA256 `111e72ab548148b2312e69698e3ceb4d26c44ea9c35a265540f432a0ae88b9b4`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/virtual_aideck/config/arena_integrated.json` SHA256 `f5e3c8a4a1504364d32031bf2299c86ffbab229dfaf84a17d1fe5209f4e5ada4`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/scripts/verify.sh` SHA256 `fa45c4512fd5b52d2049e33adad6a263303a175d79ac120bc1dcc4d6e78c2368`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/scripts/build_e2e.sh` SHA256 `7839ca77be8e0674f3ff56b5d7711e4685a83b24ef6d522dc34ce6df62758632`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/scripts/arena_v3.py` SHA256 `15da74f0847da7fa5f45a81c33d03c24b475a973eeff6dbd6f26d874b17e5d40`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/scripts/sdk_python_compat.py` SHA256 `c3f0326612517dde41cdec9c027930179056f4354778fbc407b7dfb5d39901b3`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/scripts/bootstrap_external.sh` SHA256 `d6bdda981d7a9c1471fef5e40d71bba9b00e7eb24017e6de47ea49a273d65b51`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/scripts/runtime_manager.py` SHA256 `3c5025e150c03c9e2172fa65af1c87ce8520923fbeee05561df524b9157581f7`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/scripts/install.sh` SHA256 `e890ada8b7b3812dbafe9a6ee7b737dc109fe11175d2092b8fa1c542064476c9`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/scripts/verify_native.py` SHA256 `79442d8b47b78c8ac3a83ee58c19e09d359db7cd28b6d3a2e5f7a2f7bc515efe`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/scripts/check_mission.py` SHA256 `6ed02c11702e317e9cac37815b1058c2072d943fa24a285145aa30942608f55e`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/scripts/smoke.py` SHA256 `01eeeb30203b755d9dfb540ce5c11b8637c4a88413fdb3b60417566ad9acff4b`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/scripts/check_source.py` SHA256 `2e687efc3157cf8dcefd5e0e3ad5a060f23714399f7da6e1b9edc0d25cff6e41`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/scripts/build_mission.sh` SHA256 `e86534d53a91c25c81392793468ca4c7aae7d86c62c568de825a680e5af58836`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/scripts/build_sdk.sh` SHA256 `a9779d453bed4fa41e4e1a8c50c4499460e5d70390308f22dc95890adba0fd38`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/scripts/build_a4.py` SHA256 `54ca09b31dd56b6f14347619da50b4e5638571a734ca9526e6ce15fa7156a636`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/scripts/build.sh` SHA256 `9a3d6a707c29f3a0bd08d188313171c9343e70e7062a96f8f9557d7515a5881b`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/scripts/setup_host.py` SHA256 `f72e1756c33bc0114dfbed56beeadf681196eed344d4756e67c6a47e51231f69`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/scripts/check_competition_perception.py` SHA256 `d700e66e6740c72a6b7ed285888aa727f8c0867550989d415bbc92360935bd69`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/scripts/check_arena_v3_markers.py` SHA256 `43862cda083dd797516b4bcb9968ca3b3929bcce6a5c14b8be85e7f0ca992663`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/scripts/verify_release.py` SHA256 `97b3bf46da27e88bda583606aa1b8088bd90d446040611fb0225824a5a419632`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/scripts/runtime_ros_probe.py` SHA256 `e5ac2ae2355931984e7b65816c13748a1e1ddde592b1e6e85cff955c03fa6fac`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/scripts/preflight.py` SHA256 `6e55f1dee37735143300262fc98c4151247105eb93f02155bbbac79c50d28b9f`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/scripts/bootstrap_external.py` SHA256 `68a412c8906a8a4560155952d2e4b3a6815d1451d58ff8361d1ecde08d625d98`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/console.c` SHA256 `209f2e64246c709c798ad36dafb9dacc523d6764b25e79955f0b7400d142a376`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/planner.c` SHA256 `3a9e4ac422c6e6119caece6c0418ceb7505c0d83751a3ab9fc037833df659c41`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/pptraj.c` SHA256 `e42a3f994d83aadac2871e1945965da008ea8316bdc3cbfe5a90cc6b38c9f54f`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/static_mem.c` SHA256 `20520792071ad4623ef6c62c66c8adf0d26a74dd66db67567c81bdb5d36e5b5c`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/sysload.c` SHA256 `b3ebcab4744c52ea2e17aa710eb9eccee363faa3b14dc2417fffbff02de7c5a6`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/system.c` SHA256 `f606034083e248083281f68c230755f26070eedc9a6e0e701abcc4b1ec2e59ed`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/param_logic.c` SHA256 `eff359c07b2ff4c793699eeecf4049f7c74c88a1b76d4bb1e0fd83a813ccb1fd`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/kalman_supervisor.c` SHA256 `a4383a922753ca96168c1da682711689206f751c9ef4a0dd18412baf2305ea21`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/crtp_commander_rpyt.c` SHA256 `324f42bb5e8f41b734c373501359af62278fc33f4adf838025b8f778948cd91c`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/crtp_commander_high_level.c` SHA256 `1ffa7ead419d4670ec1e381bba54a84e8323607fa70e919242d0a3e07133d954`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/crtp_commander.c` SHA256 `89da73f21b91e881ee31c7b2c2d9724e889921b20179d88795f851360a5fc4f8`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/range.c` SHA256 `04cf1b3bb9628482b9db2e376f4795e76bbeda55d1d6913c4df275b95f428ded`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/log.c` SHA256 `fb456e77d1d033e6e956aa0bff5405d727ea9ee350112fe71f1dfa58fe66fa7f`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/param_task.c` SHA256 `11e1f3cda5aad1cff70e68c74236fdfa8259fc87eff82c3a51d467659da042ff`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/power_distribution_sitl.c` SHA256 `7655aab84e85809bdda568b425953c074db8d7953a33f35ff48e78073bd6f0a2`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/crtp_commander_generic.c` SHA256 `bb899ca972c8954cb32db71026f7178d50eb4b0f12ced14eb789c23d539858d5`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/sensfusion6.c` SHA256 `243f2c2af8d5376e623e6d7577906ca7c17e1c5e495c3dbce7441371425fb6f0`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/axis3fSubSampler.c` SHA256 `17648b8db3da900722f5f178e051f0fa937d3b89eaafad376ee003e5ac04d2ce`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/comm.c` SHA256 `150813900be95539af21aebeefdf3cb9fd2f3c99d38b8e063346434dd1bd5f3a`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/stabilizer.c` SHA256 `c35f7377823562bcfb91eaa89fb63a33ce93a2b4f0879a63f063b9421baf7028`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/supervisor_state_machine.c` SHA256 `614edef8d1f0f96535e100d156895670fcaf7a377f873cd211c1abd9b8340065`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/supervisor.c` SHA256 `fea4cebd6d4218d3ba593431da60bbc99788f6106728fc9aba6e7673c4bfdd86`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/commander.c` SHA256 `810e71e8d75a8289700bdd9b4ccf697388271e21371dff77caf393f73ac64b28`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/crtp_localization_service.c` SHA256 `f86f37eb5bf0cb7395461a792eaad4ac93b2b96766c5474af989a6eab1bc2bcd`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/worker.c` SHA256 `5161f160aef6839f825eb9b7086c1179bc31ab896a9996a5e9a3cba365daec5f`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/peer_localization.c` SHA256 `a03db795ca98c5a22cab2c236476517dd0964e2309df919534b6c352d09d01a1`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/queuemonitor.c` SHA256 `488a5ee87cda28bcc9ad8d76638b1e7634f833bd5c74f08eda920bf110cf3d1b`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/crtp_mem.c` SHA256 `caac4771bb3e11064b8d2168c14bbbb9a9a1b988077a6883d0239736c0e9228f`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/msp.c` SHA256 `2a9c753324e817eceacd9024780466c38e83551d211aa6ad82f02997a6bbafe6`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/crtp.c` SHA256 `8f9ce9299fdb67ef1c1c36d4208b109682da1d0c9550eec703c265bb76c07433`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/pptraj_compressed.c` SHA256 `98535af2d140e25fa108bb95b25754b36da0ff196a7976a703d5664f6832d7cc`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/eventtrigger.c` SHA256 `2f7e9285de9f02be61207ab0bc1797679bdabc4b0d03e48b390eb6b3af848988`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/crtpservice.c` SHA256 `cae394ddf4fdbea0dc76d2f73e2c6e743537c72bf14be7b83ea78938433492db`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/mem.c` SHA256 `ec41064998558c06f0ea1a216571b4754da0edaf7fa942dbb6af140c687818fd`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/app_channel.c` SHA256 `86d9d4310193f93b9cf90bb5d0df5b6bc269a15259677b875e4efa1edc0497bc`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/platformservice.c` SHA256 `caf7ac858f91f138759ed94450e3b33d6aa894077cda87626af6da0ca7688dc9`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/kalman_core/mm_sweep_angles.c` SHA256 `4f4bee80b8710ba493948cfc8ed10ae0d4329880445b70da5d552839b3df5f43`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/kalman_core/kalman_core.c` SHA256 `a7e770f4433e9e44222049d1afa4d8e1d1bb7d6892b4015755e1f354b95edc83`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/kalman_core/mm_position.c` SHA256 `5a6bce568b50aab9086b4c7302e43f131371e96f3cabbef384499d9452168e13`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/kalman_core/mm_tof.c` SHA256 `292b0c1601e734e3eeabed4693ec96bf46e2fd2cf4d396da09145d05627c9e49`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/kalman_core/mm_distance.c` SHA256 `593be5e5b249e966b2c8bb650b29a238010cabda029bfd6e8fdc5d9d305c0373`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/kalman_core/mm_flow.c` SHA256 `0a3a9e92245318d55def8b696b514231f87871bf41658ffa6c8f9f8f8568c83c`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/kalman_core/mm_absolute_height.c` SHA256 `fc946fd44d446d6bdb68afd39f4f1a3c43623e3a119aa5b28127e3ffe8dc7db4`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/kalman_core/mm_pose.c` SHA256 `7832d7aa904d8ded4c458b8776fc8ade5935f8621d4e7d845269a15144b9bd3e`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/kalman_core/mm_yaw_error.c` SHA256 `dadf72169ea639e01f88ddb64be1dd4c60b26e9e3e7a55f53f6e24d898dbbdc0`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/kalman_core/tof_surface_model.c` SHA256 `8d2dc39375cb2b671e6e751203950674673b585268e8b892f0ab667be687c4ad`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/kalman_core/mm_tdoa.c` SHA256 `e7ecfa9559fbdbbda3d2fb0014d56856e6f25019166d49af5541d4bd78e3f0ad`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/controller/controller_brescianini.c` SHA256 `defbac227e731dc720ef59a02c8a1ecf328b493d11d70eee63d00b1682bb45fe`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/controller/position_controller_pid.c` SHA256 `78282a4e1c06b6f0c442dd6a33e6d8b7c1a70007b8710519fb66ba8ded0edf01`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/controller/controller.c` SHA256 `fcbde3b54595ec57f00c9894677722fc9b11576687fd993bdd9fcfdb407aecf3`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/controller/controller_pid.c` SHA256 `b93cf8209aef4b51de66b5b2a4c237d6688a3c50fa4a05942b26d7dfc8d460aa`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/controller/position_controller_indi.c` SHA256 `8112f41acb8a17f0798bf5c053362e01b1d163a7004cb802c349663556cdb5ed`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/controller/controller_indi.c` SHA256 `d753932e81281af2975655d2dbbe217dcad05bcc71052f4bcb485fa30c56d64d`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/controller/attitude_pid_controller.c` SHA256 `a8482047e8c87fefe304b790b1538a4b06fe2519f2bb7e4ba2b1ab7741382998`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/controller/controller_mellinger.c` SHA256 `8312512c6990180509151469cf313b3cfcea68b13288b2454c48a4da979e0b5a`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/outlierfilter/outlierFilterTdoa.c` SHA256 `a794f70ad4b32ba3cae746a1437786e21b7cf22ee2c757a7dd779b18c552fa69`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/outlierfilter/outlierFilterTdoaSteps.c` SHA256 `32e11d242fde375965224e92d26def24d18c8d2391971e58d4bc0c38082fc43b`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/outlierfilter/outlierFilterLighthouse.c` SHA256 `8f3a4637cec4e05e55952d9da29889a89929a0ff264fc0cb8541253709722b61`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/estimator/position_estimator_altitude.c` SHA256 `0476e78034e6c775ebdd8926e15e18516c31b67121c75cb4b138e09bd8edc4d2`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/estimator/estimator_kalman.c` SHA256 `4e8a11562a5e0900a7e4847c8129d2277a010b27b700323fe36a606dd89f0b14`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/estimator/estimator_ukf.c` SHA256 `be54292bb9ede8caeafbeb9f68de1b4690be6c820999fa652df926bb72e72adf`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/estimator/estimator.c` SHA256 `ff19a3f8df1b71ed83d400446a200bc36f571ddfa3d7764ff47fda848728de12`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/src/estimator/estimator_complementary.c` SHA256 `2928ffcb2697d5472372f41c6d1094558280ecebc38c3b4b1151d6c96eb04945`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/sysload.h` SHA256 `efbfb297bef889ad8d9acd11b63e373b29bea7f82cba0810f1ab5fdbfe4059b4`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/pptraj_compressed.h` SHA256 `50923df6de99aa85b1a456c4fbf6e0a878d44f8465ced575781ec37780843a8e`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/param.h` SHA256 `af0487f46b8a69d2dd5dd1bbd8fb694f7bf39539026e3c8d2a9ce2c675b5e4e5`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/info.h` SHA256 `32ea2760e3c1bd8f75f872d733bc2cbbb5efdb11e2c6a6507d0c0f53315d81dd`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/pptraj.h` SHA256 `01eb0a9f6d6867e048365c2ca8944fca9ec49e614e9f514cbbcb5d4ebd3538ae`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/crtp_mem.h` SHA256 `c34e506f137d6a15d3dcf5159cd186ef70f707718b9cb721e2a8d294b2ddd3b1`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/crtp_localization_service.h` SHA256 `9bfb9b4fac454d42955156fbdec5ddcae7836f414b107a013cf2f2c895010136`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/worker.h` SHA256 `6f3b80578ddec18361c83ab95137aa0088c4a983ecb4646ed49807e254941e8c`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/planner.h` SHA256 `65b89cd71343ed0327e8cf5eaea1e4e347b79e4f97795ac4f442abdb74749641`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/system.h` SHA256 `f7e67bebe807ab818438c552c5c3b649789d4f87f0ae364c84176b305162e40f`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/msp.h` SHA256 `1f07bf646167c4e0f22881f7e284036d60cee787ede1d3b7c14c1233c38d39ca`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/crtpservice.h` SHA256 `8b559308c3cc27d1a9821250469c66229e852e3e46066905efc8a1cefc9804cc`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/queuemonitor.h` SHA256 `42050bb7b0eb5bd4d44a4adb41a0bca56da18b81fe69ac593a975f454203c4e1`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/static_mem.h` SHA256 `c5a215bbbbd4b97ba4332988521a936e475269e04e1e1eda0d5193af8cdf712b`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/crtp.h` SHA256 `7ac2cc792b2014864d3326f4998137eb759f90102d928734c1d71dec69c39563`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/vcp_esc_passthrough.h` SHA256 `7322547fee115fedf4148d46dfbee7ee8a8ad4402433805f868b21548dad4c60`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/stabilizer.h` SHA256 `5199005f599d5f050c42271efbae4f40256e39be6822cd9e04765c6ded168cd5`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/power_distribution.h` SHA256 `04d787ab05dde4982cc4fc3fee8a5eb0d284ba508797cea317729504631bdb45`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/quatcompress.h` SHA256 `ca3a0cd545b697bae48d486303269b584b0fca183b9741da72a8050e529ed4c5`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/kalman_supervisor.h` SHA256 `df77dc05ed1da9ae371c94d9ab031b7f4f2867333a4bbb80dd47aad22ca81072`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/supervisor_state_machine.h` SHA256 `a8b79c37c794c9af397e3a3df4b2fa0a8237b98207a0e6ec1f6eca3b3e61848e`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/crtp_commander.h` SHA256 `fb333c0b7986e72ab373ccff3296d266fbaf8ad25c75e45cf6da2994ddaf8ae7`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/peer_localization.h` SHA256 `f496e59cad1a0e483d37b1678f966e1456cfef63349f9f8690ec1f10ab24d585`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/platformservice.h` SHA256 `7c6c574ce4dba7a66c9a617efa27c1fd14e0a212371ea62c7c13267fa7d99bde`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/comm.h` SHA256 `23934552fa56dc9d3082079dfc77444c0ee06312714d58a19a89597d6cf6c372`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/app.h` SHA256 `a5e1055900f34bc10396f5329e9f081faabf0cf6db2ced4cb33a07e16c6cf897`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/commander.h` SHA256 `0e5ddb8766c2c8c0552a036f42d63b90bd58f4f07767eedfe25dbfcc47d9e776`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/health.h` SHA256 `2eae6a5e6243404f1d8d40fe38c55e431bc1386fab5ff34860a8f5507b892bf2`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/console.h` SHA256 `11f994365f7e1f16c2a4b4a66688f1f07b2917a0f1040264e93d56e2c9148837`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/sensfusion6.h` SHA256 `2d28321325f777fd206ed6d1ab6d9422940715becde77b95f7dd14547d963aee`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/param_task.h` SHA256 `a45513b41c8747946c2b329b16eb4f5824f2dc7e6b145b0c53ec232554243ecc`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/log.h` SHA256 `19206d9452a2bd0bb7bc3503ddeb38c317038ec356360a92c8003922790037e5`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/crtp_commander_high_level.h` SHA256 `89fcaddabf79cfea73da56d80ea189da762847e28a413b77759868410d0f307b`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/axis3fSubSampler.h` SHA256 `0d6b5896305fa52fd2a088aa9bdc2131584f8dbde4a4861e23d0385b286fe7ed`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/collision_avoidance.h` SHA256 `cb1d4ce94d26e8328943715ee9f2f94f23b0fc1a7e07f863c23b8360f13043e3`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/supervisor.h` SHA256 `c35a3398582b17131a0b40e04016ca7e612995d6f003706d51a93a5d2a2863e6`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/param_logic.h` SHA256 `4b50a5a1f62ad5cd8969c4e1fae5f0023b6dda82e970e4d040f098281acbf332`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/range.h` SHA256 `db643f5d69eaaf9e58e7d6559ebc925e49827bbf2c063006a33376af7de38619`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/eventtrigger.h` SHA256 `75fb6243eb5204d29a6651d4f8be654105d2b8aff45a504fd839c6807a32044b`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/mem.h` SHA256 `e8aa62c92cb7db0ed6066076e8ebe5c79ab5b06843dbbf18560bfeac44e07249`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/app_channel.h` SHA256 `6dfc204d220e034ff25398dd586dd6565b9f6d96086bfed364e506a99e452bfe`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/math3d.h` SHA256 `67679dbd83e10bba89d58384fcd309b5c3edc99314a89495aeb86c5e9e12de16`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/stabilizer_types.h` SHA256 `dce651eacdb212c50f191de37a0f38841a7dd70a71a27464cf1987bb2bea4543`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/kalman_core/mm_tdoa.h` SHA256 `85bebec23dd0b98bda45575c2d07eb4a54ece05fb006ad08980299cb780f72f7`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/kalman_core/mm_absolute_height.h` SHA256 `6268cce701024f1afe69b9949814a1cbd3bea1dc35da0e5aa55661438633feb2`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/kalman_core/mm_pose.h` SHA256 `cb4a759df01ba4c9656039560dcc7de876ab5680855f35c752e586b582fb29e4`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/kalman_core/mm_distance.h` SHA256 `4d241146c7ca8191335e803228351183bb5d4782bee90d058f291cf2556ba0ff`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/kalman_core/mm_distance_robust.h` SHA256 `e5e174518a4cb212f5a7e22d4983b9a4043c4f196dc79e5410310c49dd10c894`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/kalman_core/mm_tdoa_robust.h` SHA256 `66dbfa04d1fb81f30d86556b3ef5529aed4587bef78c97b158bf564eac7f3a22`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/kalman_core/tof_surface_model.h` SHA256 `e2223877c49d3de877f8ebfe8518626bb22ff1462988eacebe74b7bdb9dd8887`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/kalman_core/mm_flow.h` SHA256 `f05b361a988640292f3781ea90fda692d6e9ec3e704e3f3e91b9cd57a2de7d05`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/kalman_core/mm_yaw_error.h` SHA256 `a2aff2b6924d27361dcfb8a76b545d8f683a801f52cbeb8dada8f58710ccf746`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/kalman_core/mm_position.h` SHA256 `ea684a5d92fb545ee0e5814ccab0d84ff9db0f9ff8aa3e0f9a57603eb05fc43f`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/kalman_core/mm_sweep_angles.h` SHA256 `ce2f56bacdf02316cd4d1c9d839eb9b38553eb798fd6cc6f7f5ac59b05fa334b`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/kalman_core/mm_tof.h` SHA256 `2d3af6ad30dee4d83f096000571f0c4063708e5ff68c7ff79b1baf9d129caced`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/kalman_core/kalman_core.h` SHA256 `aad7e3ec7a039e4b213109a3f044dbe7fab767d12af465862f17bfbc5627dc9e`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/controller/attitude_controller.h` SHA256 `ab10a71e40ee7c6643a30349056f16385cbd5dd87b6aaefce267a95456cec68a`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/controller/controller.h` SHA256 `2e2c75f4e3c0578d8620cf41ba803d19f60e9b85c0f92d742a4f1ced985a86b4`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/controller/controller_indi.h` SHA256 `ba8ca9ee32079325ba607a3b77c2f5a51b24a735fad466b62792f76ac2292bf6`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/controller/controller_brescianini.h` SHA256 `65ff6fed1bf2d7f9064893eff6415c7bacb9b5ccbf5096f6a98869ecc67d909b`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/controller/controller_pid.h` SHA256 `5f81bd692de7d0e58f4da651b91b0aa082dd60efd564feb50f8f0e2b7c810e0f`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/controller/controller_mellinger.h` SHA256 `9d01608fef88a29af19e0e28013545e6ca97db866aa1cba0e712a032e4e79fc8`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/controller/position_controller_indi.h` SHA256 `346d6608c22d8519e0f2f10e61aac17b3c3ba2655b423ba70f9d70f00d2077e6`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/controller/position_controller.h` SHA256 `9e69cd87c4013a91105d12bfe2dd39a010f0588c63a4cd5d3a4fb51ae4ad768d`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/outlierfilter/outlierFilterTdoaSteps.h` SHA256 `245edd3d6f93b22913a99bfefdf06d23dc3ca4297ea248407a1955f65c3a33da`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/outlierfilter/outlierFilterLighthouse.h` SHA256 `07466c1830d8ee4cdd61100bbf88abce0c577161762bc04d963b3fe1fb74e285`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/outlierfilter/outlierFilterTdoa.h` SHA256 `1245e429f6fe2d43a770c36494db2a57c55d4b89314ea3022292c7daeb2d78de`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/estimator/estimator_kalman.h` SHA256 `5cc5f1397609f56cb4189402373d57fde615f3d1fda0b5d5f0b4a7958b65bf8d`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/estimator/estimator.h` SHA256 `01f75dba94116c0d6a629451ef34fe1376eb0a029fa5565c1f7366b5dbe5ce7f`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/estimator/position_estimator.h` SHA256 `345bb2fae06b7eeaba6dead70d810b02243111a1c4c37f7aa11ebb905b0070ba`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/estimator/estimator_complementary.h` SHA256 `f450c4a623bd90be49b71c6b0888a4c97ed4d3c39c4403ef2ad27a85692f1075`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/release/firmware_a4_v3/src/modules/interface/estimator/estimator_ukf.h` SHA256 `0d88b44d78b9645661cea959d633c85bf63740f094d701c20336da0e291c1e68`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/README.md` SHA256 `2c601a22c2ee72321a817b8733e36c07bf5a5278cc0b60b0fa2405996e632a69`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/PROJECT_DETAILED_ANALYSIS_KO.md` SHA256 `da87d3e279443fc070efaabaa8d35b7e45c45eb63207fc978307af528b33f517`
- `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/HANDOFF_UBUNTU22_04_KO.md` SHA256 `8029734aefcc632b04c296570aaa4c4428e8af44a30f8f7ec6a0a6b82044021c`
- `$WORKSPACE/Drone/NanoCockpit_160x160_CH6_9Trials_20261114-194546.zip` SHA256 `af54e83b75e79d1e38e12f28c2e57c7a0c93b38eaa08c5cec18d99da846a45fd`
- `$WORKSPACE/Drone/NanoCockpit_USB_Extension_B_PASS_20261114.zip` SHA256 `30258d82a16c69b0d9498fb943f59274955d816c1be26c6a81bc616421c04a66`

## 추가 코드 대조 결과

CODE_VERIFIED: `crazyswarm2_ws/src/dynamic_drone_m3_guidance/src/core.cpp:73`의 설정 검증은 max_horizontal_speed_mps>0.8을 거부한다. 같은 파일 `_slew`의288~291행은 phase speed_limit와 전역 max_horizontal_speed_mps의 최솟값으로 벡터 norm을 제한한다. 따라서 기존 core의 관련 slew 경로는 단순 Config 숫자만1.0 이상으로 바꾸는 방법으로 전환할 수 없다. 모든 terminal 특수경로의 최종 출력은 별도 동적 검증이 필요하지만, 후방 추격의 현재 제한 문제를 단순 튜닝 이슈로 취급해서는 안 된다.

CODE_VERIFIED: frozen A4 `src/modules/src/supervisor.c:59`와60은 commander WDT warning500ms, shutdown2000ms를 정의하고331~335행에서 setpointAge로 판정한다. warning 처리의430~436행은 XY를 disable하고 roll/pitch를0으로, yaw rate를0으로 바꾸며, stop 처리441~442행은 nullSetpoint로 모터를 멈춘다. 이는 제어된 지상착륙 보증이 아니다. high-level commander가 setpoint를 계속 생성하는 경우 링크 손실과 setpointAge는 다른 사건이다. 탑재 firmware 일치성과 실제 조합 동작은 UNKNOWN이다.

CODE_VERIFIED: frozen launch의 `crazyflies_sitl_a4_frozen.yaml:27` 이후 crtp_motion은20Hz의 kalman.statePX/PY/PZ와gyro, crtp_attitude는20Hz의quaternion/EKFz/ToF, accel은20Hz로 설정된다. 이름PX/PY/PZ를 world position x/y/z라고 가정하지 않는다. StateAssembler는 해당 첫3값을 velocity_body로 취급한다. 현재 경로를 새 world waypoint follower의 완전한 position source로 단정할 수 없으며 실기체용 ingress에는명시적stateEstimate position/velocity 계약이 필요하다.

CODE_VERIFIED: `crazyflie_autonomy/src/crtp_router_state_input.cpp:30` 이후는24bit timestamp 중복/역행을 거부하여 source freshness 재갱신을 막는다. 이것은 좋은 재사용 자산이지만 capture-time history interpolation 구현과 동일하지 않다.
