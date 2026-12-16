# 실기체 자율비행 시스템 최종 권고

2026-11-15 · 본 문서는 설계 제안이다. 기존 프로그램·설정·펌웨어를 수정하지 않았고 ARM·모터·flash·실제 비행·시뮬레이터 실행을 하지 않았다. CODE_VERIFIED 는 현재 소스의 구현, MEASURED 는 제공한 계측 자료, SIMULATED 는 저장된 시뮬레이션 결과, ORGANIZER_CONFIRMED 는 제공 안내, PROPOSED/ASSUMPTION 은 신규 설계/가정, UNKNOWN/TO_BE_MEASURED 는 미확인/측정 필요를 뜻한다.

## 1 결론과 적용 조건

**PROPOSED: 연속 Radio 상태 기반 Trajectory 추종에 경량 Landmark Map 과 불확실성 기반 단계 진입 조건을 결합한 제한적 Hybrid 를 추천한다.** 영상이 도착할 때만 상대 위치·환경·목표를 보정하고, 영상 처리 주기가 제어 명령 주기를 직접 결정하지 않게 한다. 영상이 없을 때도 안전한 구간은 진행하되, 경로·상태·시간 오차와 제동거리가 사전 검증한 free-space 안에 있는 동안에만 허용한다.

이것은 모든 상황에서 비동기 영상으로 안정 비행할 수 있다는 결론이 아니다. 정확한 capture time 을 모르면 현재 Radio 상태를 붙이는 것으로 해결되지 않는다. Radio 만으로 XY/yaw drift 가 없어지지도 않는다. M2/Gate 의 통과 자격과 M3 착륙 자격은 기본 경로 추종과 별개로 엄격하게 평가한다. M3 1m/s 는 현재 설정의 속도 제한을 넘어설 수 있어 **물리적 feasibility 가 확인되기 전 성공 가능성은 UNKNOWN**이다.

## 2 중요한 문제 10 개

| 순위 | 확인된 사실과 위험 | 권고 |
|---|---|---|
|1|MEASURED 원거리영상 평균 5.29333FPS 시행·최대미수신 3.364609915s | 평균 FPS 가아닌 stage 별최대 age/errorbudget |
|2|MEASURED Host 조립시각만있고 capture 시각없음 |capturemetadata·clockmapping 또는시간구간불확실성 |
|3|MEASURED B Radio 는블록별약 5Hz;고속제어동시검증아님 |source-state 이력과 rate/load 계측 |
|4|CODE_VERIFIED 기존 perception 은 frame-associatedego·324×244 보정 |실기체 adapter·160K,D·timeassociation 분리 |
|5|ORGANIZER_CONFIRMED 21×20cm 제작외형;blackcode 변 UNKNOWN |실측정사각코드크기로 PnP;현재 simscale 정정필요 |
|6|CODE_VERIFIED M3 FAR .8,NEAR .3m/s 등과 nominalrover .2m/s |1m/s 추종속도·가속·요격 feasibility 를먼저검증 |
|7|CODE_VERIFIED marker .6m/pad .285m·고정 transform |실제 marker70~100cm 계획·pad/mast 기하측정 |
|8|CODE_VERIFIED M3 hold 억제·camera 비필수·plannedFOVloss |stage 별관측/relative-motion 자격과 safeexit |
|9|SIMULATED COMPLETE/disarm 과동시에 pass_e2e=false |종료기능과 safetyqualification 구분·원인추가분석 |
|10|UNKNOWN Wi-Fi 허용장비·현장 geometry·drift/brakingbound |운영확인과 immutableconfig 검증;미확정필수값이면거부 |

근거: [01 현재 시스템 감사](01_CURRENT_SYSTEM_AUDIT.md), [02 통신 분석](02_HARDWARE_COMMUNICATION_ANALYSIS.md). 최초 9 회는총 675 초,각 75 초다. 거리군별시행평균의평균은 near47.14667,mid43.88,far23.90667FPS 다. B 는 3717/75=49.56FPS 지만최대미수신 0.612018722s 다. 이값은수신통계이지 capturelatency 나비행성공률이아니다.

## 3 대안과 선택 이유

A NominalTrajectory+VisualCorrection 은가장단순하고기존 router 재사용이쉽다. 하지만 drift 와환경오차를누적하면 waypoint 안전성을잃는다.
B Landmark/LocalMap 은재관측·경로변경을설명하기좋으나 ego/map 오차상관관계와관측실패시자격관리가필요하다. 전체 SLAM 은필수아니다.
C Belief-drivenNavigation 은불확실성에따른행동선택이가능하나 fullPOMDP/MPC 는측정·모델·튜닝부담이높다.
D 제한 Hybrid 는 A 의연속 motion,B 의작은 map,C 의단순 guard 를결합한다. 세가지문제를모두가볍게다루되 fullSLAM/POMDP/IMM 은기본안에서제외한다.

[03 비교표](03_ARCHITECTURE_ALTERNATIVES.md)는가중치와평점을명시한다. 점수는설계자의판단이며 M1/M2/M3 실험성공확률이아니다. D 도시간계약·module 경계·covariance 오류가늘어나는단점이있다. 그래서 A+guard 부터개발하고 map/intercept 를순차추가한다. 시간 bound 를확보하지못하면정지관측중심으로축소하며 D 를무조건고수하지않는다.

## 4 최종 ROS 2 구조와 데이터 흐름

아래노드/메시지는 PROPOSED 이며현재구현완료상태가아니다. 실제센서와 SITL 은동일계약의별도 adapter 를구현한다.

```mermaid
flowchart TD
 CF[Crazyflie EKF and onboard controllers] <-->|Crazyradio state and command| Radio[radio_bridge]
 AI[AI deck GAP8 ESP32] -->|Wi-Fi images plus minimal metadata| Cam[camera_ingress]
 Radio --> History[state_history and time_authority]
 Cam --> Join[time_association]
 History --> Join
 Join --> Vision[marker obstacle gate perception]
 Vision --> Map[landmark_map and target_tracker]
 History --> Nav[navigation_state]
 Map --> Nav
 Config[immutable scenario_registry] --> Manager[mission_manager]
 Config --> Map
 Manager --> Tasks[M1 M2 Gate M3 task guidance]
 Nav --> Tasks
 Tasks --> Goals[navigation_goal]
 Goals --> Traj[trajectory_manager]
 Nav --> Traj
 Traj --> Router[command_router exclusive writer]
 Router --> Radio
 Nav --> Safe[safety_supervisor]
 Vision --> Safe
 History --> Safe
 Manager --> Safe
 Safe -->|priority override and qualification| Router
 Safe --> Manager
 Cam --> Display[evaluation display and evidence recorder]
 Radio --> Display
 Manager --> Display
```

Radio 수신기는 source timestamp 와 Host 도착시각을 분리한다. Wi-Fi 는 영상과 최소 metadata 를 전달하고 완전한 Ego-state 는 필수로 두지 않는다. 연속적인 odom 과 지도 보정을 분리하여 시각 보정으로 현재 위치나 경로가 갑자기 이동하지 않도록 한다. 영상은 과거 상태와 결합한 후 현재까지 재전파한다. 영상 도착 이벤트가 제어 발행 주기를 결정하지 않는다.

## 5 Radio 상태와 영상의 시간 결합

Ring buffer 만으로 capture time 을 복원할 수 없다. GAP8·STM32·Host 의 서로 다른 clock domain 을 단순 비교하지 않는다. 장기 권고는 capture tick, 32bit 이상 sequence, session, exposure 의미와 clock offset/drift 추정이다. 편도 전송지연 변화와 offset 을 분리하려면 양방향 교환이나 공유 기준이 필요하다.

초기에는 정지·낮은 yaw rate 에서 관측하고 측정된 delay 상한을 사용한다. 시간 오차 δt 는 위치 오차 vδt, 원거리 bearing 의 횡오차는 작은 각 근사에서 rωδt 를 유발한다. 허용 오차 상한이 없는 영상은 M2·Gate·terminal 진입 자격에 사용하지 않는다. 최신 도착 영상도 촬영은 오래됐을 수 있다. 8bit ID 만으로 wrap·reset·대규모 누락·순서 역전을 유일하게 복원할 수 없다. 구체적 계약은 [04](04_PERCEPTION_LOCALIZATION_DESIGN.md)에 있다.

## 6 M1 최종 권고

PROPOSED: Radio 상태로 nominal 탐색 영역까지 이동하고 expected ID 를 발견하면 ID/bearing → 시간 결합된 PnP → Landmark 보정 → standoff 접근으로 진행한다. 작은 마커는 검출과 bearing 만 쓴다. 실제 추정 위치와 불확실성으로 목표 완료를 판정하며, 명령한 상대 이동량을 실제 위치처럼 누적하지 않는다. ID 와 방문 순서는 Config 로 관리하고 task transaction 으로 중복 완료를 방지한다.

영상 없는 이동은 `L + d_stop + E_pose + E_map < free corridor`인 범위까지다. 관측이 불충분하면 안전 staging 에서 재탐색한다. 복귀 경로도 검증 가능한 경우에만 이전 마커로 돌아간다. [05](05_M1_REDESIGN.md).

## 7 M2 최종 권고

PROPOSED: waypoint 로 staging 에 접근하고 Ring/Pillar/Wall plugin 이 관측과 기하를 제공한다. 공통 장애물 transaction 은 ALIGN/PRECHECK/PASSAGE/CLEARANCE_CONFIRM 을 관리한다. 160 mono 영상에 색상 조건이나 324 pixel 상수를 직접 적용하지 않는다. 원형 기둥을 기존 block gap 과 동일하게 취급하지 않는다.

개구부를 rotor swept envelope 와 추정오차만큼 침식하고 통과 후 제동 공간도 확보한다. 오래된 관측으로 새 통과를 시작하지 않는다. 이미 commit 한 통과는 그 자리 정지와 출구 이동의 위험을 비교해 사전 검증된 대안을 사용한다. 1 초·2 초의 시험값은 공통 안전 임계값이 아니다. [06](06_M2_REDESIGN.md).

## 8 Gate 와 미션 전환 최종 권고

PROPOSED: 문과 네모 링을 공통 opening polygon 으로 표현하되 하단 바·바닥·normal·depth 를 구분한다. Gate 는 독립 Child 로 관리하고 개수와 순서를 Config 에서 바꾼다. 과제 완료, Gate 준비, 기체 전체 통과, 출구 도달, 다음 Child 초기화와 owner 확정은 별도 사건이다.

다음 Child 의 prepare, 이전 Child 의 quiesce, Router generation commit, 새 setpoint 확인으로 전환한다. 그 사이에도 검증된 neutral trajectory 를 유지한다. 예전 generation 의 늦은 명령은 거부한다. 영상에서 사라졌다는 이유만으로 Gate 완료를 선언하지 않는다. [07](07_GATE_AND_TRANSITION_DESIGN.md).

## 9 M3 최종 권고와 불가능 조건

PROPOSED: 실제 기체의 지속속도·가감속·회전 성능과 로버 경로부터 측정한다. 단순 후방 추격에는 v_drone > v_rover 가 필요하다. 현재 제한이 최종 world speed 라면 1m/s 로버 추격은 성립하지 않는다. 알려진 경로의 안전한 선행 대기와 예측 요격을 비교하고, 곡선 가속·남은 시간·퇴로 조건을 만족할 때만 시도한다.

추정은 가변 dt CV Kalman 과 innovation gate 로 시작한다. CA/EKF/IMM 은 관측자료가 필요성을 보인 뒤 추가한다. FAR 는 제한 예측, NEAR 는 상대속도 동기화, terminal 은 착륙 지원면·접촉·이탈 가능성을 요구한다. 마커 높이와 pad 높이, 차체 외형과 착륙 지원면은 각각 측정한다.

| NO_GO 조건 | 의미 |
|---|---|
| 기체의 지속속도·가속이 부족 | 추격 또는 요격 시간창이 없음 |
| 시간·위치 오차가 pad 여유 초과 | 현재 표적 위치를 신뢰할 수 없음 |
| 지원면 부족 또는 rotor·mast 간섭 | 외형 크기만으로 착륙 안전성 확보 불가 |
| 시야 이탈 후 하강 전체의 오차를 제한할 수 없음 | 계획된 영상 손실도 착륙 자격이 아님 |
| 지지 접촉 증거 없이 DISARM 요구 | 추락과 정상 완료를 구분할 수 없음 |

이 조건에서는 아키텍처 복잡화로 성공을 보장할 수 없다. [08](08_M3_REDESIGN.md).

## 10 공통 유도 Mission Manager 와 Safety

PROPOSED: Manager 는 임무 transaction, Mission Guidance 는 NavigationGoal, Trajectory Manager 는 연속 setpoint, Router 는 유일한 정상 명령 송신을 담당한다. World velocity+yaw rate 를 공통 추종의 첫 후보로 삼고, GoTo 는 취소·중단·takeover 를 검증한 넓은 구간에 제한한다. mode 변경은 원자적으로 처리해 이중 송신을 막는다.

Safety 는 독립적으로 NORMAL/DEGRADED/HOLD/REACQUIRE/RECOVERY/ABORT/EMERGENCY 를 단계별로 평가한다. 완전 Radio 단절 시 지상에서 새 명령을 보낼 수 없다. 기내 watchdog 과 high-level 명령 지속/중단은 실제 탑재 버전으로 확인한다. emergency motor stop 은 안전한 hover 나 착륙과 다르다. RESUME 은 오래된 목표를 되살리지 않고 fresh state·goal·lease 로 다시 자격을 얻는다. [09](09_MISSION_MANAGER_AND_SAFETY.md).

## 11 경기 당일 Config 구조

YAML 입력 → Schema → 기하·단위·도달 가능성 검사 → MuJoCo Preview → resolved JSON/hash → preflight → disarmed atomic commit 으로 적용한다. 임무 순서, 마커 ID·실측 코드 크기·pose, Gate·장애물, 로버 경로·pad, Spawn·world 등록과 안전 제한을 외부화한다. 필수 UNKNOWN, 충돌 경로, 고도 모순, 노드별 hash 불일치는 시작을 거부한다. 일반적인 현장 배치 변경에 C++ 재컴파일을 요구하지 않는다. 내장 Wi-Fi·외장 동글·별도 AP 의 허용은 운영위원회에 각각 확인한다. [10](10_COMPETITION_CONFIG_DESIGN.md).

## 12 측정과 구현 우선순위

가장 먼저 측정할 항목은 탑재 firmware/Radio 식별과 통신 허용, 검은 코드 크기와 160 보정, capture/clock/전달 지연, 제어·로그 동시 부하, drift·제동 성능, 로버·pad·접촉이다. 이 값이 없는 상태에서 gain 이나 속도 제한만 올리지 않는다.

개발 순서는 입력 시간 계약과 이력 → 보정·quality → 공통 trajectory/router/safety → M1 → Gate/M2 → M3 feasibility 와 단계별 착륙 → 전체 qualification 이다. 각 단계의 패키지·테스트·완료 기준은 [12](12_IMPLEMENTATION_ROADMAP.md)에 있다. MuJoCo 는 9 회의 1 초 count pattern 과 B 의 정확한 arrival schedule 을 구분하고 capture 지연·Radio 경쟁·실기체 EKF 오차를 분리해 시험한다. [11](11_SIMULATION_VALIDATION_PLAN.md).

## 13 반론과 남은 위험

기본 경로는 drift 때문에 실패할 수 있다. 작은 지도도 이를 완전히 해결하지 못하므로 경로 tube·정지거리·오차 예산을 요구한다. Radio 로 과거 자세를 복원하는 것은 충분한 source sample, clock mapping, 시간범위가 있을 때만 조건부로 가능하다. 160 에서 필요한 거리의 장애물이 보이는지는 UNKNOWN 이고 기존 324 SITL 성공을 근거로 삼지 않는다.

Hybrid 도 통합 복잡도가 높다. 모듈 수와 필터 종류를 제한하고 replay 로 단계 검증한다. 잘못된 covariance 는 안전 guard 를 과신하게 하므로 holdout 검증과 bounded-error 대안을 둔다. M3 물리적 불가능 조건은 소프트웨어로 숨기지 않는다. 남은 질문과 설계 영향은 [14](14_OPEN_QUESTIONS_AND_ASSUMPTIONS.md)에 정리했다.

다음 개발은 입력의 시간·신뢰도 계약과 명령 연속성부터 시작한다. 관측 부족·통신 단절·기하 불일치를 NO_GO 로 판단하는 기반을 먼저 검증하고, 근거가 확보된 임무부터 실기체 적용 범위를 넓힌다. 검증되지 않은 임무에 성공률이나 완료 표현을 부여하지 않는다.

## 문서와 입력 무결성 확인

요청한 14개 Markdown 문서가 존재하며 내부 상대 링크와 코드 블록 닫힘을 검사했다. 첫 ZIP의 675개 1초 CSV 창을 9개 summary 배열과 대조했고 시행별 합계가 frames와 일치했다. B의 3717프레임은 frames.csv·fps_1s.csv·summary와 일치했다. 조사 입력 390개 파일의 SHA256을 종료 시 다시 비교해 변경 0개를 확인했다. 프로그램 수정·새 빌드·실시간 통신 시험은 수행하지 않았다. Mermaid 실제 렌더러의 시각 검사는 수행하지 않았다.
