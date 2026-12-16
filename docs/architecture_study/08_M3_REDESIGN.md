# M3 로버 추적과 착륙 재설계

## 1 최우선 feasibility 판정

CODE_VERIFIED: dynamic_drone_m3_guidance/config/m3_guidance_integrated_v2.yaml 은 FAR=.8, MID=.4, NEAR=.3, PRE_TERMINAL=.2, TERMINAL=.5, VISUAL_TRANSFER=.4m/s, acceleration=.25m/s², nominal rover=.2m/s, marker height=.6m, pad=.5×.4m 설정이다. core.cpp 의 실제 속도 clipping 과 feedforward 가 결합되므로 phase 이름만으로 실제 world speed 를 단정하지 않는다. 새 1m/s 로버에 기존 설정이 검증됐다는 증거는 없다.

PROPOSED: 동일 직선 후방추격의 필요조건은 v_drone_sustainable > v_rover 이며 이상적 최소 추격시간 d0/(v_drone−v_rover)다. 현재 FAR 상한 .8 <1 이므로 world 최종속도 상한이 .8 인 경우 성립하지 않는다. 상대속도만 제한하는 구간도 최종 world clipping 을 조사해야 한다. 실제 기체 최대속도와 안전 지속속도는 UNKNOWN 이며 여기서 제조사 수치로 성공을 단정하지 않는다.

고도변화, 회전, 가속 중에는 v 만 충분해도 불가하다. 곡률 κ에서 요구 횡가속 v²κ, 가속시간 Δv/a 와 가속거리, landing segment 남은 길이·시간을 함께 계산한다. v_r=1m/s 가정에서 관측 gap .5/1/2 초는 각각 .5/1/2m 예측 이동이다(시험 가정, 실측 지연 아님). 02 의 gap3.36s 는 기존 pad 크기보다 훨씬 큰 운동을 허용한다.

## 2 인지와 기하

CODE_VERIFIED: tracker node 는 marker observations+ego+image cache, PnP iterative/IPPE/IPPE-square 후보, temporal/height constraint, innovation gate, velocity baseline(.15~.35s 기본), prediction(.3s 기본)을 사용한다. baseline 과 timeout 은 1m/s·불규칙 160 영상에서 재검증해야 한다. fixed-height .6m 와 pad .285m 는 실제 70~100cm marker·미확정 착륙면에 적용하지 않는다.

PROPOSED: config 로 T_marker_rover 와 T_rover_pad 를 실측한다. marker 중심 높이와 착륙 패드 높이는 별개의 변수다. marker yaw/heading 은 차체 heading 과 동일하다고 가정하지 않는다. 관측 pose 를 capture-time ego 와 결합하여 rover world 상태로 만든 뒤 현재까지 예측한다. 연속 관측 위치차를 단순수신시각 간격으로 나누지 않는다. pose 오차·ego 오차·time 오차를 velocity covariance 에 포함한다.

## 3 운동모델 비교

| 후보 | 장점 | 한계·선택 |
|---|---|---|
| 단순 차분 | 구현 쉬움 | 불규칙 dt·PnP 노이즈 확대; 진단용 |
| alpha-beta | 저비용·가변 dt 가능 | 공분산 해석 약함; 초기 검증 대안 |
| CV Kalman | 가변 dt, covariance·prediction 관리 쉬움 | 회전/급가속 bias; 기본 추천 |
| CA Kalman | 가속 표현 | sparse noisy 관측에서 가속 과대추정; 보류 |
| EKF turn model | 곡선 heading 표현 | 저속/짧은 관측에서 heading 모호; 데이터후 선택 |
| IMM | 직선/회전/정지 전환 | 모델수·확률튜닝·디버깅 부담; 초기 제외 |
| 경로 prior | 단절시 위치 제약 | 실제 경로와 다르면 위험; 측정된 route corridor 만 soft constraint |

CV KF+가변 process noise+innovation reset 으로 시작한다. curve 구간에서 오차예산이 안 맞으면 constant-turn EKF 를 추가한다. 여러 필터를 동시에 넣는 것을 성능 향상으로 가정하지 않는다.

## 4 접근 전략의 계산 가능한 조건

A 직접추종: positive closing speed, heading 일관, 가감속과 남은구간 조건. 불만족시 NO_GO.
B 예측추종: p_target(t+τ), τ는 sensing→actuation+response 모델에서 추정. 시간불확실성과 표적가속 bounds 를 포함한 예측영역이 비행 tube 안에 있어야 한다.
C 선행대기/요격: 알려진 route 상의 rendezvous 에 대해 T_drone_arrive+qualification time < T_rover_arrive 와 safe wait/escape volume 을 요구한다. 경로가 바뀌거나 사람이 근처에 있으면 위험하다. 표적 전방을 급히 가로막는 전략을 기본으로 삼지 않는다.
D 혼합: FAR 는 prior/intercept, MID 는 heading·height 정렬, NEAR 는 상대속도 동기화, terminal 은 bounded landing envelope. 권고는 D 이지만 물리 조건 미충족시 M3 시도 금지로 결론낸다.

## 5 제안 FSM

```mermaid
stateDiagram-v2
 [*] --> SEARCH
 SEARCH --> TRACK_INIT: valid marker identity
 TRACK_INIT --> MOTION_ESTIMATION: independent timed observations
 MOTION_ESTIMATION --> INTERCEPT_PLAN: trajectory covariance bounded
 INTERCEPT_PLAN --> FAR_APPROACH: reachable safe intercept
 FAR_APPROACH --> MID_ALIGNMENT: heading height and route qualified
 MID_ALIGNMENT --> NEAR_FOLLOW: relative state bounded
 NEAR_FOLLOW --> LANDING_PRECHECK: feasible support region
 LANDING_PRECHECK --> VISUAL_TRANSFER: descent and escape certified
 VISUAL_TRANSFER --> TERMINAL_DESCENT: relative error budget valid
 TERMINAL_DESCENT --> CONTACT_VERIFY: support contact candidate
 CONTACT_VERIFY --> DISARM_CONFIRM: independent support evidence
 DISARM_CONFIRM --> COMPLETE: new disarmed supervisor state
 LANDING_PRECHECK --> REACQUIRE: qualification lost
 TERMINAL_DESCENT --> SAFE_EXIT: prediction budget exceeded
 SAFE_EXIT --> FAILED: no safe retry
```

FAR 에서만 제한 예측을 허용하며 MID 는 motion-direction, NEAR 는 relative-velocity confidence, PRECHECK 는 landing/escape geometry 를 요구한다. timeout 은 표적 모델과 착륙 가능 window 로 계산한다. 획일적 ‘영상 2 초까지 허용’ 같은 규칙은 쓰지 않는다.

## 6 착륙 자격과 접촉

필요조건: |e_xy| + E_xy + |v_rel| T_descent + .5 a_rel_bound T_descent² < pad_support_margin. 양축과 실제 pad polygon 에 적용한다. support polygon(landing gear)과 rotor swept collision envelope 는 별도다. .322×.220 차량 외형이 그 전체를 안전한 착륙면으로 제공한다는 뜻은 아니다. mast/marker board 간섭과 rotor clearance 를 3D 로 검사한다.

ToF 는 ground 에서 pad 로 전환하며 지면거리와 EKF z 를 혼용하면 급강하를 유발할 수 있다. pad 반사·각도·마스트가 ToF 를 가릴 수 있다. planned FoV loss 가 있을 경우 마지막 관측 age 와 relative motion bounds 로 전체 descent 시간의 안전을 증명할 수 있을 때만 제한 coast 를 허용한다. 증명할 수 없다면 카메라 배치/추가 센서/운영 조건 변경 전에는 terminal 불가다.

ToF 저하+vz 감소는 접촉 후보이지 지지 접촉의 독립 증명이 아니다. IMU/수직응답/수평 상대운동·기어지지 등 실제 감지수단을 bench 검증해야 한다. fresh firmware armed=false 를 disarm 완료조건으로 유지한다. 불명확한 접촉에서 motor stop 을 완료로 처리하지 않는다. 안전 상승도 마스트·차량 진행방향과 rotor 충돌이 없는 escape volume 에서만 수행한다.

## 7 진행 허가 조건

실기체 하중별 지속속도·가감속, radio command/status latency,160 marker pose error, marker→pad 실측, 곡률·가속 bound, 접촉 신호, ToF 표면전환을 측정하기 전 M3 성공가능성은 UNKNOWN 이다. 정지→.2→.5→1m/s 시험은 11 의 시나리오이며 시험중 실제 명령 수행은 이번 작업에 포함하지 않는다.

## 속도 제한 코드의 추가 확인

CODE_VERIFIED: `crazyswarm2_ws/src/dynamic_drone_m3_guidance/src/core.cpp:73`의 설정 검증은 max_horizontal_speed_mps>0.8 을 거부한다. 같은 파일 `_slew`의 288~291 행은 phase speed_limit 와 전역 max_horizontal_speed_mps 의 최솟값으로 벡터 norm 을 제한한다. 따라서 기존 core 의 관련 slew 경로는 단순 Config 숫자만 1.0 이상으로 바꾸는 방법으로 전환할 수 없다. 모든 terminal 특수경로의 최종 출력은 별도 동적 검증이 필요하지만, 후방 추격의 현재 제한 문제를 단순 튜닝 이슈로 취급해서는 안 된다.

