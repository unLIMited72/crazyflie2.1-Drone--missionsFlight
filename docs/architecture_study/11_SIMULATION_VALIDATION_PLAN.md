# 시뮬레이션 개편 및 검증 계획

이번에는 simulator/firmware/network 를 변경하거나 새 시험을 수행하지 않았다. SIMULATED 기존 결과와 PROPOSED 시험을 구분한다. 경기장 모델의 실제 위치와 규정 차이는 01, 실측 데이터 재현 한계는 02 를 참조한다.

## 1 Sim-to-real 차이와 개편 요구

| 항목 | 현재 확인 사실 | 개편 요구 |
|---|---|---|
| Camera |324×244 pinhole·native ego association | 실제 160 K,D,FOV/exposure/mono, crop 와 blur |
| Time |source frame tick·native state association | 별개 GAP8/STM32/Host clocks, drift·delay interval |
| Radio |SITL UDP 경로, 실측 B 는 2 개 5Hz log | packet 별 source epoch·불규칙지연·명령경쟁 |
| EKF |실제 firmware 실행이 있어도 sensor 환경은 sim | XY/yaw drift, flowtexture·ToF 표면오차, reset |
| Rover |v2 .2m/s straight, v3 1m/s kinematic loop | speed/acceleration/curve 변화, 경로 prior 불일치 |
| Contact |MuJoCo pad collision 및 surface velocity | 기어지지·마찰·mast 충돌·ToF 전환·motor residual |
| Bounds |v3 가정울타리와 gate geometry | 현장측정 opening·고도·망/봉 collision |

sim ground truth 는 평가기로만 보내고 production navigation 에는 노출하지 않는다. mocap prescribed rover 와 실제 wheel-driven rover 의 가속/접촉 차이를 표시한다.

## 2 실측 replay 와 가상 impairment 의 분리

첫 ZIP 은 9×75 개의 1 초 frame-count trace 를 제공한다. 같은 1 초 총수와 zero 창·구간변동은 재현 가능하지만 frame 간격과 burst 내부시각은 복원 불가다. 각 창 내 균등배치,앞쪽 burst,뒤쪽 burst 등 복수 합성분포를 사용하고 SYNTHETIC_WITH_MEASURED_COUNTS 라 표시한다. summary 의 max no-arrival 을 추가 constraint 로 쓰더라도 유일한 원 trace 가 아니다.

B ZIP 은 frames.csv 로 Host arrival schedule 을 상대시간으로 재현 가능하다. exposure 지연과 실제 영상내용은 없으므로 임의 영상/현 sim frame 에 덮어씌운다. 이 조합은 capture trace 재현이 아니다. RadioState CSV 역시두 5Hz 블록의수신 pattern 만 재생 가능하고 실제 비행상태/command competition 은 없다.

PROPOSED test matrix: ideal60,30,20,10Hz;9 개 count trace;B exact arrival trace; 짧은/긴단절; capture-delay·arrival-delay 분리; duplicate/out-of-order/reset;radio source 지연·command drop;Wi-Fi/Radio 동시저하. 유실 0.5/1/2 초 및 rover0/.2/.5/1m/s 는시험값이고실제안전 threshold 가아니다. synthetic reversal 과 reconnect 는첫 ZIP 에서실측됐다고표시하지않는다.

```mermaid
flowchart LR
 Inputs[Measured traces and synthetic seeds] --> SensorSim
 Physics[MuJoCo state and collision] --> SensorSim
 SensorSim --> Impair[Separate capture transport receive clocks]
 Impair --> Stack[Proposed ROS stack]
 Stack --> RadioModel --> Physics
 Physics --> Evaluator[Ground-truth evaluator only]
 Stack --> Evaluator --> Report[Per-phase and statistical outcomes]
```

## 3 미션별 시험

M1: marker pose/order/ID 변경, 부분가림, 최초 pose/yaw 오차, drift, 누락, 복구·중복완료. M2: ring 수/직경/위치/obliqueness, pillar 폭/간격/가림,wall 방향·끝단,gate 문/네모링,passage 중영상손실,clearance 오차. Gate:하단바·측면여유·후면 clearance·handoff packet loss. M3:정지와속도단계,가감속,직선/왕복/곡선/순환,route 변경,FOV loss,추종불가능조건,landing 못하는 pad,ToF 불일치,접촉미확인.

full factorial 은폭발하므로 critical pairwise 조합과위험중심 corner case 를선정한다. 각 run 의 seed,layout hash,code hash,calibration,clock policy,trace origin 을고정해 replay 한다.

## 4 평가 지표의 정의

| 지표 | 계산·분모 |
|---|---|
| mission/stage/Gate 성공률 | 사전정의조건충족횟수/전체시도;abort 포함분모 |
| 충돌·clearance | 접촉 event 수와 swept envelope 최솟값;프레임샘플만으로연속무접촉증명금지 |
| 위치·relative error | GT 와 time-aligned estimate 의 RMSE/95percentile/max;GT 는평가전용 |
| mission/approach 시간 | 명시 start→terminal outcome;timeout 별도실패 |
| 영상/상태 freshness | capture-age bound,arrival gap,source-state age 의분포·최대 |
| correction/회복 | goal revision·reacquire·HOLD/RECOVERY event 횟수 |
| router/transition 오류 | stale acceptance,이중 owner,명령공백 duration,duplicatecompletion |
| M3 착륙 | support 지속+relativevelocity+freshdisarm 증거;잘못된 disarm 수별도 |

각조건반복수는허용실패확률과자원으로사전등록한다. 예를들어독립동일조건 n 회무실패일때 95%단측실패확률상한은 1−0.05^(1/n)이다(통계식,성능실측아님). 조건이섞이거나상관된 run 은같은확률모형으로합치지않는다. n=1 성공으로안정성을주장하지않는다.

## 5 승급과 반증

수치합격선은실측한기하여유/제동성능으로정하고결과를본뒤바꾸지않는다. 공통금지조건은충돌,stale 명령수락,동시 normal owner,unsupportedDISARM,config 불일치실행이다. 정적 camera 시험→sensorreplay→closedloopSITL→restrainedbench→실기체저위험시험순으로승급한다. 후속실기체/flash 는별도명시적승인범위이며이번작업에서는수행하지않는다.

반증조건:160 에서필요거리관측실패,시간상한미확보,drift 가 tube 초과,radio 부하하에서 deadline 실패,M3 속도/지원면불가이면해당 mission 계획을 NO_GO 로되돌린다. 현재통합 v3 실기체성공률은 UNKNOWN 이다.
