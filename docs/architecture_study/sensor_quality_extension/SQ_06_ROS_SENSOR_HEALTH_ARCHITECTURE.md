# ROS 센서 신뢰도 계층

## 메시지 분리

PROPOSED: Radio Telemetry Adapter 는 검증된 원천 값을 출력하고 Sensor Quality Monitor 가 추론 결과를 별도로 생성한다. Mission/Guidance 는 두 정보를 모두 보되 firmware 변수명과 scale 을 알지 않게 한다. Stage A 와 B 는 같은 interface version 을 유지하고 확장 필드 availability 를 바꾼다.

| 메시지 | 원천 필드 | 추론·계약 |
|---|---|---|
|NavigationState|local XYZ,world velocity,Quaternion,EKFz,block timestamps|epoch/frame/availability/numeric-valid;covariance 없으면 UNKNOWN |
|BodyMotionState|body p/q/r,optional specific force|SI 단위,별도 age;Euler rate 아님 |
|RangeSensorState|driver range m,optional raw/RangeStatus/sigma|range-valid,age,source seq;surface/jump 는분리된 derived 필드 |
|OpticalFlowState|raw delta,squal,shutter,std,outlierCount|producer freshness,axis/scale tag;acceptance 없으면 UNKNOWN |
|EstimatorDiagnostics|selected covariance,Flow pred/meas,ToF innovation|same-sample 여부·onboard accept/reject·reset epoch availability |
|EstimatorHealth|해당 raw sample IDs|position/velocity/attitude/height quality,Flow quality/consistency/suitability,ToF trust,reason·valid_until |

UNKNOWN(판정근거없음),UNAVAILABLE(미제공),INVALID(제공됐으나사용불가)를분리한다. unavailable range 를 0 으로채우면접촉으로오해할수있다. 메시지의 age 는조회시계산하거나 evaluated_at 을붙이며 publish 때의 age 를영구 fresh 값으로쓰지않는다.

```mermaid
flowchart TD
 CRTP --> Adapter[Typed telemetry adapter]
 Adapter --> N[Navigation and BodyMotion]
 Adapter --> R[Range and Flow]
 Adapter --> E[Estimator diagnostics]
 N --> Q[Sensor Quality Monitor]
 R --> Q
 E --> Q
 Context[Mission stage geometry rover overlap] --> Q
 Q --> H[EstimatorHealth with reason and provenance]
 H --> Safety
 H --> Guidance
 H --> MissionManager
 N --> Snapshot[Frame completion snapshot]
 R --> Snapshot
 H --> Snapshot
 Image[Completed frame] --> Snapshot --> Perception
```

## 품질 상태와 hysteresis

상태를한 enum 으로압축하면 Flow 와 ToF 동시문제를잃는다. 내부는 health vector 와 reason set 을쓰고아래 summary 상태는가장높은위험을표시한다.

| 상태 | 진입 근거 | 복귀 조건 | 이동·영상·Safety |
|---|---|---|---|
|NAVIGATION_VALID|필수 state fresh,등록유효,모델적합|유효조건매 tick 유지|검증된 tube 내이동;정상관측 |
|NAVIGATION_DEGRADED|uncertainty/센서경고|독립증거와 settling 후재자격|감속·관측우선;새고위험진입금지 |
|FLOW_UNTRUSTED|품질/consistency 불량또는 moving 표면가능|정지지면복귀+연속일관성;EKF 회복평가|XY 추정불신,blindHOLD 보장없음 |
|TOF_UNTRUSTED|invalid/age/jump 원인불명|freshrange+표면/tilt 일관성|ground-ray 거리및하강자격취소 |
|SURFACE_TRANSITION|반사면변경후보|surface 증거와 dwell 충족|height 목표 jump 금지,검증된 escape |
|ESTIMATOR_UNCERTAIN|오염/원점변화/큰잔차|새등록또는검증된재자격|goal 동결·mission 회복/abort |
|NAVIGATION_INVALID|핵심 state 없음/reset 미등록|corestate 와 epoch 등록완료|새 normalgoal 거부,기내 fallback 한계표시 |

진입/복귀에는서로다른 threshold·dwell·새 measurement 수조건을두고버퍼에같은값을재전송한것으로회복 counter 를채우지않는다. 정확한값은실측후정하며이설계는안전속도숫자를확정하지않는다. Quality 의유효수명보다오래된결과는최근의 freshrawstate 만으로되살리지않는다.

## 고정 프레임 Snapshot

image 완성시 latestNavigation,BodyMotion,Range,Flow,Health 를 version 과함께원자적으로고정한다. 각 block 의 host_rx 와 source_stamp 를유지하며동시 measurement 라고표시하지않는다. Health 가미제공이면 UNKNOWN 이고,Nav 만있어도 ID 검출은가능하나정밀 worldcorrection/통과자격은미션정책을따른다. 이미지 worker 는 state 를다시읽지않는다. 이계약은 R2_03 과동일하고 captureclock 은필수아니다.

## 오염 이후와복구

Host 진단은현재 EKF 를치료하지않는다. 가속/velocity 명령제한·safe staging·재관측·경계여유를확보하고,world 정지자체가불확실할때 HOLD 를만능안전상태로취급하지않는다. 자동 flightreset 이나 Flowtoggle 대신동일 epoch 유지가능성을평가하고필요하면임무중단후 disarmed 재등록을권고한다.
