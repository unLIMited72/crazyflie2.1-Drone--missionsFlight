# ToF surface-aware design

기체 World Z는 경기장 ground 기준 local 좌표를 전제로 한다. 이것은 자동 절대고도 보정이 아니며
초기 EKF 기준면이 다르면 .26m pad 분류도 잘못된다. Raw ToF는 별도 값이다.

## 수학과 모델

기존 pose gate R22>0 및 abs(R22)>.1 유지.
angle=max(abs(acos(R22))-7.5°,0), c=cos(angle).
A4 내부 c=clamp(c,.1,1), predictedRange=Z/c,
rawInnovation=raw-predictedRange, inferredH=Z-raw*c,
corrected=raw+confirmedSurfaceHeight/c, corrInnov=corrected-predictedRange.
측정 H_Z=1/c와 기존 exponential sensor stdDev/칼만 scalar covariance update를 그대로 사용한다.
칼만 cross covariance가 있으므로 ToF residual은 Z뿐 아니라 velocity/다른 state에도 영향을 줄 수 있다.
Ground(default0)/Pad(default.26) ±surfTol=.06에서 분류, 외부는 UNKNOWN.
Hybrid mode3은 새로운 후보가 confirmN=3 연속 && abs(World Vz)<=.35m/s일 때 확정.
확인 중 TRANSITION, unknown/invalid/gap/fault generation 변화는 pending 연속성을 해제한다.
같은 확정 표면에서 계속 측정하면 전환 속도 gate로 실제 정상 상승/하강을 억제하지 않는다.
mode1 Gate만 abs(rawInnovation)<=innovGate(.12) 적용. V3처럼 Hybrid에 .12 gate를 임의 추가하지 않았다.

## 파라미터

모두 비영속 RAM parameter. 자동 flash/store 없음. tofSurface.run은 기본0(LEGACY).

| 이름 | 타입 | 기본 | 허용 범위 |
|---|---|---:|---|
| tofSurface.run | uint8 | 0 | 0 LEGACY,1 SHADOW,2 ACTIVE |
| tofSurface.mode | uint8 | 3 | 0 Original,1 Gate,2 Aware,3 Hybrid |
| tofSurface.groundH | float m | 0 | 0..2 |
| tofSurface.padHeight | float m | .26 | groundH보다 크고 <=3 |
| tofSurface.surfTol | float m | .06 | >=.005, (pad-ground)/2 미만 |
| tofSurface.confirmN | uint8 | 3 | 1..50 |
| tofSurface.maxTransVz | float m/s | .35 | >0, <=2 |
| tofSurface.innovGate | float m | .12 | >0, <=1 |
| ddFlowGuard.run | uint8 | 2 | 0 OFF,1 SHADOW,2 ACTIVE |
| ddFlowGuard.recovery | uint8 | 0 | 0/1 (실기체 기준 미검증으로 기본off) |
| ddFlowGuard.recoverN | uint8 | 5 | 1..50 |

NaN/Inf/음수·0 confirmation/겹치는 분류구간 거부. Param task callback은 유효 config만 짧은 critical
section에서 publish; invalid이면 이전 값을 requested에도 되돌리고 badCfg 증가.
기존 Param framework에는 validator 오류 응답 계약이 없으므로 write ACK만으로 적용 성공을 판단하지 말고
값 readback/badCfg/resets를 확인해야 한다. 개별 write마다 검증/초기화하며 여러 parameter는 transaction이 아니다.
EKF task가 루프 경계에서 적용한다. 높이뿐 아니라 어떤 설정 변경도 표면·복구 후보를 초기화한다.
LEGACY는 원래 ToF/Flow 수학, SHADOW는 후보만 계산하고 실제 측정/잡음/Flow 높이를 바꾸지 않는다.
ToF ACTIVE + Guard SHADOW A/B 조합은 가능하나 이동패드 Flow 오염 위험을 그대로 유지한다.

## 결과/이벤트

tofSurface.accepted는 V3의 model eligibility(0/1) 의미 유지.
updated는 실제 kalmanCoreScalarUpdate가 호출되어 반환했음을 뜻한다. 정상 센서/정확한 추정 보증 아님.
SHADOW에서는 eligible=0이어도 원래 raw scalar update가 완료돼 updated=1일 수 있다.
PAD 적용 판정은 ACTIVE + model eligible + PAD + mode>=2 + 실제 완료 event를 모두 요구한다.
corrected는 계산된 제안값이며 SHADOW/거부에서는 실제 융합값으로 해석하면 안 된다.

Events:uint16 bit0 RAW_VALID,1 CANDIDATE_GROUND,2 CANDIDATE_PAD,3 TRANSITION_PENDING,
4 SURFACE_CONFIRMED(이번 switch),5 CORRECTION_COMPUTED,6 UPDATE_COMPLETED,
7 UPDATE_REJECTED,8 UPDATE_SKIPPED. 로그는 마지막 사건 snapshot이므로 모든 사건을 보존하는 trace는 아니다.
pose gate 실패, invalid metadata, >100ms queue age, reset 이전 sample, NaN/Inf는 ACTIVE에서 생략.
장시간 미갱신은 a4FusionTick가 classified UNKNOWN/updated0으로 표시하고 복구 자격을 취소한다.
각 rejected/skip 이유를 별도 전체 원인 enum으로 나누지는 않았고 event와 기존 Health를 함께 사용한다.

## Reset 및 안전

EKF 초기화/재활성화와 parameter 변경은 confirmed UNKNOWN으로 reset.
ACTIVE guard는 ISOLATED에서 새 Ground ToF와 복구 검증을 기다린다. 기존 ddHealth.ekfResetCnt는 변경 없음;
tofSurface.resets는 설정 변경도 포함한 별도 횟수다. 누적 reject/switch 카운터는 reset 때 지우지 않는다.

원래 cone와 원점 가정, Ray/nearest return 차이, 경사/패드 모서리/표면 reflectivity를 실제 시험해야 한다.
ToF와 관성만으로 EKF Z bias, 실제 빠른 하강, 새 표면을 항상 구분할 수 없다.
단일 이상적 .60→.34m 입력 성공을 모든 물리 상황의 안정성으로 해석하지 않는다.
