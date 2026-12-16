# ToF 표면과 높이 신뢰도

## 정의와 측정 경로

CODE_VERIFIED 경로: hardware zranger2.c 의 RangeMilliMeter → rangeSet down buffer(range.zrange mm) → <5000mm 일 때 distance/stdDev/timestamp enqueue → mm_tof measurement model → EKF stateEstimate.z. 이 중 마지막값만 EKF local z 다. range.zrange 는 라이브러리 처리 후 driver 거리이며 센서 register raw 나 유효성 전체가 아니다. RangeStatus 와 signal/sigma 를 현재 기본 로그가 제공한다고 가정하지 않는다.

| 값 | 정의 |
|---|---|
|EKF_WORLD_Z|local EKF frame 의 추정 Z |
|RAW_DOWNWARD_RANGE|가능한 가장 낮은 수준의 측정; 현재는 driver range 이며 truly raw 는 availability 구분 |
|GEOMETRIC_VERTICAL_CLEARANCE|센서점과 반사점의 수직거리 |
|ESTIMATED_GROUND_HEIGHT|등록된 정지 지면의 world z 추정 |
|ESTIMATED_SURFACE_HEIGHT|현재 반사면의 world z 추정 |
|PAD_RELATIVE_CLEARANCE|실제 pad 평면과 기체/기어 기준 사이 거리 |

센서 origin p_s=p_b+Rr_bs,광축 d_w=R d_b,rangeρ라면 p_hit=p_s+ρd_w,수직 clearance=−ρ d_w,z,표면높이 후보=p_s,z+ρd_w,z 다. 단일 ray 와 평면 가정이며 실제 ToF cone 의 가장 가까운 반사면·tilt·lever arm·혼합 반사를 고려해야 한다. 표면 identity 를 모르면 ground height 로 확정하지 않는다.

## 상태기계와 jump

PROPOSED 상태:UNKNOWN,GROUND_LIKELY,SURFACE_TRANSITION,OBSTACLE_SURFACE_LIKELY,ROVER_PAD_LIKELY,INVALID. 입력은 range/age,EKFz/vz,attitude/gyro,acc,지도높이,rover overlap 과과거 range 다. 값 하나로 분류하지 않는다.

```mermaid
stateDiagram-v2
 UNKNOWN --> GROUND_LIKELY: map and vertical dynamics consistent
 GROUND_LIKELY --> SURFACE_TRANSITION: unexpected range change
 SURFACE_TRANSITION --> ROVER_PAD_LIKELY: rover geometry and repeated evidence
 SURFACE_TRANSITION --> OBSTACLE_SURFACE_LIKELY: static geometry evidence
 SURFACE_TRANSITION --> UNKNOWN: ambiguous evidence
 ROVER_PAD_LIKELY --> SURFACE_TRANSITION: rover exit or range increase
 UNKNOWN --> INVALID: bad numeric status or stale source
 INVALID --> UNKNOWN: fresh source recovered
```

.90,.88,.35,.32m 사례에서 jump 는 검출할 수 있어도 원인은 pad/tilt/실제하강/오반사 모두 가능하다. range 차분의 예측값은 vertical velocity 와 광축 회전 항을 포함해야 한다. dt·age 가 불확실하면 jump confidence 도 낮춘다. 임계값은 센서 noise·tilt·가능가속·표면높이에서 유도하며 이번에는 절대값을 확정하지 않는다.

일반 바닥에서는 ground 일 가능성을 검증한다. 링/Gate 의 하단 부재가 실제 sensor cone 과 교차할 때에만 영향을 가정한다. 항상 링을 본다고 단정하지 않는다. 로버 진입/이탈은 range 감소/증가를 유발할 수 있고 부분 반사·invalid 는 별도 분기다.

## Guided altitude 정책

정상 지면에서는 qualified EKF z 를 연속적인 trajectory 높이 기준으로 쓴다. surface transition 때 range jump 를 그대로 height command 에 복사하지 않는다. 그러나 EKF z 역시 오염됐을 수 있으므로 무조건 z 고정도 답이 아니다. height trust 와 feasible escape 를 먼저 확인한다. 확실한 pad 접근에서는 pad-relative clearance 를 별도 관측으로 사용하되 world z setpoint 와 단위·reference 를 구분한다. 신뢰할 기준이 없으면 새 하강/통과를 허가하지 않는다.

오래된 range 를 last-good 값으로 계속 publish 하지 않는다. last-good 은 prediction/diagnostic 임을 표시하고 age·불확실성을 증가시킨다. 재분류에는 dwell·연속증거·상태이탈 hysteresis 를두고수신정지중 counter 가증가하지않게한다.

## Frozen A4 재사용 평가

CODE_VERIFIED: `release/firmware_a4_v3/src/modules/src/kalman_core/tof_surface_model.c`는 Original/Gate/Aware/Hybrid mode,raw innovation,추정 surface height,ground/pad 후보,수직속도 plausibility 와 confirmation samples 를사용한다. Hybrid 는확인중 ToF update 만보류하고 IMU 와다른 measurement 는진행한다. accepted=false 는 mm_tof 에서 scalar update 를 return 하여거부한다. accepted 이면 raw+surfaceHeight/cosine 을 EKF 측정값으로쓴다. mode3/SITL 기본 padHeight .30m 와 3samples 등은설정이지실물검증값이아니다.

mode 확인과 temporalconfirmation 은재사용후보다. 하지만이파일에서별도 slow-release ramp 나상승/하강별독립 hysteresis 는확인되지않았다. 기존 core 에그기능이있다고부풀리지않는다. surface 판정은 EKFz 와 range 로만들어상관/자기확증문제가있고알려진 pad 높이에의존한다. mm_tof 와 flowheight 보정은 CONFIG_PLATFORM_SITL 조건부이므로실물에그대로이식되지않는다. 실제 mast/비평면/ToFstatus 및 movingFlow 검증후 StageB 로검토한다.
