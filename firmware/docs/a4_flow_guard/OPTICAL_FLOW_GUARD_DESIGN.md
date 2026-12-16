# Optical Flow Guard design

실제 모드는 NORMAL=0 / ISOLATED=1 두 가지뿐이다. 별도 proposed는 Shadow 관찰값이다.
기본 tofSurface.run=0이므로 기존 NORMAL 융합으로 부팅한다.
ACTIVE 적용/재초기화 시에는 표면 UNKNOWN이므로 ISOLATED에서 새 Ground 확인을 기다린다.
운용 중 설정 변경은 비행 중 테스트하지 말고 bench에서 검증한다.

## 격리 이벤트

mm_tof의 실제 scalar update 반환→a4TofComplete에서 ACTIVE/eligible/PAD/offset 적용 조건을 확인→
동일 Kalman task 내 실제 mode=ISOLATED. Host 10Hz 로그나 parameter 명령으로 격리하지 않는다.
PAD 후보/확정만으로 격리하지 않는다. pose gate가 실패하면 이 완료 경로에 도달하지 않는다.
그 다음 dequeue Flow는 estimator_kalman의 a4AllowFlow에서 생략한다. 큐는 계속 소비되고
다른 센서와 IMU prediction/finalize/export는 계속 실행된다.

PMW 읽기·raw delta·SQUAL·driver outlier 및 ddHealth는 전혀 차단하지 않는다.
flowProcCnt는 두 scalar update가 실행 완료된 경우만 증가하여 기존 의미를 유지.
tofProcCnt는 기존대로 모델 함수 호출 완료 횟수이며 scalar acceptance 수로 바꾸지 않았다.
Guard skip은 새 rejectCnt. updateCnt/lastUpdateMs/atIsoCnt/atIsoLastMs로 마지막 정상 update와
격리 직전 누적수를 확인한다. 단, 로그 사이 여러 전환은 마지막 latch만 남으며 full event trace는 아니다.

## FIFO 경계

기존 queue 길이20/선입선출. 같은 Kalman cycle의 Flow→ToF는 마지막 Flow를 먼저 수행할 수 있다.
테스트에서 PAD 후보 사이 한 Flow를 실행한 뒤 completion 격리 시 atIsoCnt가 +1임을 확인했다.
ToF→Flow면 뒤 Flow가 즉시 차단된다. 처리 순서를 바꾸거나 sensor queue를 flush하지 않았다.
Timestamp는 acquisition 시점을 기록한 Flow timestamp와 처리 tick을 구분한다.
진단 lastUpdateMs/atIsoLastMs는 처리 tick이며 timestamp가 같은 1ms 내 순서는 누적수로만 구분된다.

## Ground 복구

기본 recovery=0: 자동복구는 의도적으로 비활성. 아래 기준은 모델 기반 구현/오프라인 시험을
완료했지만 실기체 calibration은 미검증이다. 검증 후 opt-in recovery=1로 시험한다.

필수 조건: 실제 Ground ToF 수용, classified=GROUND, 마지막 ToF<=100ms,
Flow valid 메타데이터, Flow queue age<=100ms, reset 이전/중복 sample 아님,
faultEpoch/gap 연속성, finite core, recoverN=5 연속 통과.
실제 Flow 식의 Npix35/thetapix.71674, dt, gyro·lever arm, FLOW_RESOLUTION=.1을 사용한다.
각 축 residual과 기존 Jacobian H로 innovation variance S=H P Hᵀ+(stdDev*.1)² 계산.
각 marginal NIS=residual²/S<=9 및 abs(residual)<=.5 pixel,
Pzz<=.04m², Ppxpx/Ppypy<=.25(m/s)², 0<dt<=.05s, .1<R22<=1.001을 요구한다.
9는 단일 축 3σ 후보 gate이며 두 축/시간의 독립성 또는 확률적 안전 보증을 주장하지 않는다.
큰 공분산만으로 큰 residual을 수용하지 않도록 절대 residual/covariance 제한을 함께 사용한다.
한 축 실패/invalid/stale는 count0. 복구를 완성한 마지막 sample부터 실제 두 scalar update를 수행한다.
UNKNOWN/TRANSITION이나 Ground 후보만으로 복귀하지 않는다. NORMAL에서 ToF invalid만으로 격리하지 않는다.
ToF API 오류가 queue로 전달되지 않은 순간에는 마지막 수용의100ms freshness 구간이 남을 수 있다.

## 상대 높이와 위험

ACTIVE ToF에서만 relativeHeight=max(Z-confirmedSurfaceHeight,.10) 적용.
LEGACY/SHADOW에서는 Z 기준 원래 Flow 모델. ISOLATED에서는 높이 계산과 무관하게 update0.
이동 표면 속도 보상은 미구현. 격리 중 수평 위치/속도 drift가 증가하며 부정확한 IMU bias가 누적된다.
Host는 isolatedMs/updateAgeMs, EKF variance/bounds/reset, 영상 tracker 상태를 함께 판단해야 한다.
Guard는 ARM/모터/착륙 명령을 실행하지 않는다. long-isolation 제한 시간은 미션 안전 정책 책임이다.

## 동시성 / 시간

모델·guard 상태는 기존 EKF 실행 task와 초기화 경로 소유; 새로운 ISR/task/blocking wait/동적할당 없음.
Param task는 validated config를 짧은 critical section으로 publish, 적용은 루프 경계.
센서 faultEpoch는 ddHealth의 기존 critical section 안에서 증가하며 getter도 짧게 보호.
32-bit scalar log reads는 정렬된 원자폭이지만 로그 그룹 전체는 atomic snapshot이 아니다.
uint32 counters/ticks는 modulo2³²; 상대 age도 wrap 가능. 100ms 구간에서만 reset 이전 sample을 거부하여
장기 uptime의 signed half-range 비교 문제를 피했다. 실제 RTOS contention/WCET/stack high-water는 미측정.
