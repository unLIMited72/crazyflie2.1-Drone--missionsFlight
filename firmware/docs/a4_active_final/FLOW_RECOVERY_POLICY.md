# Flow recovery policy

## 기존 파라미터와 우선순위

`ddFlowGuard.run` 0=off,1=shadow,2=active(실제 ToF run2 필요), 기본2.
`ddFlowGuard.recovery` 기존 Boolean 의미: 1이면 일반 Ground recovery 허용, 기본0 유지.
새 `ddBootstrap.enabled` 기본1은 아직 PAD actual completion 이력이 없는 초기/지상 복구 허용.
새 `ddBootstrap.postPad` 기본0은 PAD 이력 이후 Ground 재복구 허용.
정확한 정책: recovery OR (padSeen ? postPad : enabled).
따라서 이전 recovery=0처럼 모든 자동복구를 금지하려면 enabled=0,postPad=0도 필요하다.
recovery=1은 기존 broad opt-in으로 두 새 채널보다 우선한다. 네 파라미터의 의미를 혼합하지 않았다.
PAD 이력은 EKF/config reset으로 지우지 않고 실제 reboot만 지운다.

## 실제 gates: a4_fusion.c::a4AllowFlow / mm_flow.c::kalmanCoreFlowIsConsistent

- Ground model 확정, eligible ToF scalar 완료, 완료 age<=100ms.
- 상대거리 >minHeight+hyst, finite core와 nonnegative covariance diagonals.
- valid metadata, acquisition age<=100ms, 새 timestamp, 현재 reset 이후 표본.
- dt finite (0,.05]sec, dpixel/gyro finite, stdDevX/Y finite positive.
- faultEpoch 변경 또는 적합 표본 간 >100ms는 연속 카운터 초기화.
- 실제 Flow 모델의 HPH'+R 기반 marginal NIS<=9, 각 |residual|<=.5 model pixel.
- Pzz<=.04, Ppxpx/Ppypy<=.25 (m² 및 (m/s)²), 기존 tilt/relative-height 모델.
- recoverN=5 연속 적합 표본. 마지막 적합 표본부터 실제 scalar 두 개를 수행.

NIS는 두 축을 joint chi-square 검사한 값이 아니다. gate 값은 기존 A4 후보이며 실기체 검증 없음.
SQUAL 단독 threshold나 velocity를 0으로 덮어써서 복구하지 않는다.
불일치하면 ISO 유지. new blocked:0none,1policy,2Ground/ToF,3height,4metadata,5model/covariance.

reason 기존0..6 코드는 유지; 새7BOOT,8LOW_HEIGHT,9FLOW_STALE,10SURFACE_UNKNOWN만 추가.
기존 reason5 recovery candidate/6failed는 원래 의미. 연속 recovery 평가 과정에서 reason이 바뀔 수 있어
PAD 이력은 reason 하나 대신 ddReady.flags bit11로 확인한다.

NORMAL에서는 driver 정상 eligibility와 fresh/finite metadata를 유지하며 recovery NIS를 매 샘플 재게이팅하지
않는다. 저고도/실제 update drought 전역 조건은 별도다. LEGACY/SHADOW는 기존 실제 융합 그대로이다.
ISOLATED 중 수평 drift 제한/모터 명령/landing은 Guard 책임이 아니고 구현하지 않았다.


기준: 2026-11-17, HEAD `d794c5ca081d19aa1e1bbcb6fd4a3711784fb8b1`, branch `feature/a4-active-final-flight-candidate`, 미커밋 사용자 작업 보존. Final Candidate는 빌드 후보이며 비행 안전성 인증이 아니다. REAL HARDWARE VALIDATION: NOT PERFORMED. FLASH EXECUTED: NO.
