# PAD .26m transition

`tofSurface.padHeight=.26`, groundH=0, mode3, confirmN3, surfTol.06, maxTransVz.35, innovGate.12.
이 값들은 V3/SITL 기반 후보이다. run2는 실제 correction 활성; run0 LEGACY/run1 SHADOW 보존.

`mm_tof.c::kalmanCoreUpdateWithTof`의 cone cosine c를 받아
predictedRange=Z/c, inferredH=Z-raw*c, corrected=raw+confirmedH/c를 계산한다.
range.zrange는 VL53L1 API raw mm 값을 그대로 유지하고 tofSurface.corrected만 별도 m로 기록한다.
sensor mounting offset은 기존 모델과 동일하게 추가하지 않았으며 실기체 원점 교정 필요.

PAD 후보1/2 → ToF 전환 pending, PAD 사유 Flow 격리 없음.
후보3 확정 → corrected 계산/eligible → 실제 kalmanCoreScalarUpdate 반환 → a4TofComplete.
그때만 PAD 사유1로 isolate하고 sticky padSeen 기록. tofSurface.accepted는 여전히 model eligibility,
updated/events bit6이 실제 scalar 완료이다. 자세 gate/metadata/finite gate에 걸리면 PAD 완료 사건 없음.
별도의 저고도/BOOT 조건으로 이미 격리된 경우 PAD 사건은 원인/이력을 갱신할 수 있다.

FIFO를 재정렬하지 않는다. 같은 tick에서 PAD 완료보다 먼저 처리된 Flow는 NORMAL일 수 있다.
기존 atIsoCnt/atIsoLastMs/lastUpdateMs/updateCnt로 마지막 update를 추적한다.
PAD 완료 후 다음 Flow부터 차단하며 flowProcCnt는 두 scalar가 실제 완료된 경우에만 증가한다.
원시 deltaX/Y, SQUAL, outlier, flowRead/Reject 등은 계속 기록된다. Guard rejectCnt와 별개다.
IMU prediction/finalize/export는 계속된다. 상대 Flow scale max(Z-confirmedH,.10)은 유지하지만
ISOLATED면 actual Flow update 호출 자체가 없다. 이동 패드 속도 보상은 미구현.

실제 Kalman 수학을 이용한 SYNTHETIC step replay: true Z=.60, raw .60→.34,
legacy 최종 Z=.405195, ACTIVE Z=.600000. 이것은 선택한 잡음/공분산과 입력의 결과이며
실제 기체/움직이는 로버에서 Z=.60 보장을 뜻하지 않는다.


기준: 2026-11-17, HEAD `d794c5ca081d19aa1e1bbcb6fd4a3711784fb8b1`, branch `feature/a4-active-final-flight-candidate`, 미커밋 사용자 작업 보존. Final Candidate는 빌드 후보이며 비행 안전성 인증이 아니다. REAL HARDWARE VALIDATION: NOT PERFORMED. FLASH EXECUTED: NO.
