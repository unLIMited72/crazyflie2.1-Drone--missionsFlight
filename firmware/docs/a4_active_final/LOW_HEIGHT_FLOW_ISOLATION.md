# Low-height Flow isolation

## 출처와 초기 후보

`ddBootstrap.minHeight=0.10m`, `ddBootstrap.hyst=0.03m`: **INITIAL CANDIDATE / UNVERIFIED**.
low=.10, high=.13. padHeight=.26과 독립이다.
기존 Flow max(z-relative,.10)은 수학적 스케일 하한이며 센서 검증된 최소거리가 아니다.
Bitcraze Flow breakout datasheet Rev2는 PMW3901의 80mm 최소 tracking 높이를 적는다:
https://www.bitcraze.io/documentation/hardware/flow_breakout/flow_breakout-datasheet.pdf
이는 같은 PMW3901을 쓰는 breakout 사양이며 현재 Flow Deck v2 장착/렌즈/바닥의 10cm 유효성을
인증하지 않는다. Flow Deck v2 문서는 matt 표면 조건 등을 기술한다:
https://www.bitcraze.io/products/flow-deck-v2/
https://www.bitcraze.io/documentation/hardware/flow_deck_2/flow_deck_2-datasheet.pdf
실측 근거리 SQUAL/motion/dt/innovation sweep이 없으므로 threshold를 실측 최적값으로 주장하지 않는다.

## 거리와 hysteresis

`a4_fusion.c::a4TofPrepare`: 유효 raw range × 기존 cone 보정 cosine이 low보다 작으면
독립적 proximity 사유 LOW_HEIGHT(8)로 ISOLATED. raw ToF/driver 값은 변경하지 않는다.
Ground 완료 후 relativeRange=min(raw*c, post-update EKF_Z-groundH)를 사용한다.
이 값은 ToF cone 모델에 기반한 보수적 수직 표면 거리 추정이고 EKF Z 그 자체와 구분한다.
relativeRange<low이면 높이 자격 해제. >high에서 자격 설정.
NORMAL 중 low..high에서는 NORMAL 유지. ISOLATED에서 low..high는 복구 불가.
경계와 정확히 같은 값은 strict inequality에 따라 마지막 자격을 유지/복구 보류한다.
높이만으로 NORMAL로 바꾸지 않으며 Ground actual update/flow gates/연속성도 필요하다.
Tilt는 원래 mm_tof의 15° cone 및 R22>0.1 gate를 유지한다.

설정 유효 범위: minHeight finite [.08,1.0]m, hyst finite [.01,.20]m.
음수/NaN/Inf 거부, 잘못된 값은 requested를 마지막 published로 rollback, tofSurface.badCfg 증가.
성공한 변경은 model reset, 이전 Ground/recovery/height/current-generation update facts 무효화.

## invalid와 stale

driver가 invalid sample을 enqueue하지 않는 경우도 있다. 하나의 invalid Flow는 Guard에서 skip만
하며 mode를 흔들지 않는다. 실제 Flow update가 >300ms 없으면 NORMAL→ISOLATED reason9.
accepted ToF가 >300ms 없으면 reason10. 100ms에서 이미 recovery용 Ground freshness는 무효화된다.
격리 중 actual Flow update를 만들기 위해 가짜 Flow/SQUAL을 공급하지 않는다.
장시간 invalid 후 복구도 동일 5연속 조건. 실제 31.58% HOLD snapshot 유효율이 이 조건을
충족할지는 하드웨어 미검증이며 복구 실패/IMU drift를 Host가 관찰해야 한다.


기준: 2026-11-17, HEAD `d794c5ca081d19aa1e1bbcb6fd4a3711784fb8b1`, branch `feature/a4-active-final-flight-candidate`, 미커밋 사용자 작업 보존. Final Candidate는 빌드 후보이며 비행 안전성 인증이 아니다. REAL HARDWARE VALIDATION: NOT PERFORMED. FLASH EXECUTED: NO.
