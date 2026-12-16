# EKF reset and read-only startup contract

`estimator_kalman.c::estimatorKalmanInit` → ddHealth reset counter 및 a4FusionEkfReset.
ekfGen은 actual EKF init마다 증가. config 변경은 tofSurface.resets만 증가한다.
reset은 Ground/Pad 후보, recovery 연속성, acquisition 중복 추적, height, current-generation Flow update를
무효화한다. PAD history만 보수적으로 유지한다. 기존 lifetime updateCnt/time 의미는 유지되므로
현재 세대 actual update는 ddReady.flags bit10을 함께 확인한다.

실제 설치 cflib MotionCommander.take_off()는 _reset_position_estimator()를 호출한다.
`$WORKSPACE/crazyflie_firmware/telemetry_test/.venv/lib/python3.10/site-packages/cflib/positioning/motion_commander.py`
및 기존 `$WORKSPACE/flight_test.py`, ros2_ws/cf_mission1 radio startup을 읽기 조사했다.
사전 Ready 확인 뒤 MotionCommander.take_off를 호출하면 reset으로 준비 상태가 무효화된다.
기존 사용자 비행 스크립트/cflib를 패치하거나 실행하지 않았다.

## 신규 모듈

`telemetry_test/dd_flight_readiness.py::StartupReadiness`는 radio/cflib import/parameter write/command가 없다.
외부 startup owner가 최종 reset을 단 한 번 수행하고 새 F/M/J 관측을 확인한 뒤
register_final_reset(session_id, ekfGen, tofSurface.resets)로 관측한 epoch를 등록한다.
이 함수 자체는 reset을 수행하지 않는다. 이후 reset/reconnect/config change는 등록을 지우며 재등록 필요.
1초 이상 같은 세대, F counter==M generation을 요구한다. 로그 블록은 동시 측정이 아니며 각 freshness 필수.

- A4_READY: fresh I-N, 실제 run2/hybrid/guard2 fact.
- GROUND_READY: 최근 Ground actual scalar/모델 reference consistency.
- FLOW_READY: NORMAL + 충분한 높이 + 이번 세대 실제 Flow update age<=100ms.
- EKF_RESET_STABLE: 위 epoch 등록/1초 관측/firmware 500ms reset age.
- ESTIMATOR_READY: fresh A-F/N, quaternion/velocity valid, Ground stationarity speed norm<=.10m/s,
  XY velocity covariance<=.25, bounds1, estimator2, ToF/Flow Health VALID.
- OPERATIONAL_CHECK: fresh G, vbat>=3.7V, can_arm, not armed/crashed/deck fault, no emergency.
- FLIGHT_READY: 위 항목과 independent_ground_reference_verified 명시적 외부 확인 모두 필요.

.10m/s,3.7V,시간/공분산 기준은 초기 운영 후보이며 독립 안전인증이 아니다. 이 모듈은 startup 전용이고
비행 중 이동 상태를 stationarity로 판정하는 safety controller가 아니다. 반환 checks/blocked_by를 사용한다.
기본 independent_ground_reference_verified=False라 자동 비행 승인으로 사용되지 않는다.

## 해결하지 않은 초기 상승 권한

지상 near-field Flow가 invalid이면 GROUND_READY=true, FLOW_READY=false, FLIGHT_READY=false가 정상이다.
이번 구현에는 Flow 확보 전 자동 상승 제어 구간/모터 thrust/PID 수정/Commander interlock을 추가하지 않았다.
따라서 기존 임의 사용자 takeoff 호출을 펌웨어가 새 정책으로 차단한다고 주장하지 않는다.
새 모듈을 사용한 운영 경로는 준비 실패로 반환하며, 자동 지상 이륙을 위해서는 별도로 검토된 초기 상승
정책 또는 운영자 절차가 필요하다. propeller-off 수동 높이 변화로 정상 복구를 먼저 검증한다.


기준: 2026-11-17, HEAD `d794c5ca081d19aa1e1bbcb6fd4a3711784fb8b1`, branch `feature/a4-active-final-flight-candidate`, 미커밋 사용자 작업 보존. Final Candidate는 빌드 후보이며 비행 안전성 인증이 아니다. REAL HARDWARE VALIDATION: NOT PERFORMED. FLASH EXECUTED: NO.
