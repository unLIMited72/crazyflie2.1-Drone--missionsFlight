# Final A4 architecture

## 구현과 기준 보존

기존 A4 코드를 확장했다. 원본 V3를 재작성하지 않았다. 앞선 7개 a4_flow_guard 보고서와
`$WORKSPACE/ros2_ws/CRAZYFLIE_INITIAL_FLIGHT_A4_READINESS_AUDIT.md`를 현재 소스와 대조했다.
원본 V3 출처/5개 SHA는 기존 A4_SOURCE_PORTING_AUDIT.md 및 firmware
`tools/dynamic_drone/a4/reference/`에 유지했다. V3 로컬 release는 .git 없는 배포본이며 문서의 Git SHA를
직접 검증한 checkout으로 취급하지 않는다. GPLv3 저작권/라이선스 보존.

이전 보고서의 기본 LEGACY, recovery=0으로 영구 초기 격리, Unknown 보류 설명은 현재 최종 정책과
구분한다. 실제 이전 C에는 UNKNOWN==UNKNOWN 수용 분기가 있어 수정했다.
이전 A4 소스/Host/ELF/BIN/config는 `tools/dynamic_drone/final/baseline/`에 작업 전 보존.
이전 BIN SHA256은 요청한 0236ea99f38e527cd3f05c92d5509e5bb0b14c4f027ef1e7d95dbfc7a42af3a9와 일치.
이전 telemetry584 기준도 `tools/dynamic_drone/a4/baseline/`에 유지했다. reset/clean/rebase/commit 없음.

## 실제 동작

BOOT/RESET → UNKNOWN+ISOLATED → 유효 Ground 3회/실제 ToF scalar → GROUND_READY.
이 상태에서 낮은 표면 거리는 계속 ISOLATED. 13cm 초과, 최신 ToF, 유효 Flow, 모델/공분산 정합성
5회가 충족되면 NORMAL로 바꾸고 해당 Flow sample의 실제 scalar 두 개를 수행한다.
PAD .26m 확정과 보정 ToF scalar 완료 → ISOLATED. PAD 이후 복구는 별도 opt-in.
단일 Flow invalid는 sample skip, 300ms 초과 실제 Flow update 부재는 전역 ISOLATED.

기존 predict→FIFO measurements→finalize→bounds→export 구조 유지. raw sensor/API 거리, Flow raw,
SQUAL, ddHealth/ddSafety, Commander, PID, Supervisor, AI-deck 관련 코드는 이번 단계에서 변경하지 않았다.
A4/Guard는 EKF 단일 task가 소유한다. Parameter callback은 짧은 critical section으로 검증된 설정만
publish; EKF tick에서 적용/재초기화. 새 동적 할당/센서 blocking/file I/O 없음.
32-bit Cortex-M aligned scalar 읽기와 unsigned 시간차 사용. 여러 log 항목/블록 전체가 원자 snapshot은
아니다. Host는 블록별 freshness와 세대/모델 reset을 확인한다. 카운터는 uint32 modulo, age는 uint32
차이이며 49.7일을 넘는 무관측 구간은 모호하다. ddReady.groundAge는 모호/비Ground 시 65535.

## 변경 소스/함수

- `src/modules/src/kalman_core/tof_surface_model.c:102`, tofSurfaceModelUpdate: UNKNOWN 동일후보 수용 차단.
- `src/modules/src/kalman_core/a4_fusion.c:19`, DEFAULT_CONFIG: ACTIVE/default bootstrap.
- 같은 파일 a4FusionConfigure: threshold 범위/finite 검증 및 기존 rollback.
- a4FusionReset/a4FusionEkfReset: 세대, current-generation facts/candidates 무효화, sticky PAD 이력 유지.
- a4FusionTick: 실제 update drought, freshness/readiness; a4TofPrepare/Complete: 저고도/실제 surface 사건.
- a4AllowFlow/a4FlowUpdated: bootstrap vs post-PAD, 실제 update 검증.
- `src/modules/interface/kalman_core/a4_fusion.h`: 설정 필드와 actual EKF reset entry 추가.
- `src/modules/src/estimator/estimator_kalman.c:401`: 실제 init에서 a4FusionEkfReset 호출.
- `tools/dynamic_drone/host/dd_telemetry_config.py`: 별도 M/N, 기존 A-L 보존.
- dd_telemetry_receiver.py/types.py: 명시적 옵션, additive readiness, reset시 M/N invalidation.
- dd_flight_readiness.py: 읽기 전용 StartupReadiness. 기존 비행 스크립트 변경 없음.
- `tools/dynamic_drone/final/tests/`: 신규 합성/native/Host/ELF 검증.
- 이전 a4/tests/test_fusion.c는 기존 recovery=0 시험 의도를 유지하도록 새 bootstrap을 명시적으로 off;
  19개 시나리오 삭제 없음. run_native.py에 별도 테스트 source 선택 인자만 추가.

모든 상대 소스 경로의 root: `$WORKSPACE/crazyflie_firmware/crazyflie-firmware`.


기준: 2026-11-17, HEAD `d794c5ca081d19aa1e1bbcb6fd4a3711784fb8b1`, branch `feature/a4-active-final-flight-candidate`, 미커밋 사용자 작업 보존. Final Candidate는 빌드 후보이며 비행 안전성 인증이 아니다. REAL HARDWARE VALIDATION: NOT PERFORMED. FLASH EXECUTED: NO.
