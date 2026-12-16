# A4 source porting audit — 2026-11-17

## 기준과 원본 확보

현재 firmware HEAD d794c5ca081d19aa1e1bbcb6fd4a3711784fb8b1.
시작 branch feature/dynamic-drone-telemetry, 기존 변경7 tracked files + dd_health와 tools 미추적.
작업 branch feature/a4-tof-flow-guard로 미커밋 변경을 보존한 채 전환. commit/reset/clean/rebase 없음.
변경 전 source/Host/results archive, 기존 ELF/BIN/.config와584개 numeric TOC를
`tools/dynamic_drone/a4/baseline/`에 보존했다. 기존 문서와 원시 실측 데이터를 수정하지 않았다.

과거 /home/lab 경로는 없음. 제공된 $WORKSPACE/Drone/Dynamic-Drone-Mission-SITL에 실제 A4 release 소스 존재.
해당 디렉터리는 .git이 없는 배포본이다. 분석서에 기록된 SHA
3c6e805abb3a42bfd76e0851c71d8f45b5b69851은 문서의 당시 HEAD이며 현재 로컬 Git 검증 결과가 아니다.
아래5개 파일 SHA256은 제공된 PROJECT_DETAILED_ANALYSIS_KO.md 부록 해시와 모두 일치했다.
따라서 문서만 보고 재구현한 것이 아니라 확인된 pure A4 모델을 이식하고 하드웨어 통합을 확장했다.
GitHub main의 최신 상태와 동일하다고 주장하지 않으며 원격 checkout이 필요하지 않았다.
GPLv3 LICENSE 및 원본 파일을 reference/에 보존. 이식 파일에 출처와 변경 내용을 명시했다.

| 원본 파일 | SHA256 |
|---|---|
| tof_surface_model.c | `8d2dc39375cb2b671e6e751203950674673b585268e8b892f0ab667be687c4ad` |
| tof_surface_model.h | `e2223877c49d3de877f8ebfe8518626bb22ff1462988eacebe74b7bdb9dd8887` |
| mm_tof.c | `292b0c1601e734e3eeabed4693ec96bf46e2fd2cf4d396da09145d05627c9e49` |
| mm_flow.c | `0a3a9e92245318d55def8b696b514231f87871bf41658ffa6c8f9f8f8568c83c` |
| estimator_kalman.c | `4e8a11562a5e0900a7e4847c8129d2277a010b27b700323fe36a606dd89f0b14` |

## 함수별 차이

| V3 | STM32 적용/차이 |
|---|---|
| tofSurfaceModelUpdate | Hybrid 연속 확인, Unknown 보류, transition 속도 제한, 모드0..3 유지 |
| classifySurface / heightForSurface | configurable groundH 추가; pad 기본 .30→.26m |
| tofSurfaceModelReset | 초기 Ground 가정→UNKNOWN; 새 확인 필요 |
| mm_tof SITL conditional | STM32 실행을 run=LEGACY/SHADOW/ACTIVE로 분리; 기본 LEGACY |
| predictedVerticalVelocity=statePZ | PZ는 Body 속도이므로 R row2·Body velocity로 World Vz 사용 |
| measurementAccepted | V3 model eligibility 의미를 accepted로 유지; actual completion은 updated/events에 별도 |
| kalmanCoreResetTofSurfaceModel | a4FusionReset로 EKF init 및 validated config 변경 처리 |
| kalmanCoreGetTofSurfaceHeight | a4FlowSurfaceHeight로 ACTIVE에서만 상대 높이 적용 |
| mm_flow | 기존 두 scalar 수학 유지, 전단 guard와 nonmutating recovery 검사 추가 |
| 기존 surface param 직접쓰기 | 검증된 config publication/rollback, reset 세대 추가 |

## 현재 처리 경로

VL53L1 API RangeMilliMeter→range.zrange 원시 의미 유지. 상태0/API 성공/<5000mm가 valid metadata.
기존 `<5000` enqueue 정책은 LEGACY/SHADOW에서도 그대로; ACTIVE ToF 모델이 metadata-invalid를 거부한다.
오류 후 no new sample은 기존 Health age/100ms A4 timeout으로 판단한다. API faultEpoch는 다음
유효 queue sample에 실려 confirmation을 끊는다. API 오류 자체가 EKF 큐 이벤트로 즉시 도착하지는 않는다.
ToF raw correction을 rangeSet에 쓰지 않는다. 센서 설치 z offset을 추가하지 않았다: 기존 STM32/V3
ToF 모델 모두 별도의 sensor-origin offset 없이 같은 원점 가정을 사용하며 bench 보정이 필요하다.

Flow raw PMW delta(-deltaY,-deltaX mounting transform 후 EKF), SQUAL, motion byte, outlier,
Health, 읽기 주기를 보존. 새로운 valid/faultEpoch/timestamp는 내부 measurement_t payload이며 CRTP wire가 아니다.
다른 legacy range producer는 valid=0 unknown; A4 ACTIVE의 지원 대상은 이 VL53L1 Flow Deck v2 경로다.

Prediction(100Hz nominal)→process noise→FIFO 측정 소비→Finalize→bounds→state export 순서를 유지.
ToF/Flow 고정 우선순위는 없다. 먼저 dequeue된 Flow는 PAD 확정 직전에도 실행될 수 있다.
ToF scalar 완료 시 같은 EKF task에서 즉시 guard state 변경, 그 다음 Flow부터 생략한다.
PID/Commander/Supervisor와 kalman_core.c 수학 구현은 기준과 동일함을 검사했다.

SITL synthetic Flow는 이동 표면 상대속도를 완전히 모사하지 않는다. 이 포트는 이동 패드 속도 보상을
구현하지 않고 Flow update를 격리한다. UI/영상/GAP8/ESP32/SITL motor interlock 변경은 이식하지 않았다.

## 현재 소스 근거

- ToF driver: [src/deck/drivers/src/zranger2.c:66]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/deck/drivers/src/zranger2.c:66)
- Flow driver: [src/deck/drivers/src/flowdeck_v1v2.c:83]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/deck/drivers/src/flowdeck_v1v2.c:83)
- Queue producer: [src/modules/src/range.c:55]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/modules/src/range.c:55)
- Queue consumer / scheduler: [src/modules/src/estimator/estimator_kalman.c:218]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/modules/src/estimator/estimator_kalman.c:218)
- Scalar model / cone: [src/modules/src/kalman_core/mm_tof.c:29]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/modules/src/kalman_core/mm_tof.c:29)
- Relative flow height: [src/modules/src/kalman_core/mm_flow.c:64]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/modules/src/kalman_core/mm_flow.c:64)
- Recovery innovation: [src/modules/src/kalman_core/mm_flow.c:163]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/modules/src/kalman_core/mm_flow.c:163)
- Hybrid FSM: [src/modules/src/kalman_core/tof_surface_model.c:32]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/modules/src/kalman_core/tof_surface_model.c:32)
- Parameters / runtime / guard: [src/modules/src/kalman_core/a4_fusion.c:39]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/modules/src/kalman_core/a4_fusion.c:39)
- Accepted event: [src/modules/src/kalman_core/a4_fusion.c:173]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/modules/src/kalman_core/a4_fusion.c:173)
- Flow block point: [src/modules/src/estimator/estimator_kalman.c:349]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/modules/src/estimator/estimator_kalman.c:349)
- Sensor metadata: [src/modules/src/dd_health.c:83]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/modules/src/dd_health.c:83)
