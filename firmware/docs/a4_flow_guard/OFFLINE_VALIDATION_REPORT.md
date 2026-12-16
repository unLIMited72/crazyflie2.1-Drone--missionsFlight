# Offline validation

19개 native 통합 시나리오 PASS. 실제 firmware tof_surface_model/a4_fusion/mm_tof/mm_flow/kalman_core와
CMSIS scalar/matrix 코드로 host 실행. RTOS critical section/parameter·log registration만 테스트 모드.
별도 가짜 scalar 함수로 Z만 바꾼 시험이 아니다. original HEAD의 mm_tof/mm_flow를 이름만 바꿔 함께 링크했다.

| 시험 (입력/조건은 test_fusion.c 참조) | 기대 및 실제 |
|---|---|
| unknown boot is isolated; confirmed ground plus 5 consistent samples recovers | PASS: C assertions 및 native-tests.log |
| PAD candidate stays normal; confirmation alone insufficient; completed corrected update isolates | PASS: C assertions 및 native-tests.log |
| isolated Flow executes no scalar update; raw measurement remains nonzero | PASS: C assertions 및 native-tests.log |
| unknown/candidate cannot recover; invalid/inconsistent recovery resets consecutiveness | PASS: C assertions 및 native-tests.log |
| invalid ToF breaks confirmation sequence | PASS: C assertions 및 native-tests.log |
| long stale interval breaks confirmation | PASS: C assertions 및 native-tests.log |
| fast ascent/descent cannot confirm surface change | PASS: C assertions 및 native-tests.log |
| tilt gate and original 15 degree cone retained | PASS: C assertions 및 native-tests.log |
| nonfinite measurements and invalid parameters rejected | PASS: C assertions 및 native-tests.log |
| EKF/config reset clears pending classification and never blindly resumes Flow | PASS: C assertions 및 native-tests.log |
| uint32 timer and counter wrap | PASS: C assertions 및 native-tests.log |
| API error generation breaks even a short valid-sample confirmation streak | PASS: C assertions 및 native-tests.log |
| consistent real vertical motion is not classified as a surface jump | PASS: C assertions 및 native-tests.log |
| transition velocity uses world R-row velocity rather than body PZ | PASS: C assertions 및 native-tests.log |
| high uncertainty/stale data/default recovery opt-out never resumes fusion | PASS: C assertions 및 native-tests.log |
| ToF ACTIVE with guard SHADOW proposes isolation without blocking Flow | PASS: C assertions 및 native-tests.log |
| LEGACY/SHADOW replay bit-identical state/covariance to original ToF and Flow | PASS: C assertions 및 native-tests.log |
| surface step corrected in actual EKF scalar replay | PASS: C assertions 및 native-tests.log |
| actual IMU prediction/finalize/export continue while isolated | PASS: C assertions 및 native-tests.log |

대표 replay: true syntheticZ=.60m, groundToF=.60m10회→padToF=.34m30회, stdDev=.02m,
초기 P diagonal=.01. LEGACY 최종Z=.405195m, ACTIVE Z=.600000m.
이 시험의 Z/Vz는 real Kalman state이며 이 경우 수직속도 초기0/독립 covariance로
Vz 변화는0. IMU-noise/tilt/vertical bias/로버 운동을 포함한 closed-loop 비행 결과는 아니다.
LEGACY/SHADOW40 step ToF+Flow replay는 원본과 모든 S/P float 값이 bit-identical.
수직 상승/하강 시험은 예측값과 측정값이 일치하는 합성 사례이며 외란 상태를 항상 구분하는 증명은 아니다.

Host 기존8 tests + 신규4 tests PASS: default A-H, 선택12 blocks, old firmware UNAVAILABLE,
raw/corrected 분리, 상태표시, stale/connection-loss, EKF reset시 신규 캐시 무효화.
기존 C ddHealth tests PASS: age/비트/invalid/counter/reset 의미 보존.
ELF compatibility PASS:584개 CSV 및 baseline ELF 이름/type, block sizes, operations, new log numeric types.
PID/Commander/kalman_core 수학은 HEAD와 byte 비교, Supervisor/PMW driver는 보존 baseline과 byte 비교 PASS.
Python compile/help/cflib block 구성은 별도 offline 확인; radio 연결 없음.

재현:
```bash
python3 tools/dynamic_drone/a4/tests/run_native.py
python3 -B tools/dynamic_drone/a4/tests/test_host.py
python3 -B tools/dynamic_drone/host/dd_telemetry_selftest.py
python3 -B tools/dynamic_drone/a4/tests/validate_compatibility.py
```

## 검증 경계

실제 I2C API fault injection은 하지 않았다. faultEpoch/invalid metadata로 failure sequence를 합성했다.
RTOS concurrency는 설계/정적 검토이며 실제 interrupt load/WCET/stack high-water 검증은 아니다.
드라이버 raw 로그 유지의 source 검사와 측정값 보존 시험을 실제 센서 결과로 혼동하지 않는다.
실제 Ground/Pad 추정/복구 안정성, 장시간 drift, 이동 표면 속도, Radio/Commander 공존, 비행은 UNVERIFIED.
특히 recovery=1의 통계 gate와 threshold는 미검증 후보이므로 기본off로 제공한다.

FLASH EXECUTED: NO
