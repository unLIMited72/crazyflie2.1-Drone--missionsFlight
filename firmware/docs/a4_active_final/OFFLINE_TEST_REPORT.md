# Offline validation

32 native scenarios PASS (기존19 유지 + 신규13), Host20 tests PASS (기존8+A4기존4+신규8).
실제 firmware Kalman/CMSIS C를 native에 링크, RTOS/log/param만 stub. PHYSICAL SENSOR/RTOS/RADIO TEST 아님.
새 합성 상승 시험은 predictedZ를 시험 harness에서 지정한다. 실제 controller ascent 성공 시험이 아니다.
이전 ToF/Flow 함수 HEAD 수학을 별도 legacy symbol로 컴파일하여 LEGACY/SHADOW state/covariance bit equality 확인.

## 재현 명령 (repo root)

```
python3 -B tools/dynamic_drone/a4/tests/run_native.py tools/dynamic_drone/final/tests/test_final.c
python3 -B tools/dynamic_drone/host/dd_telemetry_selftest.py
python3 -B tools/dynamic_drone/a4/tests/test_host.py
python3 -B tools/dynamic_drone/final/tests/test_host.py
python3 -B tools/dynamic_drone/final/tests/validate_compatibility.py
python3 -B tools/dynamic_drone/final/tests/check_defaults.py
python3 -B tools/dynamic_drone/final/tests/replay_host_history.py
```

## 실제 출력 / 입력과 기대 판정

각 PASS 문장은 test_final.c/test_fusion.c의 assert가 요구한 입력·기대 상태를 요약한다.
```
PASS: unknown boot is isolated; confirmed ground plus 5 consistent samples recovers
PASS: PAD candidate stays normal; confirmation alone insufficient; completed corrected update isolates
PASS: isolated Flow executes no scalar update; raw measurement remains nonzero
PASS: unknown/candidate cannot recover; invalid/inconsistent recovery resets consecutiveness
PASS: invalid ToF breaks confirmation sequence
PASS: long stale interval breaks confirmation
PASS: fast ascent/descent cannot confirm surface change
PASS: tilt gate and original 15 degree cone retained
PASS: nonfinite measurements and invalid parameters rejected
PASS: EKF/config reset clears pending classification and never blindly resumes Flow
PASS: uint32 timer and counter wrap
PASS: API error generation breaks even a short valid-sample confirmation streak
PASS: consistent real vertical motion is not classified as a surface jump
PASS: transition velocity uses world R-row velocity rather than body PZ
PASS: high uncertainty/stale data/default recovery opt-out never resumes fusion
PASS: ToF ACTIVE with guard SHADOW proposes isolation without blocking Flow
PASS: LEGACY/SHADOW replay bit-identical state/covariance to original ToF and Flow
REPLAY: legacy Z=0.405195 active Z=0.600000 (true synthetic Z=.600000)
PASS: surface step corrected in actual EKF scalar replay
PASS: actual IMU prediction/finalize/export continue while isolated
PASS: 19 integration scenarios
PASS: DEFAULT ACTIVE cold Z=0/Pzz=1, raw 0..3cm: Ground via scalar update, invalid Flow stays isolated
PASS: UNKNOWN==UNKNOWN is rejected without silently assigning a ground height
PASS: initial ascent: no near-ground fusion, >13cm plus 5 valid consistent samples performs real updates
PASS: 10/13cm hysteresis: no boundary flapping; height alone never resumes fusion
PASS: single invalid sample is skipped without toggling, >300ms drought isolates
PASS: intermittent valid sequences do not satisfy consecutive recovery
PASS: default bootstrap -> normal -> PAD .26 corrected completion -> isolation; raw Flow untouched
PASS: post-PAD recovery default blocked, separate opt-in still requires complete ground/height/model checks
PASS: PAD history survives reset, all current-generation ground/Flow readiness and recovery candidates are invalidated
PASS: threshold config changes invalidate preparation, invalid hysteresis/NaN rejected
PASS: bad initial XY velocity cannot be cured by a mode flip; consistency gate remains conservative
PASS: FLOW_READY fact requires a recent actual update in the current EKF generation
PASS: legacy recovery=1 retains its all-recovery override meaning
PASS: 13 additional final-candidate scenarios; 32 total

```

Host 추가 시험: 기본8블록/기존12블록/선택14블록, old TOC UNAVAILABLE, 명시 외부 Ground 확인 없으면
flightready false, actual recent update 필요, Ground만으로 false, 잘못된 velocity/NaN/covariance/stale 차단,
reset/config/session 변경 등록 무효, M/N reset invalidation, 0x30invalid/0xB0valid Health decoding.
SQUAL/상태 조합의 실제 광학 성능을 모사한 시험은 아니며 driver source는 그대로이다.

## 과거 로그 활용

기존 audit의 TAKEOFF37/48,APPROACH39/67,HOLD6/19는 Health snapshot 유효율이다.
그 패턴을 근거로 initial invalid/간헐 valid/긴 invalid synthetic branch를 시험했다.
실제 U5DXD2 io.jsonl의5120 radio records를 Host Store로 다시 읽었다:
```
{
  "source": "$WORKSPACE/ros2_ws/results/marker0_flight_U5DXD2/io.jsonl",
  "sha256": "f775d1eb49923dcb61c72eb2bfb27e57be3620faa022c33474b88bc19e0803ef",
  "radio_samples": 5120,
  "flow_valid_logged_samples": 193,
  "flow_invalid_logged_samples": 85,
  "result": "PASS: historical reception decodes; missing new readiness stays UNAVAILABLE/blocked",
  "scope": "HISTORICAL HOST LOG REPLAY, NOT FULL EKF REPLAY. Acquisition dt, full P, IMU and NIS are absent; none synthesized as measured facts."
}

```

Flow 유효193/invalid85는 이 replay의 D 블록 전체 로그 횟수이며 기존 phase별 snapshot 통계와 다른 집계다.
과거 데이터는 acquisition dt/full covariance/IMU/NIS가 없어 실제 전체 EKF replay는 불가능하다.
부족한 내부 값을 임의 생성해 실측이라고 표시하지 않았다.

미검증: 실제 ColdStart/반사표면/tilt/ToF error, 실제 복구 gate 통과 빈도, task stack/CPU/WCET,
Radio+Commander, 실제 Z/Vz/XY drift, 자동 초기 상승 정책, M1/M2/M3 성공률.


기준: 2026-11-17, HEAD `d794c5ca081d19aa1e1bbcb6fd4a3711784fb8b1`, branch `feature/a4-active-final-flight-candidate`, 미커밋 사용자 작업 보존. Final Candidate는 빌드 후보이며 비행 안전성 인증이 아니다. REAL HARDWARE VALIDATION: NOT PERFORMED. FLASH EXECUTED: NO.
