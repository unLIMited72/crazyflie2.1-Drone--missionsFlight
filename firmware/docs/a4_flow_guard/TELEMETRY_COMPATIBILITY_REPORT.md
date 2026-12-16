# Telemetry compatibility

PASS: 보관된 실기체 CSV584 rows와 기준 ELF584 logs의 모든 이름/numeric type이 신규 ELF에 존재.
최종611 logs(신규27),347 parameters. 내부 TOC ID 변경 가능; Host는 이름/type 기반이다.
A-H 설정 Python AST 동일성 검사 PASS. 기존 block sizes24/16/24/22/10/18/9/12B,주기 유지.
Health bits/단위·ProcCnt 의미와 ddSafety 보존. Controller/Commander/Supervisor regression 검사 PASS.
SensorHealth test도 재실행 PASS. 새 기능을 켠 ACTIVE에서는 의도적으로 Flow 처리 횟수가 줄지만
카운터 의미를 'queue dequeue'로 바꾸지 않는다. 빌드 성공은 새 Radio 실측 PASS가 아니다.

| Block | period ms | payload bytes | variables |
|---|---:|---:|---|
| A | 50 | 24 | stateEstimate.x, stateEstimate.y, stateEstimate.z, stateEstimate.vx, stateEstimate.vy, stateEstimate.vz |
| B | 50 | 16 | stateEstimate.qx, stateEstimate.qy, stateEstimate.qz, stateEstimate.qw |
| C | 50 | 24 | gyro.x, gyro.y, gyro.z, kalman.statePX, kalman.statePY, kalman.statePZ |
| D | 100 | 22 | motion.deltaX, motion.deltaY, motion.squal, motion.outlierCount, ddHealth.flowHealth, ddHealth.flowReadCnt, ddHealth.flowRejectCnt, ddHealth.flowProcCnt |
| E | 100 | 10 | range.zrange, ddHealth.tofHealth, ddHealth.tofProcCnt |
| F | 100 | 18 | kalman.varX, kalman.varY, kalman.varZ, ddHealth.ekfBounds, ddHealth.estimator, ddHealth.ekfResetCnt |
| G | 200 | 9 | pm.vbat, pm.batteryLevel, pm.state, supervisor.info, ddSafety.flags |
| H | 200 | 12 | ddHealth.uptimeMs, estimator.rtApnd, estimator.rtRej |
| I | 50 | 20 | tofSurface.raw, tofSurface.corrected, tofSurface.innovation, tofSurface.corrInnov, tofSurface.inferredH |
| J | 100 | 11 | tofSurface.accepted, tofSurface.updated, tofSurface.surface, tofSurface.candidate, tofSurface.run, tofSurface.events, tofSurface.resets |
| K | 100 | 20 | ddFlowGuard.mode, ddFlowGuard.proposed, ddFlowGuard.reason, ddFlowGuard.recoverCnt, ddFlowGuard.isolatedMs, ddFlowGuard.updateAgeMs, ddFlowGuard.lastUpdateMs, ddFlowGuard.atIsoLastMs |
| L | 200 | 24 | tofSurface.rejects, tofSurface.switches, tofSurface.badCfg, ddFlowGuard.rejectCnt, ddFlowGuard.updateCnt, ddFlowGuard.atIsoCnt |

A-H:100 packets/s,2385 bytes/s(변수+block/timestamp+CRTP header).
선택 I-L:+45 packets/s,+1055 bytes/s; 전체145 packets/s,3440 bytes/s.
RF ACK/재전송/주소/CRC/polling/TOC와 Commander20Hz uplink는 미포함. 전체12 blocks/128 operations 제한 이내.
추가 로그 subscription 자체가 CPU/무선 부하를 늘릴 수 있으므로 기본off.

## 신규 로그 계약

- `ddFlowGuard.mode`: uint8
- `ddFlowGuard.proposed`: uint8
- `ddFlowGuard.reason`: uint8
- `ddFlowGuard.recoverCnt`: uint8
- `ddFlowGuard.isolatedMs`: uint32
- `ddFlowGuard.updateAgeMs`: uint32
- `ddFlowGuard.rejectCnt`: uint32
- `ddFlowGuard.updateCnt`: uint32
- `ddFlowGuard.atIsoCnt`: uint32
- `ddFlowGuard.lastUpdateMs`: uint32
- `ddFlowGuard.atIsoLastMs`: uint32
- `ddFlowGuard.recoveryNis`: float
- `tofSurface.raw`: float
- `tofSurface.corrected`: float
- `tofSurface.innovation`: float
- `tofSurface.corrInnov`: float
- `tofSurface.inferredH`: float
- `tofSurface.accepted`: uint8
- `tofSurface.updated`: uint8
- `tofSurface.surface`: uint8
- `tofSurface.candidate`: uint8
- `tofSurface.events`: uint16
- `tofSurface.run`: uint8
- `tofSurface.rejects`: uint32
- `tofSurface.switches`: uint32
- `tofSurface.resets`: uint32
- `tofSurface.badCfg`: uint32

ToF float5개(raw/corrected/innovation/corrInnov/inferredH)는 m. 모델 유효 ToF 처리 시 갱신.
raw는 모델 입구 값이며 원시 연속 수신 계약은 여전히 range.zrange.
accepted는 V3 model eligibility, updated는 실제 scalar 반환(Shadow raw update일 수도 있음).
surface/candidate:0GROUND,1TRANSITION,2PAD,3UNKNOWN. run:0LEGACY,1SHADOW,2ACTIVE.
events는 설계서의 uint16 bits. rejects는 모델 거부/invalid 수, switches는 표면확정 전환 누적,
resets는 EKF/config 재초기화, badCfg는 parameter 검증 거부 누적. counter 단위count, 초기0, modulo32.

Guard mode/proposed:0NORMAL,1ISOLATED. reason:0LEGACY/OFF,1PAD completed/proposed,
2reset unknown,3config changed,4recovered,5recovery candidate,6recovery blocked.
recoverCnt는 현재 연속 sample 수; isolatedMs는 최신 실제 격리/reset 이후 ms(정상0).
updateAgeMs는 마지막 실제 Flow update 이후ms(아직 없으면 UINT32_MAX, Host null).
rejectCnt는 guard 때문에 skip된 횟수, updateCnt는 실제 Flow update 횟수,
atIsoCnt/atIsoLastMs는 격리시 마지막 누적수/처리시각 latch.
lastUpdateMs는 마지막 처리 uptime ms. recoveryNis는 비융합 recovery 검사에서 계산된 두 축 max marginal NIS;
상세 수동 TOC 조회 가능하지만 기본 I-L에 넣지 않아 무선 부하를 줄였다. 최신성/초기값0에 주의.

각 field scalar read는 atomic 폭이지만 그룹 전체가 같은 sensor sample snapshot인 것은 아니다.
run/surface/events/updated는 함께 해석한다. Firmware log timestamps는 기존24bit time, Host monotonic과 구분.
기존 문서의 firmware/Radio 미검증은 당시 조사 기록이다. 사용자가 이번에 제공한 이전 펌웨어
2999 packets/30s 결과를 신규611-log 펌웨어 검증으로 재사용하지 않았다.

## Host

기존5개 파일의 저장소 관리본을 최소 확장. 기본 실행은 A-H만 수신, 옵션 --a4-diagnostics가 I-L 추가.
새 fields 없는 기존 firmware에서는 UNAVAILABLE/null이며 정상이라고 채우지 않는다.
`values.a4`에 raw/corrected, surface, flow_mode, isolated_age_ms, acceptance/event, reject, recovery 제공.
World Z/Vz는 기존 values.position_world_m/velocity_world_mps의 index2 그대로.
I-L freshness는 각 블록3period, EKF reset 관측 시 A/B/C 및 I-L cached values 무효화.
기존 receiver가 parameter/control을 쓰는 기능은 없고 옵션도 subscription만 변경한다.

```bash
cd $WORKSPACE/crazyflie_firmware/telemetry_test
python3 -B dd_telemetry_selftest.py
# 향후 사용자가 승인된 read-only bench에서 실행. 이번에는 실행하지 않았음.
.venv/bin/python dd_telemetry_receiver.py --a4-diagnostics --seconds 30 --output results/a4_shadow_001.jsonl
```

실행 모드 parameter는 별도 수동 bench 도구에서 설정/readback해야 한다. 이 receiver는 변경하지 않는다.
미션 적용 전에 mode2/Guard2/recovery 설정의 의미와 defaultLEGACY를 확인한다.
