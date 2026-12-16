# Host motorPowerSet cutoff experiment

Enabled by `motor_power_ramp_enabled: true` in MARKER_STOP_TEST. No firmware changes or flash were performed. The proposed onboard patch was discarded after the operator chose host commands first.

Sequence: existing 1 m/s forward commands three times (0.05 s each) and roll/pitch zero once, then fresh motor output snapshot → preload each motor at half its preceding output → enable raw override → decrease to zero over a target 0.5 s → explicit zero writes → STOP/disarm → release override. STOP remains final cleanup and fallback, rather than the first normal cutoff action. If the pre-cutoff motion checks or pulse sequence fail, skip the ramp and use STOP/disarm. Height 0.65 m, marker slant 0.57 m and moving-target FF remain unchanged.

Fraction is `0.5 * (1 - ln(1 + 9*u)/ln(10))`, with `u=clip(elapsed/0.5,0,1)`. This starts at 50% of each motor's preceding PWM output and decreases rapidly initially, then more slowly, reaching exactly zero. It is not 50% of maximum, RPM, or calibrated thrust. The preloaded motor ratios preserve their previous relative differences; there is no attitude feedback during override.

On connection, require `motorPowerSet.enable,m1,m2,m3,m4`, verify enable is zero, and require uint16 `motor.m1..m4` telemetry in a new 20 ms log block I. Snapshot must be at most 100 ms old. Missing/stale telemetry at cutoff skips ramp and goes directly to STOP/disarm. Missing required TOC entries refuses connection setup before arming.

Parameter writes are serial, waiting up to 100 ms for each matching echo; this echo is not physical motor-output confirmation. Nominal update spacing is 20 ms, but four serial writes add latency and are not atomic. After each echo, recompute the desired lower output using current time instead of queuing old samples. Preloading and activation occur before the 0.5 s timer, so total cutoff latency exceeds 0.5 s and depends on radio performance. Final zero/cleanup can also exceed this duration.

Important observed firmware limitation: `motorsStop()` calls `motorsSetRatio()`, which can replace the stop ratio with `motorPowerSet` values. A radio/host failure while nonzero override is enabled can leave motors running even after the normal supervisor stop path. Host cleanup attempts cannot guarantee recovery from a lost link. The requested host-only experiment does not fix this. Zero writes, STOP/disarm and override release are attempted in cleanup, including on interrupted ramp waits. Override release follows STOP/disarm attempts so that the old hover setpoint is not deliberately restored first. Each subsequent connection rejects an already-active override.

Events: `MOTOR_RAMP_STARTED`, `MOTOR_POWER_PARAMETER_ECHO`, `MOTOR_RAMP_ZERO_WRITTEN`, `MOTOR_RAMP_SKIPPED`, `MOTOR_RAMP_FAILED`, `MOTOR_OVERRIDE_CLEANUP_FAILED`. Raw block I logs actual firmware motor PWM values. Check those values to assess cutoff; sent commands alone do not prove motor shutdown. Historical runs without I cannot validate this ramp, and replay uses direct-stop fallback.

Automated validation covers half-output curve, unequal motors, monotonic descent, serial-write latency, echo timeouts, stale telemetry, stop sequence and cleanup on exceptions/interrupts. No physical flight or radio actuation has been performed.

## 현재 기본값: firmware A (2026-11-19)

현재 test_params.yaml은 `landing_backend: firmware_a`,
`motor_power_ramp_enabled: false`이다. 아래 기존 호스트 PWM 램프 설명은 legacy
옵션에 대한 기록이다. A에서는 전진 2회/수평 명령 뒤 `start(1)`을 호출하며
펌웨어가 자세를 유지하면서 공통 추력을 감소시킨다. 비행 전 A capability를 확인하고,
별도 worker와 keepalive를 사용한다. START 거부/상태 유실은 STOP/disarm 오류 종료다.
새 M1~M3 연결은 workspace의 docs/M1_M2_M3_SEQUENCE.md를 참고한다.
