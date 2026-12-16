# Telemetry interface v1

CRTP Log framework 그대로 사용. Float transport가 기본이며 control/parameter writes는 없다.
타입은 실제 ELF와 검사한다. TOC 필드 누락은 부분 블록/UNAVAILABLE, 타입 불일치는 실행 오류.

| Block | 요청률 | 변수 bytes | 이름과 wire 타입 |
|---|---|---|---|
| A | 20 Hz | 24 | stateEstimate.x (float), stateEstimate.y (float), stateEstimate.z (float), stateEstimate.vx (float), stateEstimate.vy (float), stateEstimate.vz (float) |
| B | 20 Hz | 16 | stateEstimate.qx (float), stateEstimate.qy (float), stateEstimate.qz (float), stateEstimate.qw (float) |
| C | 20 Hz | 24 | gyro.x (float), gyro.y (float), gyro.z (float), kalman.statePX (float), kalman.statePY (float), kalman.statePZ (float) |
| D | 10 Hz | 22 | motion.deltaX (int16_t), motion.deltaY (int16_t), motion.squal (uint8_t), motion.outlierCount (uint8_t), ddHealth.flowHealth (uint32_t), ddHealth.flowReadCnt (uint32_t), ddHealth.flowRejectCnt (uint32_t), ddHealth.flowProcCnt (uint32_t) |
| E | 10 Hz | 10 | range.zrange (uint16_t), ddHealth.tofHealth (uint32_t), ddHealth.tofProcCnt (uint32_t) |
| F | 10 Hz | 18 | kalman.varX (float), kalman.varY (float), kalman.varZ (float), ddHealth.ekfBounds (uint8_t), ddHealth.estimator (uint8_t), ddHealth.ekfResetCnt (uint32_t) |
| G | 5 Hz | 9 | pm.vbat (float), pm.batteryLevel (uint8_t), pm.state (int8_t), supervisor.info (uint16_t), ddSafety.flags (uint8_t) |
| H | 5 Hz | 12 | ddHealth.uptimeMs (uint32_t), estimator.rtApnd (float), estimator.rtRej (float) |

총 100 packets/s, 변수+block/timestamp+CRTP header 약 2385 bytes/s.
RF preamble/address/CRC/ACK/poll/retry, TOC/setup, Commander traffic 제외한 단순 합산이다.
실제 무선 처리량/20Hz 수신 달성은 미검증.

위치+속도+자세의 float payload는40B, 2 packets/주기. 압축 시16B(12+4), 1 packet/주기,
20Hz에서 payload 800→320B/s, packet40→20/s 가능. gyro까지 넣으면22B 한 packet도 가능하나
ratePitch 부호와 quantization을 별도로 맞춰야 한다. float 범위/정밀도와 디버깅 우선으로 압축 미채택.
int16는1mm/1mm/s 및±32.768 한계; quaternion component 약0.001384 quantization.
압축 Host 비용은 bit unpack과 sqrt. 기존 TOC에 있을 때만 호환 가능하다.

## 시간/sequence/session

source_timestamp_by_block: firmware_log_ms24, per-block firmware_log_unwrapped_ms,
host_monotonic_ns. age_by_block은 Host ms, valid_by_block은 connected && 수신 age<=period*3.
각 블록 timestamp는 log worker 실행 시간이며 sensor time이 아니다. 최초 unwrap의 절대 epoch는 모른다.
24-bit wrap은 블록별 modulo; 반주기(약2.33h)보다 큰 gap/reordering은 모호하여 재연결이 필요하다.
동일 timestamp는 duplicate, 역행은 reordered로 폐기. gap 기반 estimated_missing은 근사치이며
firmware가 생성했지만 전송 못한 패킷 수를 정확히 세지 않는다. 새 protocol sequence는 없다.
Host receive time과 기체 clock은 동기화되지 않아 one-way latency를 계산할 수 없다.

boot_id=null, session_id=Host UUID. uptime 감소(mod32 half-range) 시 reboot 의심, 캐시 무효화.
실제 boot ID/재부팅 확정은 지원하지 않는다. reset counter 변화 시 A/B/C 캐시 무효화.
마지막 관측 reset부터 새로운 state가 어느 시점에 생산됐는지는 log만으로 확정할 수 없다.
연결 종료 시 connected=false 및 모든 valid_by_block=false. 자동 재연결 없음.

## Snapshot/ROS2 계약

TelemetrySnapshot dataclass의 values와 raw 및 per-block metadata를 사용한다.
값은 마지막 값을 보존하므로 valid_by_block 및 수치 유효성을 반드시 함께 확인한다.
velocity_body_mps만 A/B freshness, 정상 quaternion, log timestamp skew<=50ms일 때 계산한다.
정규화 허용 norm [0.5,1.5], NaN/Inf/영 norm 거부. 이는 정책값이며 정확도 보증이 아니다.
raw non-finite 수치는 JSON에서 null로 기록되며 숫자 건강은 별도 검사한다.

| State 필드 | Python/ROS 후보 타입 | 단위/좌표 | 출처 블록 | fallback |
|---|---|---|---|---|
| position_world_m[3] | float[3]/Point | m, local Z-up | A xyz | null 또는 stale 표시 |
| velocity_world_mps[3] | float[3]/Vector3 | m/s, local world | A vxyz | null/stale |
| velocity_body_mps[3] | float[3]/Vector3 | m/s, forward/left/up | A+B R(q)^T | null on stale/skew/invalid |
| quaternion_xyzw[4] | float[4]/Quaternion | body→world | B | null on invalid; freshness 별도 |
| angular_velocity_body_radps[3] | float[3]/Vector3 | rad/s | C gyro | null/stale |
| kalman_velocity_body_mps[3] | float[3] | m/s | C stateP | 비교용; 다른 시간 |
| tof_range_m | float | sensor→하향 표면 m | E zrange | null/stale, Z 대체 금지 |
| flow_dx/dy | int16 | PMW raw counts/frame | D | null/stale |
| flow_squal | uint8 | surface feature count | D | null/stale |
| ekf_variance[3] | float[3] | m² | F | null/stale |
| battery_voltage/level/state | float/uint8/int8 | V/%/enum | G | null/stale |
| arm_state/supervisor_state | optional bool/dict | bitfield | G | null/stale |
| motors_allowed/emergency_stop | optional bool | ddSafety bitfield | G | null/stale |

SensorHealth: flow_health/tof_health dict(state,valid,age_ms,effective_age_ms,status,api_error),
F의 ekf_reset_counter/ekf_bounds/estimator, ekf_health=UNKNOWN.
원본 시간은 위 블록 mapping으로 찾으며 derived body velocity에는 A와 B 시간이 모두 적용된다.
ROS header.stamp에 firmware clock 값을 ROS epoch처럼 넣지 않는다. 별도 source timestamp 필드와
Host clock-domain metadata를 보존하고, ROS time stamping은 Bridge가 clock conversion 정책으로 결정한다.
ROS2 프로젝트는 수정하지 않았다. 이 문서는 message definition을 강제하지 않는 데이터 계약이다.

M1: A/B freshness, quaternion, D Health, F reset을 gate 접근 전 확인.
M2: A/B/C freshness와 D Health를 영상 obstacle 추정에 병합; 불일치 해결은 Host perception 책임.
M3: EKF Z/ToF 분리, 상판/표면 변화, 영상 tracker 상대속도, reset을 별도로 판단.
접촉 센서는 제공되지 않으며 ToF만으로 touchdown을 확정하지 않는다.
Mission fallback은 진행 보류/상위 안전 정책 요청이며 수신기는 착륙·정지·모터 명령도 보내지 않는다.
