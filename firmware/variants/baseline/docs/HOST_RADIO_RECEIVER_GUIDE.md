# Host receiver guide

## 환경 / 파일

Ubuntu22.04, 기존 ../telemetry_test/.venv Python3.10/cflib에서 LogConfig 오프라인 생성 확인.
수신기 코드 자체는 Python 표준 라이브러리이며 radio 실행만 cflib가 필요하다.
원본 관리: crazyflie-firmware/tools/dynamic_drone/host. 배포 위치: ../telemetry_test/.
기존 inspect_toc.py/results를 수정하지 않는다. live_telemetry.py는 시작 시 존재하지 않았다.

```bash
cd $WORKSPACE/crazyflie_firmware/telemetry_test
# 기존 .venv가 없을 때만 새 환경을 만든다.
python3 -m venv .venv
.venv/bin/python -m pip install cflib
# 하드웨어 없이 실행:
.venv/bin/python dd_telemetry_selftest.py
.venv/bin/python dd_telemetry_receiver.py --help
# 아래는 향후 사용자가 수행할 읽기 전용 실기체 수신 시험. 이번 작업에서 실행하지 않았음.
.venv/bin/python dd_telemetry_receiver.py --uri radio://0/80/2M --seconds 30 --output results/dd_capture_001.jsonl
```

기존 환경이 있으면 생성/설치를 생략한다. 이번에는 패키지 설치/업그레이드 없이 기존 cflib를 검사했다.
출력 파일은 exclusive create 모드로 열어 기존 capture를 덮어쓰지 않는다.
Ctrl-C/finally에서 생성한 log blocks를 stop/delete하고 연결을 닫는다.
제어·ARM·모터·Flash·parameter write API는 구현하지 않았다. TOC 조회와 로그 설정은 CRTP 관리 패킷이다.
이 도구는 Commander가 아니므로 실제 비행 중 단독 운용으로 제어 유지 효과를 기대하면 안 된다.

## 출력

형식은 CSV 대신 JSONL을 채택했다. 각 줄에 event:
- configuration: 선택 블록/필드/타입/누락 목록, compatibility_mode, session UUID
- sample: block, firmware_timestamp_ms24, host_monotonic_ns, accepted, data
- snapshot: TelemetrySnapshot 필드들. 50ms마다 생성; 블록별 시간과 age 유지
- log_error / connection_lost / cleanup_error: 명시적 문제 기록

형식 예(실기체 측정값 아님):
```json
{"event":"sample","block":"E","firmware_timestamp_ms24":1000,"host_monotonic_ns":2000000000,"accepted":true,"data":{"range.zrange":350}}
```

ddHealth가 없는 구형 펌웨어는 기존 필드만 요청하고 flow_health/tof_health=UNAVAILABLE,
ekf_health=UNKNOWN, boot_id=null, EKF reset 정보=null이다. 존재하지 않는 변수를 상수 정상으로 채우지 않는다.
타입 mismatch는 fail closed; 누락 목록을 검토하기 전 mission 사용을 허용하지 않는다.
현재 source와 실기체 binary의 동일성을 이 호환 모드가 증명하지는 않는다.

## 검증과 소비

통합 snapshot은 dd_telemetry_types.Store.snapshot() API로도 제공한다. 이 Store는 단독으로 thread-safe하지
않으므로 receiver처럼 callback/consumer를 동일 lock으로 보호한다.
valid_by_block은 freshness/connection만 뜻한다. 숫자 유효성, quaternion, SensorHealth를 별도로 검사한다.
A/B/C 150ms, D/E/F 300ms, G/H 600ms가 기본 stale threshold이다.
Health effective age는 sensor age와 Host age를 합친다. UNKNOWN/UNAVAILABLE은 정상 판정이 아니다.
블록별 샘플 수/시간차로 수신률과 jitter를 산출하고 중복/reordered/estimated_missing을 확인한다.
정확한 누락 수/one-way latency는 sequence 및 clock sync 부재로 확정할 수 없다.
연결 상실 시 마지막 snapshot이 invalid가 되며 자동 재연결하지 않는다.
연결 초기에는 아직 받지 못한 블록이 invalid이다. reset 관측 시 state 캐시를 무효화한다.
ToF와 Flow raw 측정/Health는 동일 acquisition의 원자적 묶음이 아니다.
