# Firmware implementation report

기준 HEAD d794c5ca081d19aa1e1bbcb6fd4a3711784fb8b1, feature/dynamic-drone-telemetry.
수정은 미커밋 상태. master의 기존 사용자 변경은 시작 시 없었으며 reset/삭제하지 않았다.

| 파일 | 주요 변경/이유 |
|---|---|
| src/modules/interface/dd_health.h | Task 전용 진단 함수 선언 |
| src/modules/src/dd_health.c | Sensor snapshot word, 실제 처리/초기화 카운터, estimator/uptime 로그 |
| src/modules/src/Kbuild | dd_health.o 연결 |
| src/drivers/interface/pmw3901.h | readMotion 반환 bool 확장 |
| src/drivers/src/pmw3901.c | 기존 SPI 완료 결과 반환; transaction 추가 없음 |
| src/deck/drivers/src/flowdeck_v1v2.c | 기존 eligibility 관측, Health 기록 |
| src/deck/drivers/src/zranger2.c | API/RangeStatus 관측, 읽기 실패 시 미초기화 거리 사용 방지 |
| src/modules/src/estimator/estimator_kalman.c | 기존 init/bounds/Flow·ToF 모델 처리 완료 관측 |
| src/modules/src/supervisor.c | 기존 motor permission/combined emergency condition 읽기 전용 ddSafety.flags |
| tools/dynamic_drone/host/*.py | 읽기 전용 수신, 변환, cache, JSONL, 호환 모드, tests |
| tools/dynamic_drone/tests/* | 실제 C 진단 코드의 RTOS stub 테스트 및 ELF 타입/크기 검사 |
| tools/dynamic_drone/docs/* | 조사·설계·계약·검증·실행 문서 |

ddHealth 10개: flowHealth/tofHealth/flowReadCnt/flowRejectCnt/flowProcCnt/tofProcCnt/
ekfResetCnt/uptimeMs(uint32), ekfBounds/estimator(uint8).
ddSafety.flags(uint8) 1개. 모든 정의/초기값/오류 상태는 SENSOR_HEALTH_DESIGN.md에 명시.
UINT32 counter 초기0, modulo2^32. ekfResetCnt 최초 활성화도 포함. health 초기65535.

영향: PID/Commander/EKF 수학/기존 log 이름·의미·CRTP layout 변경 없음.
성공한 ToF read의 기존 융합 gating 그대로. 실패 API에서 range/enqueue를 건너뛰는 것은
관찰만 하는 변경이 아니며 오류 경로의 동작 변경이다. 실기체 fault injection 검증 필요.
Flow bool 결과는 새 진단에만 사용하며 기존 enqueue condition은 그대로다.
critical section은 작은 scalar struct 복사/저장뿐이며 실제 interrupt latency/CPU 비용은 미측정.
전체 dd_health.o: text576/data32/bss45 bytes(오브젝트 기준, linker padding/타 파일 증분 제외).
최종 이미지 메모리는 BUILD_VALIDATION_REPORT.md 참고. 원본 별도 재빌드를 하지 않아 총 증분은 미측정.

미구현/의도적 제한:
- bootId, ekfHealthy, 샘플별 flowAccepted를 허위 상수로 만들지 않음.
- Flow/ToF별 queue enqueue 성공 누적수 및 ToF scalar-update accepted/rejected 수 미제공.
  통합 queue rate와 모델 처리 횟수만 제공하며 이들로 정확한 sensor-to-update 대응 불가.
- 상태 전체 원자적 snapshot, acquisition timestamp, log sequence, clock sync 미추가.
- 압축 운용은 미채택, 압축 decoder 미구현.
- API error 상세 errno, 무한 ready wait의 새 timeout/recovery 미구현(기존 동작 유지).
- ROS2 실행 Bridge/메시지 package는 생성하지 않고 데이터 계약만 제공.

실제 센서 값/Radio/비행 성능, 기체 설치 바이너리와의 일치 여부는 미검증이다.
