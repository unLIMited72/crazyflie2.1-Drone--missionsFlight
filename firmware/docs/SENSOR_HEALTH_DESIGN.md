# SensorHealth 설계

## 판정의 범위

이 기능은 진단 관찰이다. VALID는 비행 안전 또는 위치 정확도 보증이 아니다.
기존 로그로 위치/속도/자세/배터리/ARM을 제공하고, 단위 변환과 freshness는 Host가 계산한다.
STM32 내부의 측정 상태, age, 처리 횟수, 초기화 사건만 추가했다.

`ddHealth.flowHealth`, `tofHealth`: uint32. bits 0..15 = 마지막 유효 측정 이후 ms(65535 포화/아직 없음),
16..23 = 원래 motion 또는 RangeStatus, bit24 = 마지막 측정의 유효성,
bit25 = 유효 측정을 한 번 이상 관측, bit26 = API/전송 완료 오류, bit27 = 측정을 한 번 이상 관측.
나머지는 0. 초기 word는 65535(UNKNOWN). 개별 word 안의 상태와 age는 일관된 snapshot이다.
유효성 플래그는 새 측정이 없다고 자동으로 false가 되지 않는다. 반드시 age와 함께 사용한다.
Host의 effective age = 센서 age + 해당 블록 수신 이후 monotonic 경과 시간.
Host 300 ms 초과면 STALE; INVALID와 UNAVAILABLE을 정상으로 바꾸지 않는다.

## Flow

`pmw3901ReadMotion`은 기존 두 spiExchange의 완료 결과를 bool로 반환하도록 확장했다.
새 SPI transaction/대기/할당은 없다. SPI 완료는 센서 ACK/연결/측정 진실성 보증이 아니다.
DMA가 영원히 완료되지 않는 기존 경로는 반환하지 않으며 age로만 감지한다.
Flow valid = SPI 완료 AND motion==0xB0 AND abs(-deltaY)<100 AND abs(-deltaX)<100.
SQUAL은 센서의 surface feature count(uint8), 보편적인 신뢰도 점수가 아니며 임의 임계값을 추가하지 않았다.
valid에는 motion.disable를 포함하지 않는다. 센서 유효성과 융합 허용은 별개다.
기존 경로의 outlier 판단·enqueue 조건을 변경하지 않았다.

- flowReadCnt:uint32 — 반환한 burst read 수, 정상/오류 모두 포함.
- flowRejectCnt:uint32 — 기존 abs>=100 driver outlier 수. EKF innovation 거부 수가 아니다.
- flowProcCnt:uint32 — Kalman에서 두 scalar update 함수가 돌아온 측정 수. 수치적 성공 보증 아님.
- 기존 motion.outlierCount는 같은 driver outlier를 uint8로 세므로 256에서 wrap한다.

Sensor read completion → eligibility → enqueue attempt → queue success/failure → processed를 구분한다.
estimatorEnqueueFlow는 void이며 성공을 호출자에게 반환하지 않는다. 기존 estimator.rtApnd/rtRej를
H에서 재사용하지만 모든 종류의 측정에 대한 rate이며 Flow 전용 누적 카운터가 아니다.
Flow scalar update에 innovation gate가 없으므로 accepted/rejected Boolean을 만들지 않았다.
센서 마지막 샘플과 flowProcCnt를 일대일 대응시키지 않는다.

## ToF

VL53L1 API RangeMilliMeter를 mm로 받는다. 이는 센서/ST API가 산출한 거리이며 raw photon data가 아니다.
rangeSet의 m→uint16 mm 변환을 거쳐 range.zrange에 저장된다. EKF Z가 아니며 자세 보정도 아니다.
추가 smoothing은 없다. float 변환/정수 절삭 때문에 1 mm 경계 차이가 가능하다.
ToF valid = data/read/stop/start API 정상 AND RangeStatus==0 AND range<5000 mm.
RangeStatus 3/6/11도 API 이름에 valid가 있지만 이 계약은 보수적으로 0만 유효로 취급한다.
0 거리 또는 max 값만 보고 유효성을 판정하지 않는다.

상태 코드: 0 valid, 1 sigma fail, 2 signal fail, 3 min range clipped, 4 out of bounds,
5 hardware fail, 6 no wrap check, 7 wrap target fail, 8 processing fail, 9 xtalk signal fail,
10 synchronisation, 11 merged pulse, 12 target/lack of signal, 13 min range fail,
14 invalid, 255 none/no usable API result. bit26으로 API 오류와 255를 함께 구분한다.
정확한 API error 원인 번호는 보관하지 않으며 별도 I2C 진단이 필요하다.

기존 드라이버는 API 오류와 RangeStatus를 무시했다. 읽기 API 실패만 range 갱신/enqueue를 건너뛰어
미초기화 데이터 사용을 막았다. 정상 API가 반환한 invalid status의 range는 기존처럼 기록하고,
기존 `<5000` 정책에 따라 enqueue될 수 있다. 새 health가 INVALID여도 EKF는 융합할 수 있다.
이 비대칭을 감추지 않으며 이번 작업에서 융합 정책을 바꾸지 않았다.
ready가 계속 0인 경우 기존 1 ms wait loop 유지: 마지막 상태는 남고 age가 증가한다.
stop/start 오류 후 자동 복구는 추가하지 않았다. tofProcCnt는 모델 호출 완료 수이며 실제 scalar
update 수가 아니다. 모델의 R22>0 및 |R22|>0.1 자세 조건에 의해 update가 생략될 수 있다.

## EKF 및 시스템

- ekfResetCnt:uint32, 초기 0, estimatorKalmanInit의 kalmanCoreInit 완료마다 +1. 최초 활성화도 포함.
  수동 kalman.resetEstimation, bounds 자동 reset, estimator 재활성화 모두 포함하며 이유는 구분하지 않는다.
- ekfBounds:uint8, 0 아직 판정 안 함/초기화 직후, 1 기존 configured bounds 내, 2 밖.
  기존 검사는 위치 ±100 m, body 속도 ±10 m/s 기본값. NaN 비교를 잡지 못한다.
  따라서 ekfHealthy 로그는 구현하지 않았고 Host overall health는 UNKNOWN이다.
- estimator:uint8, 현재 추정기 enum(이 cf2 빌드에서 Kalman=2). 비활성 Kalman 로그는 갱신을 보증하지 않는다.
- uptimeMs:uint32, 부팅 후 RTOS ms, 2^32 wrap. 무작위/영속 bootId를 만들지 않았다.
  Host session UUID는 연결 세션 ID일 뿐 기체 boot ID가 아니다. uptime 역행은 reboot 의심으로 처리한다.
  긴 누락, 재정렬, reboot 후 이전보다 큰 uptime 등은 확정할 수 없다. compatibility에서는 재연결해야 한다.
- ddSafety.flags:uint8, bit0 실제 supervisorAreMotorsAllowedToRun 결과, bit1 combined emergency condition.
  param stop, CRTP emergency, watchdog을 포함하며 원인별 분류는 하지 않는다. 초기 0은 초기화 미완료일 수 있다.

## 동시 접근/비용

진단 진입점은 Task 전용이다. 센서 상태 저장과 word 취득은 짧은 critical section으로 보호하며,
I/O/수학/전송/RTOS wait는 critical section 밖이다. ISR hook은 추가하지 않았다.
카운터는 정렬된 uint32, 기존 소유 task에서 증가, Log task에서 단일 폭 읽기. wrap은 unsigned modulo.
서로 다른 로그/카운터/기존 range는 transaction snapshot이 아니며 한 번의 갱신만큼 엇갈릴 수 있다.
로그용 동적 할당, 파일 I/O, 별도 task, sensor wait를 추가하지 않았다.
32-bit tick wrap 이후의 age 계산은 modulo이며 49.7일 이상 무갱신은 이 방식으로 보증하지 않는다.

## 미션 적용

M1/M2는 state freshness와 quaternion 검증을 먼저 확인하고 Flow 악화/reset 시 mission 진행을 보류할
정책을 Bridge에서 적용한다. M2 영상 결과와 추정기 불일치는 Host의 별도 진단이며 이 로그로 해결되지 않는다.
M3는 range와 EKF Z를 별도로 사용한다. 표면/로버 상판 전환은 Flow/ToF 모델 가정을 깨뜨릴 수 있다.
상대 위치·속도는 영상 tracker와 결합해야 하며 ToF만으로 착륙 접촉을 확정할 수 없다.
