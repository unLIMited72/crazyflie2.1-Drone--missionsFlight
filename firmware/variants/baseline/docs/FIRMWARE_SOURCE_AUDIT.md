# Firmware source audit

## 시작 상태 / 증거 범위

2026-11-16: master, HEAD d794c5ca081d19aa1e1bbcb6fd4a3711784fb8b1, working tree clean 확인.
feature/dynamic-drone-telemetry 생성. HEAD는 그대로이고 변경은 아직 commit하지 않았다.
submodules 다섯 개 초기화 상태 확인. 기존 변경 삭제/reset 없음.
Host inspect_toc.py, results/all_log_variables.csv, results/required_check.txt 존재;
live_telemetry.py 없음. 기존 Host 파일 보존. Radio 접속은 수행하지 않았다.
실기체 567 변수는 사용자 제공 결과이며 이 소스/바이너리와 동일하다고 가정하지 않는다.
최종 ELF 584개 중 신규 11개. 기존 소스 구성의 로그 집합과 설치 바이너리 간 차이는 별도 확인 대상.

## A-1 Logging 및 Radio

LOG_GROUP/LOG_ADD는 linker TOC에 등록되고 logTOCProcess에서 ID/name/type을 반환한다.
block 생성은 logCreateBlockV2/logAppendBlockV2, 저장 타입/요청 타입으로 변환 후 little-endian packing.
최대 variable data 26 bytes, block ID 1 + timestamp 3 = CRTP data 최대 30 bytes, header 1 별도.
최대 16 blocks/128 operations. 레거시 period는 10ms 단위이며 v2 시작 명령은 ms를 받는다.
xTimer가 workerSchedule(logRunBlock)을 호출한다. timestamp는 sensor 취득 시간이 아니라 worker 실행 때
RTOS tick 기반 ms의 하위 24 bit(1kHz tick, 16,777,216ms=4h39m37.216s마다 wrap).
기존 블록별 sequence가 없다. worker schedule 실패와 radio packet 유실을 timestamp 간격만으로 구분할 수 없다.
logRunBlock의 droppedPackets는 crtpSendPacket 실패 때만 증가하고 console 경고만 출력한다.
별도 cumulative log-drop 프로토콜/sequence는 추가하지 않았다. Host missing은 추정치다.

CRTP TX queue=200, RX port queue=16, Radio TX queue=1, Radio CRTP RX=5.
CRTP TX task는 link->sendPacket이 실패하면 retry하며 logging 자체는 enqueue를 기다리지 않는다.
STM32 syslink→nRF→radio 경로의 무선 재전송/ACK 정책은 이 STM32 로그만으로 보증할 수 없다.
Commander는 별도 CRTP port로 기존 경로를 사용한다. downlink 로그와 uplink polling/control의
radio airtime, ACK/retry, 큐, Host USB scheduling, worker burst가 병목이다.
100 log packets/s + 20 control packets/s의 실제 공존/지연은 이번에 측정하지 않았다.

위치+속도 float6=24B로 한 블록 가능. Quaternion16B+gyro12B=28B는 불가.
Quaternion을 B, gyro와 비교용 EKF body velocity를 C에 배치한다. 타입/크기는 ELF로 검증했다.

## A-2 상태/좌표계

stateEstimate xyz/vxyz/quaternion 모두 float32. 위치 m, World 속도 m/s,
quaternion 로그 순서 xyzw. Kalman 내부 q는 wxyz, 외부 state로 xyzw 대응.
R(q)는 Body→World. 따라서 Host v_body=R(q)^T v_world.
Body는 X forward, Y left, Z up인 우수 좌표계. World는 로컬 Z up이며 북쪽/지리 ENU 정렬은 보장하지 않는다.
kalman.statePX/PY/PZ는 body velocity(m/s); stateX/Y/Z는 local world 위치.
gyro.x/y/z는 body deg/s, Host rad/s로 변환. 압축 ratePitch는 별도 부호 반전이 있어 그대로 혼용하지 않는다.
Stabilizer main loop는 nominal 1kHz, Kalman task는 semaphore로 실행되고 predict nominal 100Hz.
state copy는 기존 mutex로 보호되지만 Log Task가 상태 전체를 같은 mutex로 snapshot하지 않는다.
같은 블록도 모든 성분의 동일 측정 시각을 보증하지 않는다. 서로 다른 블록은 더욱 비동기다.

stateEstimateZ 위치/속도 int16 ×0.001, 범위 -32.768..32.767 m 또는 m/s,
소스의 float→int16 캐스트는 범위 초과 saturation을 제공하지 않는다.
quat:uint32는 largest component index 2bit + 나머지 각 sign1/magnitude9bit,
최대 성분을 양수로 만들며 나머지 ±1/sqrt(2), 간격 약0.001384/component.
복원은 누락 성분 sqrt(1-sum squares). 회전/좌표계는 float quaternion과 같다.
이번에는 float 운용을 선택했으므로 압축 decoder를 배포하지 않는다.

## A-3 Flow

Flow v2 init→PMW3901 및 ZRanger2 init. Task vTaskDelay(10 ticks), 대략100Hz이나 처리 시간 추가.
PMW burst의 원래 deltaX/Y int16를 motion 로그에 저장. estimator에는 (-deltaY,-deltaX)로 mounting 보정.
optional LP/MA는 기본 비활성. mm_flow의 FLOW_RESOLUTION=0.10으로 내부 픽셀 단위에 환산한다.
SQUAL은 uint8 feature count; motion byte 0xB0와 abs displacement<100이 기존 enqueue 자격 조건.
outlierCount uint8는 driver displacement threshold 초과 수이지 EKF rejection 수가 아니다.
SPI API는 DMA 완료를 대기한다. 신규 bool 반환은 완료 결과만 드러내며 연결된 센서 보장은 아니다.
estimatorEnqueue는 queue full 시 zero-wait drop; 통합 rtApnd/rtRej rate가 있다.
Kalman Flow model은 lever arm 및 gyro 보정과 두 scalar update, 별도 innovation gate가 없다.
정확한 새 상태/카운터 의미는 SENSOR_HEALTH_DESIGN.md 참고.

## A-4 ToF

VL53L1 ready polling→GetRangingMeasurementData→Stop/Start, nominal25ms(40Hz), timing budget25ms.
RangeMilliMeter는 센서/API 거리 산출물, raw photon 또는 EKF 높이가 아니다.
range.zrange uint16 mm는 rangeSet를 통해 보관한다. 기존 드라이버는 status/error를 무시했고,
거리<5000일 때 exponential stdDev와 함께 estimator queue로 넘겼다.
새 코드는 읽기 실패 때 이전 거리 유지, 진단 invalid. 성공 시 기존 거리/gating 그대로.
status 성공/실패, range 제한, 최신성은 별개다. ready가 0인 채 멈추면 기존 wait가 계속되므로 age를 확인한다.
ToF model은 R22 자세 gate, 7.5° cone 보정 및 Z/cos(angle) 예측; innovation 기반 outlier gate 없음.
EKF Z를 ToF로 대체해서는 안 된다. 상판 높이 변화는 모델의 기준 표면 가정을 위배할 수 있다.

## A-5 EKF

활성 estimator type 및 reset counter를 새로 노출. resetEstimation parameter가 수동 요청,
Kalman supervisor bounds 초과가 자동 요청이며 다음 루프에서 estimatorKalmanInit 실행.
초기 활성화/재활성화도 같은 초기화 경로. 분산은 P 대각 float(m² for XYZ)로 전체 신뢰도 판정 불가.
기존 bounds도 NaN 검출/공분산 검사/모든 센서 consistency 검사 아님.
TDOA/Lighthouse 등은 별도 outlier 경로가 있으나 Flow/ToF accepted 의미로 재사용할 수 없다.
rtUpdate/rtPred/rtFinal 등 기존 진단 존재. 새 ekfHealthy는 의도적으로 만들지 않았다.

## A-6 전원/운용

pm.vbat float V, batteryLevel uint8 %, pm.state int8 enum:0 battery,1 charging,2 charged,3 lowPower,4 shutDown.
이 상태는 전원 task 주기로 갱신되며 5Hz 로그 요청이 센서 ADC 주기를 바꾸지 않는다.
supervisor.info uint16 bits 0 can-arm,1 armed,2 auto-arming,3 can-fly,4 flying,5 tumbled,
6 locked,7 crashed,8 high-level active,9 trajectory finished,10 high-level disabled,11 deck fault.
locked는 emergency 원인 식별과 같지 않다. 새 ddSafety.flags가 실제 motor permission과
combined emergency condition을 관찰한다. safety logic/Commander/PID 변경 없음.

## 근거 인덱스 (최종 수정본 라인; 원본은 명시한 HEAD)

| 경로/기능 | 소스 |
|---|---|
| Log TOC / blocks / packing | [src/modules/src/log.c:145]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/modules/src/log.c) |
| CRTP send queues | [src/modules/src/crtp.c:70]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/modules/src/crtp.c) |
| Radio transport | [src/hal/src/radiolink.c:48]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/hal/src/radiolink.c) |
| Worker scheduling | [src/modules/src/worker.c:84]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/modules/src/worker.c) |
| Float state logs | [src/modules/src/stabilizer.c:732]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/modules/src/stabilizer.c) |
| State compression | [src/modules/src/stabilizer.c:133]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/modules/src/stabilizer.c) |
| Quaternion compression | [src/modules/interface/quatcompress.h:34]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/modules/interface/quatcompress.h) |
| World velocity externalization | [src/modules/src/kalman_core/kalman_core.c:783]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/modules/src/kalman_core/kalman_core.c) |
| EKF R matrix | [src/modules/src/kalman_core/kalman_core.c:736]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/modules/src/kalman_core/kalman_core.c) |
| Frame axes | [docs/functional-areas/lighthouse/terminology_definitions.md:21]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/docs/functional-areas/lighthouse/terminology_definitions.md) |
| Flow task | [src/deck/drivers/src/flowdeck_v1v2.c:83]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/deck/drivers/src/flowdeck_v1v2.c) |
| PMW read | [src/drivers/src/pmw3901.c:218]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/drivers/src/pmw3901.c) |
| SPI completion | [src/deck/api/deck_spi.c:224]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/deck/api/deck_spi.c) |
| ToF read/restart | [src/deck/drivers/src/zranger2.c:65]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/deck/drivers/src/zranger2.c) |
| ToF range log | [src/modules/src/range.c:37]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/modules/src/range.c) |
| ToF status codes | [src/lib/vl53l1/core/inc/vl53l1_def.h:502]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/lib/vl53l1/core/inc/vl53l1_def.h) |
| Measurement queue | [src/modules/src/estimator/estimator.c:174]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/modules/src/estimator/estimator.c) |
| EKF task | [src/modules/src/estimator/estimator_kalman.c:217]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/modules/src/estimator/estimator_kalman.c) |
| EKF reset | [src/modules/src/estimator/estimator_kalman.c:375]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/modules/src/estimator/estimator_kalman.c) |
| Flow update | [src/modules/src/kalman_core/mm_flow.c:41]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/modules/src/kalman_core/mm_flow.c) |
| ToF update | [src/modules/src/kalman_core/mm_tof.c:28]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/modules/src/kalman_core/mm_tof.c) |
| Kalman bounds | [src/modules/src/kalman_supervisor.c:37]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/modules/src/kalman_supervisor.c) |
| Supervisor bitfield | [src/modules/src/supervisor.c:542]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/modules/src/supervisor.c) |
| Emergency conditions | [src/modules/src/supervisor.c:493]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/modules/src/supervisor.c) |
| Motor permission | [src/modules/src/supervisor.c:648]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/modules/src/supervisor.c) |
| Battery logs | [src/hal/src/pm_stm32f4.c:515]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/hal/src/pm_stm32f4.c) |
| Battery state enum | [src/hal/interface/pm.h:38]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/hal/interface/pm.h) |
| Health implementation | [src/modules/src/dd_health.c:8]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/src/modules/src/dd_health.c) |
| Build instructions | [docs/building-and-flashing/build.md:88]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/docs/building-and-flashing/build.md) |
