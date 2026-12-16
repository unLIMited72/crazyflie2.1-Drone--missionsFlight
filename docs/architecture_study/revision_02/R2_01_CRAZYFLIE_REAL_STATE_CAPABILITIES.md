# R2 Crazyflie 실제 상태 제공 능력

## 판정과 증거 수준

CODE_VERIFIED: **기본 위치·속도·자세는 STM32 firmware 수정 없이 CRTP Logging 으로 받을 수 있다.** 필요한 로그가 빌드된 estimator 와 TOC 에 있고 그 estimator 가 실제 활성화됐다는 조건이다. 현재 실기체에는 접속하지 않았으며 모든 변수의 현재 LIVE TOC 확인은 UNKNOWN 이다.

세 계층을 구분한다. (1) EKF 내부 계산 (2) LOG_ADD 로 공개된 CRTP 변수 (3) ROS 수신·저장·사용. `CrtpState.msg`와 `VehicleState.msg`에 XY 위치가 없는 것은 3 번의 계약 부족이지 1 번의 부재가 아니다. Revision1 의 해당 우려를 이 의미로 제한한다.

MEASURED: USB Extension B ZIP 의 radio_state.csv 에는 stateEstimate.x/y/z/vx/vy/vz 가 376 개 기록돼 있다. RECORDED_TOC: 같은 ZIP 의 C8D86C1E.json 에는 Quaternion, gyro, Flow 와 EKF covariance 로그도 있다. 샘플이 없는 항목은 TOC 존재만 확인된 것이다. 캐시의 firmware 와 현재 기체가 같다고 가정하지 않는다.

## 상태별 실제 정의

| 이름 | 로컬 타입·단위 | 원천·좌표계 | 초기 수신 후보 | 주의 |
|---|---|---|---|---|
| stateEstimate.x/y/z | 각 float32,m | state.position, EKF local world |20Hz 평가 시작 후보 | 경기장 절대 좌표 아님 |
| stateEstimate.vx/vy/vz | 각 float32,m/s | body velocity 를 R 로 회전한 world 출력 |20Hz 후보 | 내부 statePX 와 구분 |
| stateEstimate.roll/pitch/yaw | float32,deg | state.attitude | Quaternion 우선 | pitch legacy 부호 반전 |
| stateEstimate.qx/qy/qz/qw | float32,무차원 | body→local world quaternion |20Hz 후보 | XYZW 순서·정규화 검사 |
| stateEstimateZ.x/y/z | int16,mm | stateCompressed | 선택적 압축 |1mm 양자화·±32.768m 범위 |
| stateEstimateZ.vx/vy/vz | int16,mm/s | stateCompressed | 선택적 압축 | overflow·단위 변환 |
| kalman.stateX/Y/Z | float32,m | 내부 EKF 위치 |진단 | stateEstimate 와 중복 |
| kalman.statePX/PY/PZ | float32,m/s | **body 속도** |기존 계약 유지 시만 | P 를 position 으로 추론 금지 |
| gyro.x/y/z | float32,deg/s | filtered body angular motion |p/q/r,20Hz 후보 |π/180 변환 |
| acc.x/y/z | float32,G | body accelerometer specific force |진단 | ADC raw 나 world acceleration 아님 |
| range.zrange | uint16,mm | down range driver buffer |10/20Hz 후보 | EKF z·RangeStatus 와 다름 |
| motion.*,kalman_pred.*,kalman.var* | 타입별 상이 | flow driver/EKF 진단 |5Hz 부터 부하 평가 | freshness 와 의미를 분리 |
| pm.*,supervisor.* | 타입별 상이 | 배터리·상태 |5Hz 후보 |Estimator 전체 health 아님 |

항목별 코드 경로·줄·TOC 존재는 [SQ01 상세 Inventory](../sensor_quality_extension/SQ_01_SENSOR_LOG_INVENTORY.md)에 99 개 행으로 정리했다. 공식 [Logs](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/api/logs/) 및 [Estimator](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/sensor-to-control/state_estimators/)도 확인했다. 세부 단위는 공식 문구만 복사하지 않고 소스의 저장 변환과 대조했다.

## 소스 경로와 갱신

기준 프로젝트는 `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/`이다.

- `release/firmware_a4_v3/src/modules/src/stabilizer.c:687` 이후 stateEstimate 로그,777 이후 압축 로그.
- `src/modules/src/kalman_core/kalman_core.c:744`의 ExternalizeState: position 직접 출력, velocity=R×body velocity, acceleration body→world 와 Z 의 중력 제거, Euler pitch 부호 반전, Quaternion 은 반전 없음.
- `src/modules/src/estimator/estimator_kalman.c:119` predict100Hz,225 reset 처리. 이 schedule 은 CRTP 실수신 주기 보장이 아니다.
- `src/modules/src/log.c`의 TOC 와 log block 생성/타이머/packet, 로컬 cflib log.py 의 26byte 와 24bit ms timestamp.
- 실제 Flow Deck v2 경로는 `crazyflie-firmware/src/deck/drivers/src/flowdeck_v1v2.c`→zranger2 및 estimator queue. Frozen SITL 센서 backend 와 하드웨어 드라이버를 구분한다.

현재 fork 고정 commit 과 Frozen generated version 문자열은 SQ01 참조. live build config 와 estimator 선택은 읽기 전용 firmware 식별·TOC·parameter 조사로 후속 확인한다. 변수가 TOC 에 있어도 해당 producer 가 유효하게 갱신된다는 뜻은 아니다.

## Flow Deck 기반 local 위치의 한계

IMU 가 회전·가속 예측을 하고, Optical Flow 가 지면 상대 수평 운동, ToF 가 거리/높이 관련 측정을 제공한다. 외부 XY anchor 가 없으므로 이 상태는 추정 local odometry 다. Flow 가 없으면 IMU 기반 추측과 나머지 측정만으로 XY drift 가 증가할 수 있고, yaw bias·지면 texture·잘못된 거리 scale 이 XY 이동에 영향을 준다. 오차량은 아직 TO_BE_MEASURED 이며 반복 상대명령당 고정 cm 오차 같은 숫자를 만들지 않는다.

ToF 가 높은 표면으로 바뀌면 거리 scale 과 EKF Z 가 함께 변하고 Flow 변환에도 영향을 줄 수 있다. 움직이는 표면에서는 높은 squal 이어도 world 속도 bias 가 가능하다. 정지 상태도 drift 가 없다고 보장하지 않는다. 회전 오차 δψ가 경로길이 L 에 주는 횡오차는 작은 각도에서 약 Lδψ다(분석 근사).

Arena Map↔Local EKF 등록은 실제 이륙 pose 와 초기 heading 으로 설정한다. `p_map=R_map_ekf p_ekf+t_map_ekf`. reset/재부팅/추정원점 변화는 navigation epoch 를 바꾸고 trajectory·landmark qualification 을 무효화한다. 재등록 전 자동 RESUME 하지 않는다.

## A/B/C/D 질문에 대한 답

A: 표준 position/velocity/quaternion/gyro 는 기본 TOC 로 가능하다. B: 측정별 실제 sample/update sequence, Flow 실제 수락, ToF low-level validity, reset epoch 는 버전에 따라 추가가 필요하다. C: sensor driver→estimator queue→measurement update 경계에 diagnostic group 을 추가하고 기존 stateEstimate 의 의미를 바꾸지 않는 것이 합리적이다. D: Stage A/B adapter 모두 동일 Navigation/Health 계약을 출력하고 unavailable 필드의 availability 를 명시하면 상위 Guidance/FSM 변경을 최소화할 수 있다. 이번에는 추가하지 않았다.
