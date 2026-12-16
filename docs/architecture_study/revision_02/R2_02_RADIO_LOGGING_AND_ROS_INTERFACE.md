# R2 Radio Logging 과 ROS 인터페이스

## 전송 후보와 byte 합

CODE_VERIFIED 로컬 cflib/crazyflie/log.py MAX_LEN=26, firmware log.c 는 block ID+24bit ms 시각을 붙인다. [공식 CRTP Log](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/crtp/crtp_log/)는 로그 값 영역을 26byte 로 설명한다. payload 와 무선 전송 총량을 구분한다.

| 블록 | 변수 | 값 byte | 역할 |
|---|---|---:|---|
|A Nav float|stateEstimate.x/y/z/vx/vy/vz|6×4=24|기본 local 위치·속도 |
|B Attitude|stateEstimate.qx/qy/qz/qw|4×4=16|회전변환 |
|B+ compact range|Quaternion+range.zrange|16+2=18|별도 ToF group 시 생략 |
|C Nav compressed|stateEstimateZ.x/y/z/vx/vy/vz|6×2=12|선택적 대역폭 절감 |
|D Body rates|gyro.x/y/z|3×4=12|p/q/r |
|E Health|range.zrange+motion.squal+motion.std+motion.outlierCount+pm.vbat+supervisor.info|2+1+4+1+4+2=14|센서·배터리·상태 |

필수 Nav+Quaternion+gyro 를 하나에 넣으면 24+16+12=52byte 로 불가하다. float 우선으로 단위·부호를 검증하고 측정 부하가 필요성을 보일 때만 C 를 쓴다. 압축은 동일값 재생/overflow·부호·timestamp 계약까지 테스트한다. sensor_quality_extension/SQ05 에 상세 diagnostics 분할과 합계가 있다.

## 주기 후보

| 목표 | 로컬 legacy 10ms period 계열의 요청 예시 | 의미 |
|---|---|---|
|5Hz|200ms|B 시험에서 해당 설정 관측;최대치 아님 |
|10Hz|100ms|낮은 부하, 보정 간격 큼 |
|20Hz|50ms|초기 비교 기준 후보 |
|30Hz|33.33ms 그대로 표현 불가|30ms 면 33.33Hz,40ms 면 25Hz;명시할 것 |
|50Hz|20ms|고부하 시험 후보;달성 미확인 |

로그 생산주기·firmware logger 요청·실수신·follower 명령주기를 별도 기록한다. firmware 의 millisecond V2 지원과 local cflib 의 period quantization 은 버전별 확인한다. Nav24+B16+D12 를 각각 20Hz, E14 를 5Hz 로 요청하면 값 1110byte/s, 패킷 65/s, ID/timestamp 만 260byte/s 를 추가해 1370byte/s 다(계산 예시). RF header/ACK/재시도/USB/명령은 빠져 있으므로 여유 대역폭이나 지연을 보장하는 값이 아니다.

## 공존 시험과 fail-closed

기체 연결 없는 자료 분석과 후속 승인된 bench/비행 시험을 구분한다. 단계별로 1 개 block→필수 block→health→diagnostics 를 추가하고 명령 동시 전송 조건에서 source interval,host interarrival,max gap,p95/p99 age,command enqueue/send/apply 지연과 누락을 측정한다. 실제 실행시각을 관측할 수 없으면 송신 시각을 apply 라고 표시하지 않는다. 로그 callback 가 새 값 없이 반복되는지 source timestamp/sequence 로 검사한다.

로그 누락은 해당 block age 를 증가시킨다. 연결됐다는 이유로 stale 상태를 usable 로 만들지 않는다. 재연결 시 bootstrap/TOC mismatch 와 EKF 원점 epoch 를 확인하고 이전 goal 을 재송신하지 않는다. 제어용 logging 을 진단용보다 우선하되 Radio 절대 우선순위가 이미 구현됐다고 가정하지 않는다.

## ROS 계약과 최소 변경

PROPOSED: `/vehicle/navigation_state`는 local frame position/velocity,Quaternion,source/receive timestamp per block,session,revision,availability 를 가진다. `/vehicle/body_motion`는 p/q/r, `/vehicle/sensor_health`와 diagnostics 는 validity/품질/이유를 별도로 제공한다. 거대한 single message 는 대역·변경·freshness 의미를 섞으므로 비추천이다. Frame snapshot 에서 필요한 최신 여러 block 을 묶는다.

현재 CrtpState 는 body velocity/rates/quaternion/EKFz/ToF/acc 를 제공하나 XY position 은 없다. VehicleState 도 z/world velocity/Euler/validity 만으로 XY position 을 운반하지 않는다. dynamic_drone_crtp_interfaces 에 새 Navigation 계약, crtp_adapter 에 stateEstimate block ingestion, autonomy 에 호환 adapter, camera_gateway 에 completion snapshot, marker/M2/M3 ingress 에 snapshot 소비가 최소 변경 대상이다. Guidance 가 firmware 변수 이름이나 compressed scale 을 직접 해석하지 않게 한다.

Source Timestamp 는 log packet 생성의 24bit ms 이며 sensor 별 sample epoch 와 같지 않다. Host receive 는 steady clock 이며 ROS publish stamp 와 다르다. 매 필드/group 에 age·numeric-valid·producer-known 을 명시한다. quaternion norm/NaN/단위/frame 오류는 거부한다. covariance/valid flag 미제공은 UNKNOWN 으로 유지한다.

## Stage A 와 Stage B

Stage A: 현재 제공 로그로 기본 항법과 ground quality monitor 를 구성한다. 별도 firmware 수정은 초기 필수 아님. Stage B: reset epoch,measurement sequence,ToF RangeStatus/sigma,Flow enqueue/accept/reject 와 동기 residual 를 추가한다. 별도 custom CRTP packet 은 원자성이 꼭 필요하고 version/CRC/호환성 비용을 감당할 때만 선택한다. 먼저 logging group 확장을 권고한다. 둘 다 같은 상위 ROS 계약의 availability 만 확장한다.
