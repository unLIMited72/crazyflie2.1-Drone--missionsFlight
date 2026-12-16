# 공통 인지와 위치 추정 설계

PROPOSED 기본안은 Radio 상태 추종 + 비동기 visual correction 이다. 정확한 capture time 을 복원할 수 없는 조건에서는 정밀 보정을 보장할 수 없다는 것이 핵심 제약이다. CODE_VERIFIED 현재 gateway 는 native frame-associated state 를 publish 하며 새 설계와 다르다(01 부록).

## 1 좌표계와 상태의 의미

`T_A_B`는 B 점 좌표를 A 로 변환한다. map 은 경기장 배치 기준, odom 은 이륙 EKF 연속 local frame, body 는 FLU, camera 는 optical(+z 앞,+x 오른쪽,+y 아래)다. `T_map_camera=T_map_odom T_odom_body T_body_camera`. Marker 관측 `T_camera_marker`와 합쳐 landmark 를 map 으로 옮긴다. 관측된 marker 가 사전 지도와 독립적일 때에만 ego correction 근거로 쓴다. 같은 ego 로 만든 landmark 를 독립 anchor 처럼 다시 사용하여 covariance 를 이중 축소하지 않는다.

EKF 원점과 arena 원점, 이륙 yaw 는 각각 calibrate 한다. yaw bias 는 멀리 이동할수록 lateral error 를 키운다. Radio state 의 raw odom 을 시각 관측마다 teleport 시키지 않고 `T_map_odom`을 rate-limited 갱신한다. map correction 전후 기존 trajectory 를 무검증 이동시키지 않는다.

## 2 Camera Intrinsics

MEASURED: 자료는 160×160 mono8 이나 실제 crop/downsample config 와 calibration 은 없다. CODE_VERIFIED 현재 camera_sim.yaml 은 324×244, fx≈174.234, cx161.5, cy121.5 다. 단순 160/324 배율로 양 축을 바꾸는 것은 잘못이다. 알려진 crop origin(u0,v0)와 resize(sx,sy)가 있을 때에만 fx'=sx fx, fy'=sy fy, cx'=sx(cx-u0), cy'=sy(cy-v0)를 쓴다. 렌즈 왜곡은 새 intrinsic 과 함께 재검증한다.

공식 NanoCockpit HALF 설명은 02 의 링크 참조. 실제 binary version, full→half crop 위치를 확인하고 checkerboard/ChArUco 로 160 모드에서 직접 K,D 를 보정한다. exposure/gain/rolling or global shutter 특성, 카메라 장착 extrinsic, 진동에 따른 변형은 TO_BE_MEASURED. color 기반 M2 를 mono 에서 그대로 쓰지 않는다.

21×20cm 는 제작 외형이다. 검은 정사각 코드 변 길이는 UNKNOWN. 현재 직사각 rendering/PnP 는 simulator 가정이며 실물에는 자로 잰 code size 를 넣는다. 작은 marker 는 ID/중심 bearing 만 쓰고 pose 는 corner span·reprojection·view angle 조건을 통과할 때만 사용한다.

## 3 시간 결합 대안

| 방법 | 전제·수정 범위 | 장점 | 실패 조건 |
|---|---|---|---|
| 최신 Radio 상태 | 수정 최소 | 정지 관측시 단순 | 이동·회전/지연에서 체계적 bias |
| Ring buffer 보간 | frame capture Host 시각 또는 구간 필요 | 원 측정 시각의 pose 복원 | arrival 시각만 알면 해결 안 됨 |
| GAP8 capture tick+sequence | capture hook/protocol 수정 | frame identity 와 시점의 근거 | capture end 와 exposure midpoint 차이, clock mapping 필요 |
| clock offset/drift 추정 | 양방향 교환 또는 공유 trigger | clock domain 연결 | 편도 delay/queue 와 offset 분리 불가 |
| 명령 이력 보상 | 실제 실행·동역학 모델 필요 | 짧은 gap extrapolation | 명령=실제 운동 가정하면 실패 |
| fixed-lag EKF replay | timestamp·state covariance 이력 | 늦은 관측을 과거에 적용 | bounded delay 넘으면 복원 불가 |
| 시간구간 불확실성 | delay bound 측정 필요 | 시각 불명확성을 명시 | 상한 없으면 정밀 통과 자격 부여 불가 |

권고: 장기적으로 capture sequence(32bit 이상)+session+capture tick+exposure semantics 와 clock drift mapping 을 구현한다. 완전 ego payload 는 기본안에서 제거한다. 초기에는 camera-clock 없이 정지/저회전 관측과 경험적 delay bound 를 사용하되 bound 가 없으면 정밀 통과·terminal 을 허가하지 않는다. 최소 metadata 도 firmware 수정 권한/bootloader 가 필요하므로 이번에는 제안만 한다.

## 4 데이터 계약

| 제안 메시지 | 필수 필드 |
|---|---|
| RadioStateSample | boot/session, source_timestamp 및 domain, host_rx_monotonic, 각 field 의 epoch, pose/twist, quality, covariance 또는 unknown flag |
| CameraFrame | session, sequence 와 bit 폭, capture tick/domain/semantics, arrival·assembly 시각, exposure interval, image geometry/version |
| TimeAssociation | capture_host_interval [t_lo,t_hi], clock mapping version, interpolation bracket IDs, uncertainty, extrapolation flag |
| LandmarkObservation | ID·코너점·bearing·optional pose, covariance, confidence, frame identity, calibration version |
| NavigationEstimate | continuous odom, map alignment, state age, drift budget, valid_until, reason |

UNKNOWN covariance 를 zero 로 encode 하지 않는다. 단위는 m,s,rad 이며 raw Euler deg,ToFmm 를 ingress 에서 변환한다. Host steady time 은 duration/TTL 에, ROS time 은 recording/TF 에 사용하고 변환 epoch 를 명시한다. ROS clock jump 는 별도 session invalidation 대상이다.

```mermaid
flowchart LR
 Radio --> History[Source-time ring buffer]
 Frame --> Clock[Clock mapping or capture interval]
 History --> Association
 Clock --> Association --> Detector --> Innovation[Innovation gate]
 Innovation --> FixedLag[Past update and replay]
 FixedLag --> Map[Landmark map and map-to-odom]
 Map --> Goal[New goal revision]
 History --> Follower[Continuous trajectory follower]
 Goal --> Follower
```

## 5 시간 오차·추정 오차 예산

δp_time≈v δt, δθ≈ω δt, bearing 로부터 거리 r 의 lateral error≈r|ω|δt(작은 각 근사). 유효 measurement covariance 에 J_t σ_t² J_tᵀ와 ego·extrinsic·corner uncertainty 를 포함한다. bounded approach 에서는 covariance 대신 보수적 interval 도 허용한다. 오래된 영상은 capture 시점에 innovation gating 하고 fixed-lag 상태를 갱신한 후 현재까지 재전파한다. 현재 위치를 과거 target 으로 되돌리지 않는다.

Ring history 는 최대 delay+처리+재정렬 margin 보다 길게 설계하지만 길이 자체는 TO_BE_MEASURED 다. bracket 양쪽 상태 gap 이 허용을 넘으면 interpolation 거부; orientation 은 quaternion SLERP, velocity/position 은 실제 source epochs 로 보간한다. 과거 정보가 없으면 extrapolation covariance 를 증가시키고 terminal 사용을 거부한다. Radio 5Hz 이력은 고속 자세를 정밀 복원하기에 부족할 수 있다.

## 6 중복·역순·목표 변경

(session,sequence)가 같으면 dedup 하고 source reset 은 tracker/map 자격을 초기화한다. 8bit 만 있는 경우 추정 wrap-counter 를 진실로 확정하지 않는다. 순서 역전은 lag window 안에서만 갱신하고 window 밖 관측은 기록 후 폐기한다. 최근 arrival 이어도 capture-age upper bound 가 크면 fresh 관측이 아니다. frame age, detector age, transport age 를 구분한다.

새 목표는 goal revision 과 covariance 로 관리하고 실행 중 trajectory 변경은 jerk/acceleration·clearance 검증 후 원자적으로 교체한다. 처리 완료→router 송신→radio→firmware 적용 지연도 age budget 에 포함한다. 늦은 frame 가 이미 COMMITTED passage 의 경로를 즉시 꺾게 해서는 안 된다.
