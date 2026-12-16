# 경기 당일 Config 와 모듈 구조

PROPOSED: 사람이 수정하는 YAML 을 schema validation 으로 읽고 immutable resolved JSON snapshot 으로 컴파일한다. YAML 은 주석과 단위설명에 유리하지만 타입/중복 key 문제가 있다. JSON 은 명확한 자료형·schema 지원에 유리하나 주석이 없다. ROS Parameter Server 는 노드별 전달에는 적합하지만 여러 노드 동시 원자적 변경의 유일한 원본으로 쓰기 어렵다. Scenario Profile 은 simulation/real/competition override 를 관리하되 숨은 상속을 펼쳐 검토해야 한다.

## 문서상의 Schema 초안

다음은 설계 예시이며 실행 설정 파일을 생성한 것이 아니다. UNKNOWN 값이 남은 실제 비행 profile 은 검증 실패해야 한다.

```yaml
schema_version: 1
profile: competition_day
frames:
  world: arena_map
  odom: takeoff_ekf
  body: FLU
  camera: optical
units: {length: m, time: s, angle: rad}
initialization:
  takeoff_pose_map: UNKNOWN
  heading_offset_rad: UNKNOWN
  estimator_origin_policy: measured_registration
camera:
  mode: mono160
  calibration_id: UNKNOWN
  exposure_timestamp_semantics: UNKNOWN
radio:
  firmware_version: UNKNOWN
  source_clock_domain: stm32_boot_ms
  log_blocks: UNKNOWN
flight_bounds:
  altitude_min_m: UNKNOWN
  altitude_max_m: UNKNOWN
  zones: [M1, M2, M3]
markers:
  dictionary: DICT_4X4_50
  print_outer_m: [0.21, 0.20]
  black_code_side_m: UNKNOWN
mission_sequence: [STARTUP, M1, GATE_1, M2, GATE_2, M3, CONTACT_VERIFY, DISARM]
obstacles: UNKNOWN
rover:
  nominal_speed_mps: 1.0
  maximum_speed_bound_mps: UNKNOWN
  acceleration_bound_mps2: UNKNOWN
  marker_to_pad_transform: UNKNOWN
safety:
  braking_acceleration_lower_bound_mps2: UNKNOWN
  timing_error_upper_bound_s: UNKNOWN
  uncertainty_policy: bounded_or_calibrated_covariance
```

외부 설정 구조는 arena/{geometry,frames,bounds,layout}, hardware/{vehicle,radio,camera}, perception/{aruco,ring,pillar,wall,rover}, guidance/{trajectory,m1,m2,m3,gate}, safety/{global,phase_limits}, profiles/{simulation,real_hardware,competition_day}이다. 지나친 파일 분할을 피하고 공통 schema 와 resolved snapshot 을 공유한다.

## 필수값과 검증

| 집합 | 필수값 | 거부 조건 |
|---|---|---|
| frame·unit | 부모·자식, 축, transform, 단위 | TF cycle, deg/rad 혼동, 잘못된 quaternion |
| Spawn·world | 실제 이륙 pose·heading·등록 증거 | 경기장 외부, 원점 미확정 |
| bounds | polygon, zmin/zmax, 측정오차 | 빈 영역, Gate 와 고도 모순 |
| marker | ID, black code side, pose, normal, role | 인스턴스 불명확, print/code 혼동 |
| obstacle | type, 크기, pose, 순서, staging/exit | 안전 개구부 소멸, 경로 충돌 |
| Gate | opening, 하단 바, normal, 접근측, 깊이 | 잘못된 접근 방향, 깊이 미확정 |
| rover | 경로, 속도·가속 bound, marker/pad transform | 지원면 부족, 도달 불가 |
| safety | drift·time·braking bound, 단계 정책 | 필수 미측정, NaN, 음수, 무한대 |

개별 waypoint 뿐 아니라 연결 segment 전체를 기체 swept envelope 로 검사한다. 관측 부족을 zero covariance 로 바꾸지 않는다.

## 현장 절차와 원자적 적용

```mermaid
flowchart TD
 Survey[현장 측정 ID 순서와 방향] --> Draft[YAML 입력]
 Draft --> Schema[Schema validation]
 Schema --> Geometry[좌표 단위 충돌 도달 가능성 검사]
 Geometry --> Preview[MuJoCo preview]
 Preview --> Review[Resolved diff와 설정 hash 확인]
 Review --> Preflight[실기체 preflight]
 Preflight --> Commit[Disarmed 상태에서 snapshot commit]
 Commit --> Ready[모든 노드 동일 hash 확인]
```

Geometry·마커 순서·카메라 보정은 비행 중 hot reload 하지 않는다. 정지된 기체의 disarmed 상태에서 검토한 snapshot 을 배포하고, 일부 노드만 ack 하면 rollback 또는 시작 거부한다. 비행 중 안전 속도 변경을 허용한다면 더 엄격해지는 방향만 별도 transaction 으로 처리한다. 재시작한 노드도 hash 가 다르면 owner lease 를 얻지 못한다.

현장에서는 순서가 있는 종이 점검표, 치수 측정, heading 등록, 코드 변 길이, Gate 하단 바, 로버 pad 지지점과 mast 를 확인한다. 인터넷 없이 쓸 수 있는 validator·preview·launch 와 필요한 의존성을 사전 배치한다. 일반적인 경기장 변경에는 재컴파일이 필요하지 않도록 한다.
