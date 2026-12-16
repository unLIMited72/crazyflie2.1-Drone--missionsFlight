# CSV 참고 궤적 및 후속 ROS2 연결 계약 — v0.2.1

이 문서는 기존 소스에서 확인한 계약과 **아직 구현하지 않은 연결부**를 구분한다. 이 프로그램은 ROS 메시지 발행·Radio 송신·모터 명령을 하지 않는다. 생성 파일은 미래 자율비행 프로그램이 읽을 오프라인 참고값이다.

## 한 파일로 읽기

CSV UTF-8, 첫 줄은 컬럼명이다. `examples/read_reference.py`는 표준 라이브러리만 사용하는 읽기 예시이며 실행기가 아니다. JSON/YAML 출력은 동일 샘플에 전체 configuration, path, warnings를 추가하여 자기완결적 기록으로 사용할 수 있다.

| 컬럼 | 단위/의미 |
|---|---|
| timestamp | 임무 시작 기준 상대 초; Unix/ROS/monotonic 절대 시각 아님 |
| x, y, z | arena 프레임 위치 m |
| yaw | rad, +X 기준 +Y 방향 양수. wrap하지 않은 연속 각도 |
| vx, vy, vz | arena 속도 m/s |
| yaw_rate | rad/s |
| ax, ay, az | arena 가속도 m/s² |
| mission_id, segment_id | M1/M2/M3 및 0부터 시작하는 기하 구간 |
| event_type | START, TRANSIT, OBSERVE_MARKER, APPROACH, CROSS_RING, CROSS_GATE, EXIT, WAYPOINT, HANDOFF_ONLINE_TRACKING |
| object_id | 지도상의 목표 이름. 실제 ArUco ID 또는 방문 순번과 다름 |
| target_marker_id | 실제 ArUco ID 0~49. 미정/미부착이면 CSV 빈칸 |
| target_marker_state | assigned=확인된 ID, unassigned=마커는 있으나 ID 미정, not_attached=마커 미부착 |
| frame_id | arena |
| status, flight_authorized | 항상 REFERENCE_ONLY, False |
| map_error_m | 지도 위치의 각 축 ± 오차 상한; 기본 0.30 |
| config_sha256 | 생성에 사용한 정규 JSON 설정의 SHA-256 |

이벤트는 도착 표본에 표시된다. 마커 도착 이벤트는 실제 검출 성공을 뜻하지 않는다. 관측 성공을 기다리느라 시간이 변하면 로버 인계 예측도 새로 계산해야 한다. 궤적은 이미 공중인 start 좌표에서 시작한다. 이륙/착륙 명령을 포함하지 않는다. 온라인 모듈은 행 단위 시각에 맞춰 비행을 강제하기보다 목표/제약/관측 전환의 참고로 사용해야 한다.

기본 CSV 간격은 최대 0.05초(20Hz). 마지막 구간은 지정된 인계 시각을 정확히 맞추기 위해 더 짧은 균등 간격일 수 있다. 속도·가속도는 5차 보간의 해석적 값이다. 행을 nearest-neighbor 명령으로 송신하면 연속성이 사라지므로 그대로 Radio 패킷으로 변환하지 않는다.

## 좌표 등록 — 동일한 frame 이름만으로 호환되지 않음

새 샘플은 X=폭 0..4, Y=길이 0..17, Z=위쪽이다. 기존 `layout_m1_three_markers.json` 등은 X=길이 0..17, Y=폭 −2..2를 사용한다. 두 지도의 실제 방향이 이 가정과 같다면 예시 변환은 `x_old=y_new, y_old=2−x_new, z_old=z_new, yaw_old=yaw_new−π/2`다. **현장 등록 전에는 이 변환을 확정값으로 사용하지 않는다.** 현재 자동 ROS layout 변환기는 구현하지 않았다.

로컬 추정기와 새 arena의 계약:

```
p_arena = Rz(yaw_registration) @ (p_local - local_origin) + arena_origin
v_arena = Rz(yaw_registration) @ v_local
p_local = Rz(yaw_registration).T @ (p_arena - arena_origin) + local_origin
yaw_arena = yaw_local + yaw_registration
```

`model.local_to_arena(..., epoch)`는 epoch 불일치 시 거부한다. CSV만으로 실제 로컬 등록을 결정하지 않는다. 외부 실행기는 현장 등록·프레임·epoch·카메라 장착 변환을 별도로 확인해야 한다. 기존 등록 JSON은 `arena_from_local_yaw_rad`, `source_epoch`, local_frame/arena_frame 필드를 사용하고, 새 설정은 `yaw`, `epoch`이므로 필드 변환이 필요하다.

## 연결 경계

| 경계 | 기존 실제 타입/Topic 및 주기 | 이번 제공/후속 작업 |
|---|---|---|
| Mission Planner → Mission Manager | MissionAuthority / MissionEvent / MissionStatus; manager .05s timer | CSV 이벤트·sequence 제공. owner/generation/task_index로 변환하는 어댑터는 미구현. CSV의 통과 이벤트를 TASK_COMPLETE 관측 증거로 취급하지 않음 |
| Trajectory Generator → Trajectory Follower | NavigationGoal; 공통 `/dd/navigation_goal`, 미션별 goal; 기존 follower .05s | 참고 위치/Yaw/feedforward/speed/acceleration 정보 제공. 실제 NavigationGoal에는 revision, generation, TTL, mission ownership을 런타임에서 부여해야 함 |
| Follower → Radio interface | `/dd/motion_setpoint` MotionSetpoint → 입력 어댑터 → `/dd/local_motion_setpoint`; .05s, TTL .15s 문서 계약 | 현 구현은 아무 Topic도 발행하지 않음. 기존 출력은 arena→local 속도 역변환 후 중립 명령이며 실제 CRTP 송신기 아님 |
| Radio State → State Estimator interface | `/dd/telemetry/blocks` TelemetryBlock, `/dd/sensor_health` SensorHealth → `/dd/navigation` VehicleNavigationState | 기존 블록 검증·epoch·등록을 유지. 원천 Radio 주기는 10/20/30/50Hz 후보로 문서화되어 있고 실측 보장값 아님. 입력 집계 timer .05s |
| Vision → Local Replanner | CompletedFrame → FrameStateSnapshot → Marker/Ring/Gate/Obstacle/RoverObservation; 영상 수신에 따른 비동기 | 새 planner는 vision subscription 없음. 새 관측으로 목표 위치/지도/인계 시각 재계획하는 연결부 필요 |
| Safety Guard → Manager | 기존 safety.py 결정 및 건강도/권한 검증 존재 | 별도 Safety Guard ROS 패키지는 후속 범위. offline 실패 사유를 운영 로그로 연결할 수 있으나 실시간 안전 판단을 대체하지 않음 |

기존 `MotionSetpoint`는 position setpoint가 아니라 `velocity_world`, `yaw_rate_radps`, `valid`, `hold`, `reason`, `source_epoch`, `issued_monotonic_s`, `valid_until_monotonic_s`를 가진다. CSV 위치를 이 메시지에 단순 복사할 수 없다. 기존 `NavigationGoal`의 POSITION/VELOCITY 모드 의미도 유지해야 한다.

기존 Radio 입력은 같은 PC CLOCK_MONOTONIC 수신 시각을 사용하고 attitude는 Body FLU→local XYZW quaternion이다. 새 CSV 상대 시각은 어댑터가 별도 임무 시작 monotonic 기준과 연결해야 한다. epoch reset, 오래된 센서, 권한 소유권, TTL 검사는 파일 읽기로 생략할 수 없다.

`HANDOFF_ONLINE_TRACKING` 이후에는 CSV 행이 없다. 온라인 M3 모듈이 로버 관측·상대속도·마커/패드 오프셋을 사용해 추적·착륙을 생성한다. marker_offset/pad_offset은 로버 로컬 좌표이며 heading으로 회전한다. 실제 패드 지지와 접촉 판정은 이번 프로그램이 판단하지 않는다.

## v0.2 UI와 부착 마커

화면 각도는 도(°)로 입력하지만 이 파일 계약의 yaw/yaw_rate는 rad/rad/s 그대로다. M1도 실제 ID를 0~5로 제한하지 않으며 이름·방문 순번으로 ID를 추정하지 않는다. 링·기둥·벽의 marker_id 필드 없음은 미부착, null은 부착/ID 미정, 정수는 실제 ID다. M1·로버는 항상 마커를 가진 대상으로 취급한다. JSON/YAML의 configuration에는 전체 객체 메타데이터를 담는다. CSV의 target_marker_id는 해당 경로 목표에 대한 정보만 담으므로, 기둥·벽을 포함한 전체 마커 지도를 함께 읽어야 한다면 JSON 또는 별도의 지도 설정을 사용한다. ID 미정으로 생성한 경로는 오프라인 기하 참고값이며 온라인 영상 식별 설정이 완료된 경로가 아니다.

[문서 목차](README.md) · [전체 설정 규격](CONFIGURATION_REFERENCE.md) · [검증 근거](VALIDATION_REPORT.md)
