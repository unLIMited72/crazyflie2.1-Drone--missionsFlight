# 현재 M1 공통 실행 구조

공식 사용자 진입점은 `tools/m1_from_json.sh`입니다. JSON 준비와 검사를 마친 bundle을 `m1.launch.py`로 실행합니다. 기존 명령은 그대로 사용할 수 있습니다.

```text
JSON → sequence.prepare / Reference → M1Runtime
                                      ├─ M1Sequence: 마커 N개 → 마지막 게이트의 순서·완료 결과
                                      ├─ M1Guidance: 경로 + SequenceGuidance / GateGuidance
                                      ├─ HostEstimator / Perception: 상태·영상 관측
                                      └─ LandingDescent / LandingEvidence: 착륙·지상 증거
           ROS 명령 → FlightGuard → Radio → 기체
```

| 파일 | 책임 |
|---|---|
| `m1_runtime.py` | 공통 이륙·유도·착륙 수명주기, 수신 회복, 과제 완료 연결 |
| `m1_sequence.py` | JSON 경로 순서의 마커·게이트 목록, 관측 증거를 갖춘 완료, M1 결과 |
| `m1_guidance.py` | 동일 경로에서 마커와 게이트 유도기 선택 |
| `sequence_guidance.py`, `gate_guidance.py` | 각각의 상대 위치 보정과 접근·통과 조건 |
| `landing_guidance.py`, `landing_evidence.py` | 하강 목표와 지상 확인 분리; 지상 확인은 송신 가드와 공유 |
| `flight_guard.py`, `ros_bridge.py` | 독립적인 최종 명령 검사와 실제 송신 |
| `ros_launch.py`, `launch/m1.launch.py` | 공통 ROS 실행 정의 |
| `trial.py`, `launch/marker0_trial.launch.py` | 이전 도구 호환용 별칭; 별도 비행 구현이 아님 |

## 완료 계약과 M2 개발 지점

각 마커는 영상 접근 증거로, 게이트는 평면 통과와 정지 유지 증거로 순서대로 완료합니다. 경로상 회피 경유점은 유도기가 그대로 따라갑니다. 마커 개수 0/1/복수 및 ID 변경에 대해 순서 관리자는 동일합니다. 실제 시험의 여러 마커→게이트 검증도 유지합니다.

런타임은 모든 과제를 마치면 `M1_COMPLETE` 이벤트를 한 번 생성합니다. 매 명령 로그의 `m1_status`와 ROS `/cf/m1/status`에 다음을 제공합니다.

- `task_count`, `completed_count`, `active_task`, `tasks_complete`
- `flight_phase`, `flight_success`, `fault`, `abort_reason`
- `result`: 완료 과제, 완료 시각(host monotonic), 상태 epoch·frame, 추정 arena/odom 위치·yaw·속도·onboard 높이·Flow 상태·휴리스틱 위치 오차
- `disposition=land`, `handoff_ready=false`: 현재 종료 정책

상태 토픽은 변경 즉시, 동일 내용이면 1초 간격으로 발행합니다. 비행 명령의 20Hz 루프와 전체 로그 기록은 유지합니다.

**M2 연결은 아직 자동 실행되지 않습니다.** 향후 상위 미션 관리자가 `M1_COMPLETE` 결과를 받고, 현재 센서 상태·좌표 epoch·연결 경로·정지 상태를 다시 확인한 뒤 비행 명령 소유권을 관리해야 합니다. 완료 시점의 위치는 EKF/host 추정이며 실측 진실값이 아닙니다. 현재 `handoff_ready=false`를 무시해 M2를 시작하면 안 됩니다. M1의 기본 착륙을 대체하는 handoff 종료 정책과 그 독립 송신 가드 검증이 추가로 필요합니다.

## 최신 비행과 최적화 우선순위

`4VrXWE`는 ID 0 접근(목표 오차 약 8.3cm), 게이트 통과, 2초 정지까지 완료했습니다. 그러나 착륙 3.75초 뒤 -9.25cm 높이 오차로 FAULT였으며 정상 시동 종료는 확인되지 않았습니다. `tasks_complete=true`와 `flight_success=false`를 구분하는 실제 사례입니다.

마커 완료 후 게이트 commit까지 28.95초 중 ALIGN 약 11.6초, REACQUIRE 약 15.2초였습니다. 전체 시간을 줄일 가장 큰 후보는 이 구간의 관측 후보 안정성과 마커→게이트 진입 자세입니다. 게이트 정상 후보의 법선/중복 사각형 거부 원인을 먼저 확인해야 하며, 실제 근거 없이 정렬 임계값을 완화하지 않습니다. 이번 정리는 속도·제동·착륙 안전 조건을 바꾸지 않습니다.

---

아래는 이전 배포 구조의 참고 기록입니다. 현재 진입점과 모듈 소유권은 위 설명이 우선합니다.

# 구성 및 의존성

## 실기체 실행 경로

`fly_marker0_experimental → run_marker0_trial → marker0_trial.launch.py`

- `ros_bridge.py`: Radio 수신, NanoCockpit Wi-Fi 영상 수신, 명령 송신, I/O 기록.
- `ros_node.py`: 미션 계산 및 ROS2 연결.
- `trial.py`: 단일 마커 이륙·접근·대기·착륙 FSM.
- `telemetry.py`: Host 속도 적분, EKF reset/시각/상태 처리.
- `perception.py`, `calibration.py`, `geometry.py`: 160×160 Mono8 ArUco 인식, 직사각형 PnP, 좌표 변환.
- `flight_guard.py`, `safety.py`: 기존 명령 송신·착륙 판정.
- `mission.py`, `runtime.py`, `reference.py`: 기존 일반 M1 순차 마커·게이트 코드 및 경로 파서.

출력은 기체 heading 기준 vx/vy [m/s], onboard EKF Z 기준 height [m], yaw_rate [rad/s]이며 Radio 직전에 yaw 단위를 deg/s로 변환합니다. 카메라는 전방 2.5cm, 위 1cm 장착 가정을 사용합니다. 원시 EKF XY 위치를 그대로 지도 위치로 사용하는 구조가 아닙니다.

## ROS2

| 토픽 | 타입 | 역할 |
|---|---|---|
| `/cf/telemetry/blocks` | std_msgs/String | Radio 상태 이벤트 |
| `/cf/camera/image_raw` | sensor_msgs/Image | 160×160 mono8 |
| `/cf/trial/command` | std_msgs/String | 단일 마커 유도 명령 |
| `/cf/trial/land` | std_msgs/Empty | 착륙 요청 |
| `/cf/io/status` | std_msgs/String | I/O 상태 |
| `/cf/m1/hover_proposal` | std_msgs/String | 기존 일반 M1 모드 제안 |

## 외부 의존성

- `/opt/ros/humble`: ROS2, colcon 및 메시지 패키지.
- cflib: 현재 Python에서 없으면 기존 `$WORKSPACE/crazyflie_firmware/telemetry_test/.venv/lib/python3.10/site-packages`를 참조하는 동작 보존. 이 배포본은 해당 환경을 복사하지 않습니다.
- `tools/radio_preflight`: 위 firmware 폴더의 `.venv/bin/python`과 `dd_telemetry_receiver.py` 필요.
- `tools/plan_marker0.py`: 새 경로 생성에 `ros2_ws/drone_arena` 필요. 이미 생성된 경로로 비행할 때는 플래너 실행이 필요하지 않습니다.
- 카메라 보정 이력에는 원본 자료 경로가 남아 있습니다. 실제 비행은 배포본 안의 `config/camera_raw.json`을 사용합니다.

기존 `ros2_ws/install`에 의존하지 않도록 새 워크스페이스에서 다시 빌드합니다. 이전 build/install/log 디렉터리와 symlink는 배포하지 않습니다.
