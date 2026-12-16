# Phase A — 기존 프로젝트 조사 및 설계

조사일: 2026-11-16. 조사 대상: `$WORKSPACE/Drone/Dynamic_Drone_Missions_ROS2`. 기존 코드는 읽기만 수행했다. 새 프로그램은 쓰기 가능한 `ros2_ws/drone_arena`에 분리했다. ROS2 패키지 4개를 추가하는 대신 GUI/모델/경로/시간 궤적을 하나의 Python 배포 패키지 안에서 모듈로 분리했다. ROS2 환경과 기존 빌드 산출물에 의존하지 않는다.

## 실제 구조

| 경로 | 확인한 역할 |
|---|---|
| `ros2_ws/src/dd_interfaces` | ament_cmake 메시지 패키지. NavigationGoal, MotionSetpoint, VehicleNavigationState, TelemetryBlock, 각 미션 관측, 권한/이벤트 등 |
| `ros2_ws/src/dd_missions` | ament_python. 미션 유도/소유권/상태 등록/안전/ROS 노드. setup.py에 실행 진입점 등록 |
| `dd_missions/vendor/include`, `vendor/src/` 관련 소스 | 기존 C++ ArUco·링 인지와 Python ctypes 연결용 구성; 독립 GUI에 필요 없음 |
| `config/`, `missions/` | layout version 2 지도, 시뮬레이션 프로파일, 등록 설정, 운영용 미션 |
| `sim/`, `tools/`, `scripts/` | MuJoCo/ROS 실행, 지도 SVG preview, 빌드/시험/운영 도구 |
| `tests/` | 코어 단위시험 및 ROS 통신/권한/epoch/좌표계 시험 |
| `experiments/`, `results/`, `releases/` | 후보 실험·과거 결과·source_snapshot. 현재 소스와 혼동 금지 |
| `build/`, `ros2_ws/build`, `ros2_ws/install` | 생성물. 원본 구현 조사 대상과 분리 |

전체 소스 패키지는 `dd_interfaces`, `dd_missions` 2개다. `package.xml`/`setup.py` 기준 의존성은 rclpy, dd_interfaces, sensor_msgs, geometry_msgs, OpenCV, NumPy 등이다. 기존 실행기는 `drone.sh`다. 이번에는 기존 빌드·테스트·Radio 관련 실행기를 실행하지 않았다. 기존 시험 결과는 문서 기록으로만 인용한다.

## 기존 구현과 계획 구분

읽은 주요 근거: README, FROZEN_HOST_OPERATIONS_KO, RADIO_INTEGRATION_CONTRACT, RADIO_AND_FRAME_CONTRACT_KO, ROS_INTERFACES, FINAL_IMPLEMENTATION_REPORT, M3_IMPLEMENTATION 및 `docs/map_based_proposal/DYNAMIC_DRONE_MAP_BASED_MISSION_DESIGN.md`. 마지막 문서는 v0.1 **제안안**이라고 명시되어 있다. 그 요구사항을 이미 구현된 GUI로 간주하지 않았다.

현재 README와 동결 운영 문서에는 v29 M3 단독 1회 성공, 전체는 9/10 뒤 M3 중단으로 기록되어 있다. 과거 v22/v25 성공을 현재 버전의 안정성 증거로 합산하지 않는다. 기존 preview는 SVG이며 충돌/카메라 검증 GUI가 아니다. 실기체 Radio/Wi-Fi 입력은 후속 통합 대상이며 real-check는 비행 준비 완료를 선언하지 않는다.

| 기능 | 확인한 실제 소스 | 새 프로그램과의 관계 |
|---|---|---|
| M1 인지/유도 | m1.py, ros_nodes.py: ArUco/PnP, 광학→Body 축, 관측·유도 | 온라인 관측을 재구현하지 않음. 새 지도는 방향을 이용한 명목 관측 위치만 생성 |
| M2 Ring/Gate | ring.py, gate.py, ring_geometry.py, gate_path.py | 기존은 검출·관측 freshness·통과 유도. 새 모델은 3D 명목 형상과 오프라인 강제 통과 구간 |
| Pillar/Wall | obstacles.py, course_planner.py | 기존 2D 가시성 그래프 및 사각형 팽창과 목적 중복. 3D 링/고도 검사를 위해 독립 3D 코어 작성 |
| M3 | rover.py, terminal_guidance.py, terminal_nodes.py | 기존 관측 기반 추정/접근/하강/접촉 상태가 존재. 새 CSV는 온라인 추적으로 인계하고 끝남 |
| 좌표 등록 | frame_registration.py, registration_config.py | 동일한 rigid yaw+translation 계약 사용. 기존 파일을 import하지 않음 |
| Radio 상태 | input_adapter.py, input_blocks.py, state_contract.py | 이미 수신된 블록을 집계/검증. CRTP 수신/송신 백엔드가 아님 |
| 안전/소유권 | safety.py, ownership_nodes.py, layout_nodes.py | 현재 온라인 상태/건강도/TTL/epoch/owner 검사. 새 프로그램은 기하/시간 궤적 검사만 수행 |
| 지도 오차 | map_uncertainty.py, bounded_map.py, layout.py | 기존 version 2와 새 version 1 스키마는 다른 계약. 무변환 호환을 주장하지 않음 |

새 구현은 기존 GPL 패키지 코드를 복사하거나 런타임 의존하지 않는다. 기존 테스트의 의미와 인터페이스 계약을 조사한 뒤 독립 오프라인 계산을 구현했다. 조사한 소스와 메시지 목록/해시는 `evidence/source_inventory.json`에 기록했다.

## 설계 결정

`arena_planner/model.py`는 스키마/저장/좌표/호모그래피, `geometry.py`는 3D 충돌과 오차 여유, `planner.py`는 미션 목표 및 결정적 A*, `rover.py`는 시간별 경로 예측, `trajectory.py`는 시간 보간/재검증/내보내기, `editor.py`는 Qt 입력, `visualize.py`는 Matplotlib 렌더링이다. 코어는 Qt/ROS/cflib를 import하지 않는다.

| 후보 | 판단 |
|---|---|
| 2D Visibility Graph | 적은 다각형 장애물에 빠르며 기존에도 존재하지만 링 평면/고도와 직접 결합하기 어려움 |
| RRT 계열 | 일반 3D 가능하나 확률성·반복 재현·파라미터 의존이 있어 이번 작은 공간에는 제외 |
| 3D 균일 격자 A* | 결정적이며 법선/고도 변경에 동일 충돌 코어 사용 가능. 6-neighbor, 유클리드 heuristic, 제한된 탐색 횟수 선택 |

먼저 직선 전체 구간을 검사하고 충돌 시 A*를 사용한다. 모든 격자 간선과 shortcut을 동일하게 검증한다. 링/Gate 접근→중심→이탈은 우회 불가 구간이다. 격자 해상도로 좁은 통로를 찾지 못할 수 있으며 실패를 직선으로 대체하지 않는다. 최대 100,000 확장 제한을 넘으면 명시적 실패다.

장애물 signed distance는 원기둥, 유한 두께 벽, 상자, annular prism 링, 4개 box 프레임 Gate로 계산한다. 구형 기체+지도 오차로 보수화한다. 선분은 0.08m 이하 간격으로 평가하며 각 평가점에 간격의 절반을 추가 팽창한다. 거리 함수의 1-Lipschitz 성질을 이용해 점 사이 얇은 장애물 관통을 막는다. 경계는 convex box의 축소 영역으로 검사한다. No-Fly는 3D 축정렬 상자다. 일반 다각형 경기장/금지구역은 지원하지 않는다.

시간 궤적은 `s(u)=10u³−15u⁴+6u⁵`를 사용한다. `max(s')=1.875`, `max(|s''|)≈5.773503`로 속도·가속도 한계를 만족하도록 구간 시간을 정한다. Yaw도 최단 각도차로 같은 보간을 사용한다. 각 구간 끝에서 v=a=0이므로 연속성이 유지된다. jerk 한계나 무정지 spline 최적화는 구현하지 않았다.

로버의 각 선분 속도, 정지, once/loop/pingpong을 계산한다. 지정한 인계 시각의 마커 오프셋과 방향으로 목표를 생성한다. 마지막 구간을 길게 시간 배분해 인계 시각에 도착한다. 최소 도달 시간보다 이르면 실패한다. 시간별 드론–로버 차체/마커 mast의 보수적 충돌 검사를 적용한다. 로버의 실제 동역학, 시간 예측 오차, 패드 외형, 로버 자체의 장애물 회피는 별도 검증 대상이다.
