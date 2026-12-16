# crazyflie2.1-Drone--missionsFlight

**Crazyflie 2.1 + Flow deck v2 + AI-deck 1.1** 기반 실내 드론 경기용 자율 비행 프로젝트입니다.
4 m × 17 m 경기장의 세 구간(M1 마커·게이트 → M2 사각 링 → M3 이동 로버 착륙)을
ROS 2 Humble 위에서 **호스트 PC의 영상 인지 + 무선 속도/높이 명령**으로 비행합니다.

| 구성 | 설명 |
|---|---|
| [`ros2_ws/`](ros2_ws/) | ROS 2 워크스페이스: M1/M2/M3 미션 노드, 미션 조정기, Radio·카메라 브리지, 실행 스크립트, 테스트 |
| [`ros2_ws/drone_arena/`](ros2_ws/drone_arena/) | 경기장 지도 편집기·오프라인 경로 플래너 (PySide6/PyQt5 GUI + CLI) |
| [`firmware/`](firmware/) | Crazyflie STM32 펌웨어 수정분(upstream 대비 패치), 설계 문서, 호스트 텔레메트리 도구 |
| [`camera/`](camera/) | AI-deck HM01B0 카메라 보정 스크립트·결과, GAP8 자동 노출 패치 |
| [`flight_tests/`](flight_tests/) | cflib 단독 비행·ToF 시험 스크립트와 측정 샘플 |
| [`docs/`](docs/) | 아키텍처 연구 문서(M1~M3 재설계) |

> ⚠️ **안전 고지** — 이 저장소의 일부 명령은 실제 ARM·이륙·비행 명령을 송신합니다.
> `ros2_ws/tools`의 `*_from_json.sh`는 기본값이 *오프라인 준비/검사*이며, 실제 비행은 `--fly` 또는 `fly_*` 스크립트를 명시해야 합니다.
> **단, [`flight_tests/`](flight_tests/)의 스크립트는 옵션 없이 실행해도 즉시 이륙·비행합니다.**
> 연구·개발용 코드이며 **전체 경기 무인 완주가 검증된 상태가 아닙니다**(아래 [개발 현황](#개발-현황) 참고).
> 반드시 안전망이 있는 공간에서, 수동 회수 절차를 준비한 상태로 시험하세요.

---

## 목차

1. [경기 개요](#경기-개요)
2. [하드웨어 구성](#하드웨어-구성)
3. [시스템 구조](#시스템-구조)
4. [저장소 구조](#저장소-구조)
5. [설치](#설치)
6. [사용법](#사용법)
7. [테스트](#테스트)
8. [펌웨어](#펌웨어)
9. [카메라 보정](#카메라-보정)
10. [개발 현황](#개발-현황)
11. [문서 안내](#문서-안내)
12. [기여자](#기여자)

---

## 경기 개요

```
 Y=0 m                 Y=5 m                 Y=10 m                         Y=17 m
  ┌─────────────────────┬─────────────────────┬──────────────────────────────┐
  │  M1                 │  M2                 │  M3                          │
  │  ArUco 마커 N개 방문  ▶ 사각 링 5개 순서대로 ▶ 도로·건물 사이를 주행하는     │ 4 m
  │  → 50×50 cm 개구부   │  통과 (ID 지정)      │  로버의 마커 패드에 착륙        │
  │  (M1→M2 게이트) 통과  │                     │                              │
  └─────────────────────┴─────────────────────┴──────────────────────────────┘
```

| 구간 | 과제 | 구현 위치 |
|---|---|---|
| **M1** (Y 0–5 m) | JSON에 정의된 0..N개의 ArUco 마커를 순서대로 접근·확인 후 M1→M2 개구부 통과·정지 | `cf_mission1` |
| **M2** (Y 5–10 m) | 사각 링 5개를 지정 순서로 통과 (링 위치·높이·크기·ID·마커 부착 관계는 편집기에서 설정) | `cf_mission2` |
| **M3** (Y 10–17 m) | 도로를 따라 움직이는 로버(ArUco 부착)를 탐색·추적해 패드 위에 착륙 | `cf_mission3` (+ `crazyflie_aruco_drop_test`) |

경기장 배치(마커 ID, 링·게이트 위치, 로버 경로 등)는 **지도 편집기에서 JSON으로 저장**하고,
비행 런타임은 그 JSON을 읽어 경로·과제 순서를 만듭니다. 마커 ID는 이름이나 방문 순서로 추측하지 않으며
미확인 ID는 `null`로 보존합니다.

## 하드웨어 구성

| 항목 | 사양 / 용도 |
|---|---|
| 기체 | Bitcraze Crazyflie 2.1 (STM32F405) |
| 위치 추정 | Flow deck v2 (PMW3901 광류 + VL53L1x ToF), 온보드 EKF |
| 카메라 | AI-deck 1.1 (GAP8 + HM01B0), **160×160 Mono8**, NanoCockpit Wi-Fi 스트리밍 |
| 통신 | Crazyradio PA / 2.0 — 기본 URI `radio://0/82/2M/E7E7E7E777` (편의 스크립트 일부는 `radio://0/80/2M`) |
| 호스트 | Ubuntu 22.04, Python 3.10, ROS 2 Humble |

기체 명령은 **hover setpoint** (`vx`, `vy` [m/s, heading 기준 수평축], `height` [m, 온보드 EKF Z], `yaw_rate`)
형식이며 Radio 직전에 yaw_rate를 deg/s로 변환해 `send_hover_setpoint`로 송신합니다.

## 시스템 구조

### 전체 데이터 흐름

```text
 ┌──────────────────────┐  JSON (지도+마커+링+로버+경로)
 │ drone_arena 편집기     │──────────────────────────────┐
 └──────────────────────┘                               ▼
                                         tools/*_from_json.sh  (오프라인 준비·검사)
                                         └─ prepare → bundle/ {reference.json, route.json, settings.json}
                                                               │ --fly
                                                               ▼
 ┌───────────────── ROS 2 (launch: m1.launch.py / m1_m2.launch.py / m1_m2_m3.launch.py) ─────────────────┐
 │                                                                                                      │
 │   cf_io_bridge ──/cf/telemetry/blocks, /cf/camera/image_raw, /cf/io/status──▶ mission1_node           │
 │       ▲  (Radio·카메라 단독 소유)                                              mission2_node           │
 │       │                                                                       mission3_node           │
 │       │                       /cf/m1/command, /cf/m2/command, /cf/m3/command        │                │
 │       │                                       ▼                                     │                │
 │       └──── /cf/trial/command ◀── mission_coordinator (명령 소유권 전환) ◀───────────┘                │
 │                                  /cf/mission/status, /cf/mission/land                                │
 └──────────────────────────────────────────────────────────────────────────────────────────────────────┘
        │ FlightGuard(최종 명령 검사) → cflib Radio
        ▼
   Crazyflie 2.1  ◀── NanoCockpit Wi-Fi 영상 ── AI-deck
```

### ROS 2 패키지 (`ros2_ws/src`)

| 패키지 | 실행 노드 (entry point) | 역할 |
|---|---|---|
| `cf_mission1` | `cf_io_bridge`, `mission1_node`, `mission1` (CLI) | **핵심 패키지.** Radio·카메라 I/O, 이륙→유도→착륙 수명주기(`m1_runtime`), 마커→게이트 과제 순서(`m1_sequence`), 마커/게이트 유도(`sequence_guidance`, `gate_guidance`), ArUco 인지·PnP(`perception`, `calibration`, `gate_board`, `gate_lines`), 착륙(`landing_guidance`, `landing_evidence`), 최종 명령 검사(`flight_guard`), 텔레메트리(`telemetry`, `radio`) |
| `cf_mission2` | `mission2_node`, `mission_coordinator` | 사각 링 기하·자세 추정·유도(`rings`, `square_pose`, `guidance`, `perception`), bundle 생성(`prepare`), 미션 간 명령 소유권 조정(`coordinator`) |
| `cf_mission3` | `mission3_node` | 로버 착륙 런타임(`plan`, `runtime`, `authority`, `shared_radio`), 선택적 도로 방향 증거(`road_alignment`) |
| `crazyflie_aruco_drop_test` | `experiment`, `analyze`, `replay` | 정지/이동 마커 접근·정지·투하 단독 실험 (DRY_RUN / MARKER_STOP_TEST / CONTROLLED_DROP_TEST), 펌웨어 착륙 클라이언트 |

### 주요 토픽

| 토픽 | 타입 | 발행 → 구독 |
|---|---|---|
| `/cf/telemetry/blocks` | `std_msgs/String` (JSON) | `cf_io_bridge` → 미션 노드 |
| `/cf/camera/image_raw` | `sensor_msgs/Image` (160×160 mono8) | `cf_io_bridge` → 미션 노드 |
| `/cf/io/status` | `std_msgs/String` | `cf_io_bridge` → `mission3_node` 등 |
| `/cf/m1/command`, `/cf/m2/command`, `/cf/m3/command` | `std_msgs/String` | 각 미션 → `mission_coordinator` |
| `/cf/trial/command` | `std_msgs/String` | `mission_coordinator`(또는 단독 M1) → `cf_io_bridge` |
| `/cf/navigation/state` | `std_msgs/String` | `mission1_node` → M2/M3 |
| `/cf/m1/status`, `/cf/m2/status`, `/cf/mission/status` | `std_msgs/String` | 과제 진행·`handoff_ready`·결과 |
| `/cf/mission/land`, `/cf/trial/land` | `std_msgs/Empty` | 착륙 요청 |

자세한 내용: [`ros2_ws/docs/ARCHITECTURE.md`](ros2_ws/docs/ARCHITECTURE.md)

### 지도 편집기·플래너 (`ros2_ws/drone_arena`)

마커·링·기둥·벽·통과 문·로버 경로를 마우스로 배치하고, 3D 충돌 검사(A*) + 5차 시간 보간으로
**참고 궤적(CSV/JSON/YAML)** 을 생성하는 데스크톱 프로그램입니다. 화면은 한국어, 방향은 도(°) 단위로 입력합니다.
모든 출력은 `REFERENCE_ONLY` 이며 기체에 직접 명령을 보내지 않습니다.

![R3 지도 편집 화면](ros2_ws/drone_arena/docs/images/r3_editor_full.png)

## 저장소 구조

```text
crazyflie2.1-Drone--missionsFlight/
├── README.md
├── LICENSE                       # MIT
├── NOTICE                        # 라이선스 예외 (펌웨어 패치 GPL-3.0 등)
├── requirements.txt              # 호스트 Python 의존성 (pip)
├── ros2_ws/                      # ROS 2 Humble colcon 워크스페이스
│   ├── src/
│   │   ├── cf_mission1/          #   M1 + 공통 I/O·인지·착륙
│   │   ├── cf_mission2/          #   M2 링 + mission_coordinator
│   │   ├── cf_mission3/          #   M3 로버 착륙
│   │   └── crazyflie_aruco_drop_test/
│   ├── drone_arena/              # 지도 편집기·플래너 (독립 실행 가능)
│   │   ├── arena_planner/        #   GUI·모델·경로 계획 소스
│   │   ├── configs/              #   예시 지도 (r3_arena.json, m1_m2_five_rings.json …)
│   │   ├── docs/  tests/
│   │   └── run.sh  test.sh
│   ├── config/                   # 정책(policy)·카메라 보정·기체 설정·저장된 경기장 JSON
│   ├── scenarios/                # 단일 마커 시험 경로·현장 설정 (settings.field.json)
│   ├── tools/                    # 실행/검사/분석 스크립트 (아래 표)
│   ├── tests/                    # pytest (실기체 명령 없음, 합성 fixture)
│   └── docs/                     # 운영·구조·시퀀스·비행 기록 문서
├── firmware/
│   ├── patches/                  # bitcraze/crazyflie-firmware@d794c5ca 대비 패치 4종
│   ├── variants/                 # 각 변형의 README·설계·검증 문서·verify 스크립트
│   ├── docs/                     # A4 Flow guard·텔레메트리·센서 상태 설계 문서
│   ├── telemetry_host/           # 호스트 텔레메트리 수신기·준비 상태 점검 도구
│   └── landing_flash_kit/        # 착륙 A 펌웨어 플래시 도구 (바이너리 제외)
├── camera/
│   ├── calibration/              # 실시간 체커보드 보정(watch.py)·검증·결과(K, D)
│   ├── perception_handoff/       # 보정 패키지: YAML/NPZ, 예제, 재현 스크립트, 문서
│   └── gap8_patches/             # aideck-gap8-examples 자동 노출 패치
├── flight_tests/                 # cflib 단독 비행·ToF 시험 + 샘플 CSV
└── docs/
    └── architecture_study/       # M1~M3 재설계 연구 문서 01–14
```

## 설치

### 1. 시스템 요구사항

- Ubuntu 22.04 LTS
- [ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) (`ros-humble-desktop` 또는 `ros-humble-ros-base`)
- Python 3.10
- Crazyradio PA/2.0 USB 권한 ([bitcraze USB 권한 안내](https://www.bitcraze.io/documentation/repository/crazyflie-lib-python/master/installation/usb_permissions/))

### 2. 저장소와 의존성

```bash
git clone https://github.com/unLIMited72/crazyflie2.1-Drone--missionsFlight.git
cd crazyflie2.1-Drone--missionsFlight

# ROS 2와 같은 시스템 Python을 사용합니다 (rclpy 호환).
sudo apt update
sudo apt install -y python3-pip python3-numpy python3-opencv python3-yaml python3-matplotlib \
                    python3-pyqt5 python3-pytest python3-colcon-common-extensions libxcb-cursor0
pip install --user -r requirements.txt     # cflib 등
```

- OpenCV는 **ArUco 모듈이 포함된 빌드**가 필요합니다. Ubuntu 22.04의 `python3-opencv`(4.5.4)는 포함되어 있습니다.
  pip로 설치할 경우 `opencv-contrib-python`을 사용하세요. 코드는 구버전(`cv2.aruco.detectMarkers`)과 신버전(`ArucoDetector`) API를 모두 지원합니다.
- 편집기 GUI는 PySide6를 우선 사용하고, 문제가 감지되면 PyQt5로 자동 대체합니다.
- cflib을 다른 가상환경에 설치했다면 `CFLIB_SITE_PACKAGES=/path/to/venv/lib/python3.10/site-packages`로 지정할 수 있습니다.

### 3. ROS 2 워크스페이스 빌드

```bash
cd ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select cf_mission1 cf_mission2 cf_mission3 crazyflie_aruco_drop_test
source install/setup.bash

./tools/check_m1_config     # 파일만 읽는 오프라인 설정 검사 (무선 연결·모터 명령 없음)
```

> 모든 `tools/` 스크립트는 `ros2_ws/` 기준 상대 경로로 동작합니다. 새 터미널마다 `source install/setup.bash`가 필요합니다.

## 사용법

### 1) 경기장 지도 만들기 — 편집기

```bash
cd ros2_ws/drone_arena
./run.sh                                     # GUI 실행 (ARENA_PYTHON=/path/to/python 로 인터프리터 지정 가능)
./run.sh --output outputs/mission_reference.json         # GUI 없이 기본 지도로 참고 궤적 생성
./run.sh --output outputs/mission_reference.csv --plots  # CSV + 2D/3D 그림
```

1. **새 지도** 또는 예시(`configs/r3_arena.json`, `configs/m1_m2_five_rings.json`, `configs/m1_m2_no_markers.json`)를 엽니다.
2. 왼쪽 도구에서 **마커 / 링 / 기둥 / 통과 문 / 로버 / 경유점**을 골라 배치하고, 오른쪽 속성에서 위치·방향(°)·크기·**실제 ArUco ID**를 입력합니다.
3. **방문 순서** 탭에서 M1 → M2 → M3 순서를 확인합니다. 로버는 항상 마지막(M3) 목표입니다.
4. **경로 계산** → 3D 보기/재생으로 확인 → 저장 창에서 **JSON**(지도 전체 + 모든 마커 정보 포함)으로 저장합니다.
   비행 런타임은 CSV가 아니라 이 **JSON**을 입력으로 사용합니다.

자세한 조작법: [`ros2_ws/drone_arena/README.md`](ros2_ws/drone_arena/README.md)

### 2) 비행 실행 — `ros2_ws/tools`

모든 `*_from_json.sh` 스크립트는 **인자 없이 `--fly`를 빼면 오프라인 준비·검사만** 수행하고
`results/<run>/bundle/`에 준비 결과를 남깁니다.

```bash
cd ros2_ws

# M1 단독: 마커 순회 → 게이트 통과 → 정지 → 착륙
./tools/m1_from_json.sh config/mission_reference_11_18_13_49.json --policy config/m1_gate_test.json        # 준비만
./tools/m1_from_json.sh config/mission_reference_11_18_13_49.json --policy config/m1_gate_test.json --fly  # 실제 비행

# M1 → M2 연속 (M1·M2·coordinator·I/O 4개 노드)
./tools/m1_m2_from_json.sh /abs/path/my_arena.json
./tools/m1_m2_from_json.sh /abs/path/my_arena.json --fly [--m1-mode direct|markers]

# M1 → M2 → M3 (로버 착륙 포함)
./tools/m1_m2_m3_from_json.sh /abs/path/my_arena_with_rover.json
./tools/m1_m2_m3_from_json.sh /abs/path/my_arena_with_rover.json --fly [--landing-backend firmware_a|host_pwm]
```

ROS launch를 직접 사용할 수도 있습니다 (`enable_flight` 기본값 `false`):

```bash
ros2 launch cf_mission2 m1_m2.launch.py reference:=... route:=... settings:=... \
     uri:=radio://0/82/2M/E7E7E7E777 camera_host:=aideck.local enable_flight:=true
```

비행 중 착륙 요청 (다른 터미널):

```bash
ros2 topic pub --once /cf/trial/land std_msgs/msg/Empty '{}'
```

### 3) `tools/` 스크립트 요약

| 분류 | 스크립트 | 동작 |
|---|---|---|
| 🛩 **실제 비행** | `m1_from_json.sh --fly`, `m1_m2_from_json.sh --fly`, `m1_m2_m3_from_json.sh --fly` | JSON 기반 M1 / M1→M2 / M1→M2→M3 실비행 |
| 🛩 **실제 비행** | `fly_m1_sequence`, `fly_marker0_experimental` | 준비된 M1 시퀀스 / 단일 마커(ID 0) 이륙·접근·착륙 시험 |
| 🛩 **실제 비행** | `aruco_drop_test.sh --fly` | 마커 정지·투하 실험 (DRY_RUN 모드도 실제 비행) |
| 📡 연결(비행 없음) | `run_m1_sequence`, `run_marker0_trial` | ROS I/O·미션 계산 실행, `enable_flight=false` |
| 📡 수신 전용 | `radio_preflight` | 10초 텔레메트리 수집 + 현장 상태 점검 (명령 송신 없음) |
| 🧮 오프라인 | `check_m1_config`, `check_m1_sequence`, `prepare_m1_sequence`, `plan_marker0.py`, `check_field_state.py`, `check_lower_approach.py` | 설정·경로 준비 및 검사 |
| 🔍 분석 | `navigation_log.py`, `replay_gate_perception.py`, `review_alignment_flights.py`, `review_m1_images.py`, `review_raw_tof_stop.py` | 비행 로그·영상 재생/분석, CSV 내보내기 |
| 🔧 유지보수 | `install_m1_m2_editor.py --destination DIR [--apply]` | 별도 `drone_arena` 체크아웃에 편집기 변경 적용 (해시 검사·백업) |

### 4) 설정 파일 (`ros2_ws/config`)

| 파일 | 내용 |
|---|---|
| `m1_gate_test.json` | M1 단독 정책 (현 시설 게이트 중심 높이 1.1 m 보정) |
| `m1_sequence.json`, `m1_m2_sequence.json`, `m1_id2_only.json` | 마커별 접근 거리·도착 범위, 연속 실행 정책, M3 선택 항목 |
| `camera_raw.json`, `calibration_history/` | 카메라 내부 파라미터(K, D)와 보정 이력 |
| `mission1.json` | 레거시 full-M1 현장 설정 템플릿 |
| `drone.json`, `mission_reference_*.json/csv` | 편집기에서 내보낸 경기장 JSON (날짜별 현장 배치) |

기체 현장 설정 기본값: `scenarios/marker0_approach/replanned_20261117/settings.field.json`

### 5) 비행 기록

실행마다 `ros2_ws/results/<종류>_XXXXXX/`에 `bundle/`(준비 결과), `commands.jsonl`(단계·목표·추정·명령·판정),
`io.jsonl`(텔레메트리·실제 송신 결과), 영상 등이 저장됩니다. 이 폴더들은 용량이 커서 `.gitignore`로 제외됩니다.

## 테스트

모든 자동 테스트는 **실기체에 명령을 보내지 않으며** 합성 센서/운동 fixture(`tests/fixtures`)를 사용합니다.

```bash
# ROS 2 미션 패키지 (ROS를 source하지 않아도 실행 가능)
cd ros2_ws
PYTHONPATH=src/cf_mission1:src/cf_mission2:src/cf_mission3:src/crazyflie_aruco_drop_test:drone_arena \
QT_QPA_PLATFORM=offscreen python3 -m pytest -q tests src/crazyflie_aruco_drop_test/tests

# 지도 편집기·플래너
cd ros2_ws/drone_arena
./test.sh      # = QT_QPA_PLATFORM=offscreen python -m pytest -v tests
```

정리 시점(2026-12-16) 결과:

| 대상 | 결과 | 비고 |
|---|---|---|
| `ros2_ws` (tests + drop test) | 604 passed / 9 failed / 2 skipped | 실패: `test_stop_pulse.py`(7), `test_m3_chain.py`(1), `test_mission_continuation.py`(1) — 정리 전 원본 워크스페이스에서도 동일하게 실패 |
| `drone_arena` | 125 passed / 1 failed / 2 skipped | `test_gate_takeoff.py::test_gate_too_small_still_rejected` — 원본에서도 동일 |
| skip 항목 | — | 비행 기록(`runs/`), R3 원본 지도(비공개) 기반 테스트는 파일이 없으면 자동으로 건너뜀 |

## 펌웨어

`firmware/patches/`의 패치는 모두 **[bitcraze/crazyflie-firmware](https://github.com/bitcraze/crazyflie-firmware) 커밋 `d794c5ca`** 기준이며 서로 독립적인 변형입니다(여러 패치를 겹쳐 적용하지 않습니다).

| 패치 | 변형 | 주요 내용 |
|---|---|---|
| `baseline_tof_guard.patch` | baseline_v2 | 텔레메트리 A~H + **ToF 급감(transient) 보호** (`tof_guard`), 센서 상태 모듈 `dd_health` |
| `landing_a.patch` | baseline_v2 + 착륙 추력 A/B | `landing_core`/`landing_thrust`, 모터 출력 0·disarm·재시작 금지 latch, 진단 `land.*` 로그 20개 |
| `m3_bridge.patch` | baseline_v2 + M3 | CrazyRadio AppChannel로 로버 패드 상대 위치·속도 수신(`m3_bridge`, `m3_protocol`), 패드 표면 보정(`m3_fusion`) |
| `a4_flow_guard.patch` | A4 | 광류 품질 가드·ToF 표면 인지 모델(`a4_fusion`, `tof_surface_model`), 저고도 Flow 분리, EKF 시작 계약 |

```bash
git clone https://github.com/bitcraze/crazyflie-firmware.git
cd crazyflie-firmware
git checkout d794c5ca081d19aa1e1bbcb6fd4a3711784fb8b1
git submodule update --init --recursive
git apply /path/to/crazyflie2.1-Drone--missionsFlight/firmware/patches/baseline_tof_guard.patch
make cf2_defconfig && make -j$(nproc)          # → build/cf2.bin
cfloader flash build/cf2.bin stm32-fw -w radio://0/82/2M/E7E7E7E777   # cfloader는 cflib에 포함
```

위 예시는 `baseline_tof_guard.patch`입니다. **M3 착륙을 기본값(`--landing-backend firmware_a`)으로 실행하려면 대신 `landing_a.patch`(프로파일 A)를 빌드·플래시**해야 합니다.

각 변형의 설계·빌드·플래시·검증 문서는 `firmware/variants/<변형>/` 와 `firmware/docs/` 에 있습니다.
**빌드된 펌웨어(`cf2_*.bin`, 디버깅용 ELF)는 [Release v1.0.0](https://github.com/unLIMited72/crazyflie2.1-Drone--missionsFlight/releases/tag/v1.0.0)에서 받을 수 있습니다.** 직접 빌드하지 않고 바로 플래시할 수 있습니다.
상세: [`firmware/README.md`](firmware/README.md)

## 카메라 보정

AI-deck HM01B0 160×160 영상의 내부 파라미터(K, D)를 6 cm 체커보드(5×4 내부 코너)로 보정했습니다.

```text
K = [[92.6744, 0, 79.8739], [0, 92.6162, 80.5760], [0, 0, 1]]   D = [-0.06966, 0, 0, 0, 0]
```

- 런타임이 사용하는 값: `ros2_ws/config/camera_raw.json`
- 보정 도구·결과·한계: [`camera/README.md`](camera/README.md)
- 카메라→기체 외부 변환은 장착 가정(전방 2.5 cm, 위 1 cm)이며 정밀 측정되지 않았습니다.

## 개발 현황

| 항목 | 상태 |
|---|---|
| M1 마커 → 게이트 통과 | 실비행에서 과제 완료 확인 (`m1_sequence_4VrXWE`: 마커 ID 0 접근 오차 약 8.3 cm, 게이트 통과·2초 정지, [기록](ros2_ws/docs/ARCHITECTURE.md)). 단, 착륙 중 `landing_negative_height_error`로 종료 → **과제 완료 ≠ 비행 성공** |
| M1 → M2 연속 | ROS 노드 체인 구현·실기체 시험 진행 |
| M1 → M2 → M3 | 오프라인 검증만 수행. 실제 전체 주행, 이동 로버 착륙은 **미검증** |
| 착륙 펌웨어 A/B | 빌드·오프라인 검사 완료, 실비행 검증 필요 |
| 카메라 보정 | 세션 간 초점거리 차이(약 87 px vs 95 px) 미해결 — 거리 정확도 확인 필요 |

알려진 문제와 할 일은 [Issues](https://github.com/unLIMited72/crazyflie2.1-Drone--missionsFlight/issues)에 정리되어 있습니다. 주요 과제: 마커→게이트 구간의 ALIGN/REACQUIRE 시간 단축(관측 후보 안정성), 착륙 종료 판정, 카메라 외부 변환 측정.
자세한 기록: [`ros2_ws/docs/FLIGHT_RECORDS.md`](ros2_ws/docs/FLIGHT_RECORDS.md), [`ros2_ws/docs/ARCHITECTURE.md`](ros2_ws/docs/ARCHITECTURE.md)

## 문서 안내

| 주제 | 문서 |
|---|---|
| 실행 순서·로그·종료 | [`ros2_ws/docs/OPERATIONS.md`](ros2_ws/docs/OPERATIONS.md) |
| 코드 구조·ROS 토픽 | [`ros2_ws/docs/ARCHITECTURE.md`](ros2_ws/docs/ARCHITECTURE.md) |
| M1 마커 순회 / 게이트 | [`M1_SEQUENCE.md`](ros2_ws/docs/M1_SEQUENCE.md), [`M1_GATE.md`](ros2_ws/docs/M1_GATE.md), [`GATE_PANEL_PERCEPTION.md`](ros2_ws/docs/GATE_PANEL_PERCEPTION.md) |
| M1→M2, M1→M2→M3 | [`M1_M2_SEQUENCE.md`](ros2_ws/docs/M1_M2_SEQUENCE.md), [`M1_M2_M3_SEQUENCE.md`](ros2_ws/docs/M1_M2_M3_SEQUENCE.md), [`M2_IMPORTED_METHODS.md`](ros2_ws/docs/M2_IMPORTED_METHODS.md) |
| 착륙 추력 펌웨어 사양 | [`BASELINE_V2_LANDING_THRUST_FIRMWARE_SPEC_KO.md`](ros2_ws/docs/BASELINE_V2_LANDING_THRUST_FIRMWARE_SPEC_KO.md) |
| 편집기 구조·알고리즘·데이터 규격 | [`drone_arena/docs/`](ros2_ws/drone_arena/docs/README.md) |
| 아키텍처 연구 (M1~M3 재설계) | [`docs/architecture_study/`](docs/architecture_study/) |

## 기여자

| GitHub | 담당 |
|---|---|
| [@unLIMited72](https://github.com/unLIMited72) | 프로젝트 리드, 시뮬레이션 환경 구성, 유도·제어 (경로 추종, 이륙·착륙, 미션 조정) |
| [@Carrot1ike](https://github.com/Carrot1ike) | M2 링 및 장애물 인지, 링·게이트 통과 |
| [@username1214](https://github.com/username1214) | ArUco 마커 인지, 문서 작성 및 자료 정리 |

## 라이선스

[MIT License](LICENSE) © 2026 unLIMited72

예외: `firmware/patches/`는 GPL-3.0인 crazyflie-firmware를 수정한 것이므로 GPL-3.0을 따릅니다.
`camera/gap8_patches/`는 aideck-gap8-examples의 라이선스를 따릅니다. ([NOTICE](NOTICE))

## 감사의 말

- [Bitcraze](https://www.bitcraze.io/) — Crazyflie, crazyflie-firmware, crazyflie-lib-python, aideck-gap8-examples
- [NanoCockpit](https://github.com/idsia-robotics/nanocockpit) — AI-deck 카메라 스트리밍
