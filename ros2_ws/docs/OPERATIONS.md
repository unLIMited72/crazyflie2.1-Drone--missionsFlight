# M1 실행 및 기록

## 파일 확인

`./tools/check_m1_config`로 활성 마커·경로·설정·카메라 치수를 확인합니다. 이 도구는 비행 허가를 판정하지 않습니다. 현장 설정의 `verified=false` 항목을 임의로 true로 바꾸지 않았고, 기존 `experimental.accepted_assumptions`도 보존했습니다.

## 실행 종류

| 명령 | 동작 |
|---|---|
| `./tools/check_m1_config` | 오프라인 파일 확인 |
| `./tools/radio_preflight` | 기존 외부 수신기로 Radio 텔레메트리 수집; 비행 명령 없음 |
| `./tools/run_marker0_trial` | ROS2 I/O와 미션 계산, 기본 `enable_flight=false`; Radio/Wi-Fi 연결은 수행 |
| `./tools/fly_marker0_experimental` | 현장 설정으로 실제 단일 마커 비행 |

일반 `tools/mission1 live --send-hover`는 이전 full-M1 **공중 인계** 경로이며 지상 이륙 시험용이 아닙니다. 기존 동작을 보존했지만 위 단일 마커 시험 실행기와 혼용하지 않습니다. 해당 legacy 경로에는 기존의 별도 검사들이 남아 있습니다.

## 비행 로그

매 실행마다 `results/marker0_flight_XXXXXX/`를 생성합니다.

- `commands.jsonl`: 단계, 목표, 추정값, 유도 명령, 최초 오류 및 착륙 판정.
- `io.jsonl`: 텔레메트리와 실제 송신 결과.

현재 로그의 도착/정지 판정과 실제 기체 접촉·모터 정지는 구분해야 합니다. 과거 U5DXD2에서는 stop 송신이 없었으며, 개선 후 오프라인 재생은 종료 조건 통과를 확인했습니다. 이후 실기체 모터 종료 성공을 이 재생만으로 단정하지 않습니다.

## 착륙 요청

미션이 동작 중일 때 별도 ROS2 터미널에서:

```bash
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
ros2 topic pub --once /cf/trial/land std_msgs/msg/Empty '{}'
```

이는 미션에 착륙을 요청합니다. 통신/상태 상실에서도 착륙을 보장하는 별도 비상 제어기는 아닙니다. Ctrl+C는 프로그램을 종료하므로 정상 착륙 완료와 동일하게 취급하지 않습니다.

## 자동 검사

```bash
PYTHONPATH=src/cf_mission1:src/cf_mission2:src/cf_mission3:src/crazyflie_aruco_drop_test:drone_arena QT_QPA_PLATFORM=offscreen python3 -m pytest -q tests src/crazyflie_aruco_drop_test/tests
```

센서 fixture와 로그 기반 검사는 오프라인이며 기체 연결을 만들지 않습니다.
