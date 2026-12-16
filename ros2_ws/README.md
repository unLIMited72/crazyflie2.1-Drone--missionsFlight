# Crazyflie M1·M2 워크스페이스

현재 주 실행 경로는 **JSON의 마커 목록 순회 → 선택적 마지막 게이트 통과 → 정지 확인 → 착륙·시동 종료**입니다. 마커 개수·ID·위치는 JSON에서 가져오며, 마커 없는 게이트 단독 시험과 마커만 있는 시험도 같은 런타임을 사용합니다. 별도 연속 실행기는 M1 개구부 통과 후 M2 사각 링 5개를 통과하고 착륙합니다. M3 4m×7m 도로·건물은 편집기에 복원되어 있습니다. M3 로버 착륙 노드(`cf_mission3`)와 [M1→M2→M3 실행 경로](docs/M1_M2_M3_SEQUENCE.md)도 포함되어 있으나, 오프라인 검증만 했고 실비행은 검증되지 않았습니다.

```bash
cd ros2_ws
# 하드웨어 연결 없는 준비·검사
./tools/m1_from_json.sh config/mission_reference_11_18_13_49.json --policy config/m1_gate_test.json
# 실제 ARM·이륙·비행
./tools/m1_from_json.sh config/mission_reference_11_18_13_49.json --policy config/m1_gate_test.json --fly
```

`m1_gate_test.json`은 현재 시설의 게이트 중심 높이를 1.1m로 보정하는 정책입니다. 다른 시설의 경로에는 해당 보정이 맞는지 확인해야 합니다. 내부 ROS 진입점은 `m1.launch.py`이며, 기존 단일 마커 실행기는 호환용으로 남아 있습니다.

`/cf/m1/status`는 JSON 과제 순서·진행·M1 완료 결과를 제공합니다. **과제 완료와 착륙·시동 종료 성공은 별도**입니다. M1 단독 실행은 게이트 완료 뒤 착륙합니다. 새 M1→M2 연속 실행에서는 `handoff_ready=true`로 제어권을 M2에 넘깁니다. [구조 및 M2 연결 지점](docs/ARCHITECTURE.md)을 참고하세요.

최신 실비행 `m1_sequence_4VrXWE`는 마커와 게이트 과제를 완료했으나 착륙 중 `landing_negative_height_error`로 종료했습니다. 전체 비행 성공으로 검증된 상태가 아닙니다.


## M1 → M2 연속 실행

수정 편집기: `cd drone_arena && ./run.sh`. 기본 M1·M2 구역은 각각 4m×5m입니다. 링 5개의 위치·높이·크기·ID·상하 마커 부착 관계를 편집한 JSON으로 실행합니다. M1 마커는 0개도 가능하며, `drone_arena/configs/m1_m2_no_markers.json`은 이륙 후 바로 개구부로 접근하는 예시입니다.

```bash
./tools/m1_m2_from_json.sh /절대경로/내_경기장.json       # 준비만
./tools/m1_m2_from_json.sh /절대경로/내_경기장.json --fly # 실제 비행
```

M1 / M2 / coordinator / 공통 IO를 별도 ROS2 노드로 실행합니다. [통합 사용법·구조·검증 범위](docs/M1_M2_SEQUENCE.md)에 외부 편집기 적용 방법도 설명했습니다. `drone_arena/configs/m1_m2_five_rings.json`은 실측 배치가 아닌 예시입니다.

## 설치 및 빌드

이 폴더의 최종 위치는 `ros2_ws`입니다. 이전 워크스페이스를 source하지 않은 새 터미널에서:

```bash
cd ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select cf_mission1 cf_mission2 cf_mission3 crazyflie_aruco_drop_test
source install/setup.bash
./tools/check_m1_config
```

`check_m1_config`는 파일만 읽으며 Wi-Fi/Radio 연결이나 모터 명령을 보내지 않습니다. Python 3.10, ROS2 Humble, numpy, OpenCV의 aruco, 실기체 연결에는 cflib가 필요합니다. 자세한 의존성은 [구성 설명](docs/ARCHITECTURE.md)을 참고하세요.

## 플래너 기반 다중 마커 M1

새 JSON/YAML 경로를 생성한 뒤 `tools/prepare_m1_sequence`로 준비하고 `tools/fly_m1_sequence`로 실행할 수 있습니다. M1 마커 순서·ID·위치를 가져와 순회하고, 게이트가 있으면 통과·정지까지 완료한 뒤 착륙합니다. 게이트가 없으면 마지막 마커에서 착륙합니다. 접근 거리는 원본 JSON을 따르고, 목표점의 기본 0.1m 범위에 들어오면 정지·대기 없이 다음 마커로 전환합니다. 접근 거리와 도착 범위는 `config/m1_sequence.json`에서 마커별로 변경할 수 있습니다.

입력 형식, 준비·검사·실행 명령과 지원 범위는 [M1 마커 순회 사용법](docs/M1_SEQUENCE.md)을 참고하세요. 기존 단일 마커 실행기는 아래와 같습니다.

## 기존 실기체 시험 실행

```bash
cd ros2_ws
./tools/fly_marker0_experimental
```

이 명령은 **실제 ARM·이륙·비행·착륙 명령을 송신**합니다. 현재 현장 설정과 기존 experimental 선택을 유지했습니다. 이전에 해제했던 영상 지연 검사나 Flow 필수 조건을 되살리지 않았습니다. 무선 주소와 카메라 주소를 바꿀 경우:

```bash
./tools/fly_marker0_experimental uri:=radio://0/80/2M camera_host:=aideck.local
```

현재 동작은 1m 수직 이륙 → 이륙 후 XY 원점 재등록(높이는 보존) → 즉시 계획 경로 접근 및 도착 영상으로 보정 → 마커 앞 약 1m 도착 조건을 약 1초 유지 → 수평 속도 0으로 하강 → 지면 판정 후 stop/disarm 확인입니다. 마커 중심은 이륙점 앞 2m, 높이 1.3m, 검정 테두리 바깥 치수는 21×20cm입니다.

활성 경로/설정은 `scenarios/marker0_approach/replanned_20261117/`의 `reference.json`, `settings.field.json`입니다. `confirmed_dimensions`와 `height1_marker1p3_stop1`은 과거 경로 및 회귀검사 자료입니다. 과거 문서의 5초 대기 수치는 현재 운용값이 아닙니다.

## 문서

- [실행 순서·로그·종료](docs/OPERATIONS.md)
- [코드·ROS 토픽·외부 의존성](docs/ARCHITECTURE.md)
- [분리 범위·변경 사항·검증](docs/MIGRATION.md)
- [실측 기록 인덱스](docs/FLIGHT_RECORDS.md)
- [착륙 종료 조건 수정 근거](docs/history/LANDING_REVIEW_U5DXD2_KO.md)

과거 비행 기록은 `results/marker0_flight_*`에 원본 바이트 그대로 보존했습니다. 자동 테스트는 실기체 명령을 보내지 않습니다. 테스트 전용 합성 센서/운동 fixture는 `tests/fixtures`에만 있으며, SITL이나 펌웨어 검증 결과가 아닙니다.
