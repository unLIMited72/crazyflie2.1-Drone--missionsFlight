# M1 전용 분리 기록

분리 원본: `$WORKSPACE/ros2_ws` (2026-11-17).
목표 경로: `ros2_ws`.
준비 경로: 원본 내부 `deliveries/ros2_ws_final`.

## 보존

- 기존 `cf_mission1` 실기체 ROS2 노드/브리지, Radio/Wi-Fi 수신, 추정/인지/유도/FSM 및 착륙 종료 처리.
- 활성 단일 마커 현장 설정과 경로, 카메라 파라미터, 이전 M1 경로 자료.
- 단일 마커 실제 실험 실행 기록 및 두 비행 분석 결과. 기록 폴더명만으로 실제 이륙 성공을 주장하지 않음.
- 기존 센서 검사/experimental override 선택. 미확인 설정을 true로 바꾸지 않음.

## 제외

`cf_competition`, 전체 경기장, competition 실행기/테스트/결과, CrazySim/MuJoCo 코드, simulation 펌웨어, 로버 및 M2/M3 로직, 원본 build/install/log/cache.

## 패키징 변경

- setup.py는 `cf_mission1`만 설치하고 competition 진입점을 제거.
- CLI의 simulate 선택 제거. 기존 M1 모의 운동 fixture 두 개는 테스트 전용 `tests/fixtures`로 이동하고 테스트 import/루트 경로만 조정.
- 실행기의 results 폴더 생성 보장.
- 상태 확인 도구가 실제 실행기와 같은 replanned 설정을 읽도록 정렬.
- `check_m1_config` 추가: 무선 연결 없는 활성 설정 확인.
- README와 실행/구성 문서를 새로 작성. 과거 분석은 docs/history에 명확하게 분리.

기존 실기체 제어 동작을 개선하거나 재튜닝하는 작업은 이번 분리에 포함하지 않았다. 비행 관련 모듈과 활성 설정은 원본 해시와 비교한다. 검증 결과는 `VERIFICATION.json`, 복사 무결성은 `COPY_MANIFEST.json`을 참고한다.

## 검증 범위

67개 기존 M1 회귀 테스트, 새 위치에서 카메라/경로/설정 로딩, ROS2 빌드를 수행했다. 자동 검사 중 실제 Radio/Wi-Fi 연결이나 비행 명령은 실행하지 않았다. 최종 경로 설치 후 그 위치에서 다시 빌드해야 하며, staging의 install 폴더를 재사용하지 않는다.
