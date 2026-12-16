# 인수인계·운영 안내 — v0.2.1

## 1. 인계 범위

인계 대상은 `ros2_ws/drone_arena`의 독립형 오프라인 프로그램이다. 기존 ROS2 워크스페이스의 Radio·미션 제어 기능을 포함하는 통합 비행 배포본이 아니다. 현재 프로그램은 cflib/ROS를 실행하지 않고 지도와 참고 파일을 생성한다.

주요 진입점은 `run.sh`와 `python -m arena_planner`다. 소스 디렉터리 실행을 기준으로 검증했다. pyproject에 콘솔 진입점은 있지만 wheel에 외부 configs/maps가 포함되는 설치형 배포를 검증하지 않았으므로, 다른 PC에 옮길 때는 소스와 configs/maps를 함께 옮긴다.

## 2. 설치와 실행

현재 PC는 `$WORKSPACE/.venv`에 의존성이 설치되어 있다. run.sh는 기본 `../.venv/bin/python`을 사용하고 없으면 python3로 대체한다. 별도 환경에서는 다음과 같이 실행한다.

```bash
cd /path/to/drone_arena
python3 -m venv .venv
.venv/bin/python -m pip install numpy PyYAML matplotlib PySide6 pytest
ARENA_PYTHON="$PWD/.venv/bin/python" ./run.sh
```

네트워크·패키지 설치 권한은 해당 PC 환경을 따른다. Ubuntu XCB 실행에 `libxcb-cursor.so.0`이 없으면 `sudo apt install libxcb-cursor0`이 필요하다. offscreen 시험 통과만으로 데스크톱 런타임 라이브러리 설치를 확인할 수는 없다.

```bash
# GUI
./run.sh
# 지정한 지도
./run.sh --config configs/beginner_arena.yaml
# CSV와 그림
./run.sh --config configs/beginner_arena.yaml --output outputs/new_reference.csv --plots
# 지도·마커·경로를 한 파일로
./run.sh --config configs/beginner_arena.yaml --output outputs/new_reference.json
# 자동 시험
./test.sh
```

## 3. 운영 시 보존할 파일

편집한 지도 YAML/JSON, 선택한 배경 이미지, 생성한 CSV 또는 통합 JSON, 해당 생성 로그·시험 근거를 함께 보관한다. 초기 도면 이미지와 `calibration`의 대응점은 나중에 축과 축척을 확인하는 근거다. 현재 파일의 절대 background 경로는 다른 PC에 존재하지 않을 수 있으므로 옮긴 이미지 경로를 다시 지정해야 한다.

모든 장애물 마커 ID를 한 파일에 포함하려면 통합 JSON/YAML을 사용한다. CSV만 보관하면 방문하지 않는 기둥·벽의 부착 ID와 전체 지도 설정을 잃는다.

초안의 sequence가 비어 있어도 지도 저장은 가능하지만 궤적 생성은 실패한다. ID 미정은 null로 보존하며 실제 ID 0으로 대체하지 않는다. 실제 코드 번호가 정해지면 지도에서 별도로 입력한다.

## 4. 자주 발생하는 문제

| 현상 | 확인·조치 |
|---|---|
| Qt xcb plugin 오류 | `ldd .../PySide6/Qt/plugins/platforms/libqxcb.so`에서 not found 확인. 보고된 libxcb-cursor0 설치 후 실행 |
| 로버 재배치에서 좌표 불일치 | v0.2.1 수정 대상. 실행 중인 이전 창을 닫고 수정 소스로 다시 실행. 지도를 저장한 뒤 종료 |
| 경로가 없다는 메시지 | 시작/목표가 안전 여유 안에 있는지, 벽/링/문의 실제 치수와 연결 구조 확인. 격자 탐색의 한계와 물리적 폐쇄를 구분 |
| 링·문이 좁다고 거부 | 기본 여유 반경 약 0.690m를 포함한 내부 통과 공간 검사. 실측 근거 없이 오차를 줄여 통과를 강제하지 않음 |
| 추적 전환 시간이 너무 빠름 | rover handoff_time을 늦추거나 실제 입력을 수정. 명목 로버 출발 시간과 임무 시간을 함께 확인 |
| 로버 반복 경로 오류 | loop 마지막 점을 첫 점과 같게 하거나 왕복/한 번 이동으로 변경 |
| CSV 저장 버튼 비활성 | 현재 지도로 경로 계산 성공 필요. 지도 변경은 이전 결과 무효화 |
| 파일 생성 실패 후 같은 이름의 파일 존재 | 기존 성공 파일을 유지한 것일 수 있음. 최신 생성 성공 로그와 config hash 확인 |
| UI 수치 편집이 반영되지 않음 | 변경 적용 버튼 확인. 잘못된 입력은 원본 지도를 바꾸지 않고 오류를 표시 |
| 시험에서 ROS 플러그인 의존성 오류 | 직접 pytest 대신 test.sh 사용 또는 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 설정 |

## 5. 코드 변경 시 확인할 계약

- `model.validate()`는 계획/출력의 최종 입력 기준이다. GUI 편집을 위해 제공한 `require_mission=False`를 계획 실행에 사용하지 않는다.
- GUI의 ° 값을 그대로 파일 yaw에 저장하지 않는다. 입력 위젯만 도 단위이며 내부는 rad다.
- 위치 이동 시 Wall의 end와 Rover의 route가 함께 이동해야 한다. 로버 route[0]은 저장된 position[:2]와 일치해야 한다.
- 객체 이름 변경 시 sequence 참조도 갱신한다. 이름과 실제 marker_id를 혼동하지 않는다.
- 변경된 지도에 과거 계산 결과를 표시하거나 export하지 않는다.
- 장애물 모델이나 궤적 보간 변경은 정적·동적 충돌 및 강제 통과점 시험을 함께 검토한다.
- 새 온라인 연결부는 별도 패키지로 구현하고 owner/generation, TTL, epoch, 신선도와 좌표 변환을 유지한다.

## 6. 후속 개발 제안

아래는 미완료 작업 목록이지 현재 구현 범위가 아니다.

1. 실측 기반 기체 외형·카메라 장착·지형·Gate/Ring·좌표 등록 값 확정.
2. 부착 마커의 상대 위치/방향과 관측 결과를 연결하는 데이터 모델 및 인지 어댑터.
3. 기록된 센서 상태로 궤적 파일 소비·온라인 재계획·시간 변경에 따른 M3 재예측 시험.
4. 기존 ROS2 Mission Manager/Follower와의 어댑터. 별도 Safety Guard 및 실패/인계 계약.
5. 로버 조향·속도 변화/패드 외형 모델과 착륙 제약 검증.
6. 실제 데스크톱 사용성, 다양한 DPI/해상도와 설치형 배포 검증.
7. 필요 시 무정지 곡선·jerk 제한·추종 동역학 검증. 통과점을 유지한 상태에서 별도 비교 평가.

[문서 목차](README.md) · [현재 구현 보고서](IMPLEMENTATION_REPORT.md) · [연동 계약](ROS2_INTEGRATION.md)

## 7. 전달용 묶음

`outputs/drone_arena_handoff_v0.2.1.zip`에는 최신 문서, 관련 소스·시험·실행 스크립트, 기본 설정과 제공 도면, 샘플 궤적·화면·시험 근거를 `drone_arena/` 아래에 묶는다. `.venv`, 캐시, core dump, 사용자가 별도로 저장한 지도, 초기 UI 백업 ZIP은 포함하지 않는다. 초기 백업은 원래 작업공간의 `outputs/ui_v1_backup.zip`에 남아 있다. Python 의존성은 인수 PC에서 설치해야 한다. 묶음의 파일 목록과 SHA-256은 `docs/evidence/handoff_manifest.json`에 있으며 manifest 자신은 자기 hash 대상에서 제외한다.
