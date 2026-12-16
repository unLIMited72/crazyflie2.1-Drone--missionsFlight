# 검증 보고서 — v0.2.1

정리 기준: 2026-11-16. 이번 문서 정리에서는 기존 시험 결과와 현재 파일을 대조했다. 새로운 비행·ROS/SITL 시험을 수행하거나 기존 자동 시험을 다시 실행한 것으로 보고하지 않는다.

## 1. 시험 기록

| 구분 | 사례 수 | 결과 |
|---|---:|---|
| `tests/test_editor.py` | 29 | 통과 |
| `tests/test_planning.py` | 52 | 통과 |
| 합계 | **81** | 실패·오류·건너뜀 0 |

근거: [pytest 로그](../outputs/test_results.log), [JUnit XML](../outputs/test_results.xml). 최신 로그의 실행 시간은 7.56초다. 시간은 해당 환경의 한 실행 기록이며 성능 상한이 아니다. ID 범위 등의 파라미터별 실행을 포함한 사례 수이며 실제 비행 횟수가 아니다. 개별 사례 목록은 [test_inventory.csv](evidence/test_inventory.csv)에 보존했다.

기록 환경은 Python 3.10.12, PySide6 6.12.0, pytest 9.2.0이다. 문서화 시 설치 환경 조회에서는 NumPy 2.2.6, PyYAML 6.0.3, Matplotlib 3.10.9를 확인했다. 이들은 현재 환경 관측값이며 모든 버전 조합의 호환성을 보장하는 lock 파일은 아니다.

## 2. 검증 범위

| 분야 | 확인한 내용 |
|---|---|
| 기본 경로 | 장애물 없는 직선, 순차 마커 관측점, 결정적 반복 결과 |
| M2 | 링 통과·높이/법선 변경, 기둥·벽 우회, 폐쇄 경계 실패, 좁은 Gate 거부 |
| 3D 안전 | 얇은 벽 관통 방지, 고도에 따른 장애물 여유, No-Fly, 강제 통과 구간 안의 장애물 거부 |
| 오차 | 기본 오차 적용 시 이전에 통과하던 링을 거부하는 사례 |
| M3 | 출발 전/이동/정지, 구간 속도, dwell, 꺾은선·왕복·반복, 예상 동적 충돌, 불가능 인계 시각 |
| 시간 궤적 | 위치·속도·가속도, Yaw 최단 차이와 연속성, 전체 M1~M3 CSV |
| 데이터 | 잘못된 크기·NaN·중복 이름·참조, JSON/YAML 왕복, 오래된 경로/무효 export 거부 |
| 변환 | 호모그래피 대응/역변환·퇴화 입력, 로컬 등록 및 epoch 거부 |
| UI | 실제 Qt 클릭·드래그·drop, 두 점 벽, 로버 경로 작성/취소, 순서 변경/거부, undo |
| 입력·상태 | ° 입력, 변경하지 않은 각도 정밀도 유지, 로버 표, 잘못된 숫자 callback 처리, 초안 저장, 비동기 계산, 결과 무효화 |
| 마커 | 모든 종류의 ID 범위, null·할당·해제, 이름과 ID 분리, 이동/복제 보존, CSV/JSON 반영 |
| v0.2.1 회귀 | 로버 삭제→소수 좌표 재배치→저장/재로딩, 실제 클릭/drop 재배치 후 경로 재그리기 |

GUI 시험은 `QT_QPA_PLATFORM=offscreen`을 사용했다. 화면 위젯과 이벤트는 실제로 실행하지만 데스크톱 compositor, XCB 시스템 의존성, 다양한 DPI·모니터·사용자 조작 전체를 검증하지 않는다. 초기 XCB 라이브러리 누락은 사용자 실행으로 발견되었고 별도 의존성 안내를 추가했다.

## 3. 샘플 수치

대상: `configs/beginner_arena.yaml`과 `outputs/mission_reference.*`. 지형과 경로는 가정한 예제이며 기본 마커 ID는 모두 미정이다.

| 항목 | 값 |
|---|---:|
| 표본 수 | 2,401 |
| 최종 시각 | 120.0s |
| M1 / M2 / M3 표본 | 456 / 406 / 1,539 |
| 표본 최대 속력 | 0.4968436778m/s |
| 표본 최대 가속도 크기 | 0.3998224627m/s² |
| 표본 최대 Yaw rate 절댓값 | 0.7960116521rad/s |
| 설정 속도 / 가속도 / Yaw rate 상한 | 0.5 / 0.4 / 0.8 (SI) |

분석 표의 최대값은 내보낸 표본의 관측값이다. 구간 사이 제한은 시간 보간 수식과 코어 시험을 근거로 하며, 표본 최대값만으로 실기체 동역학이나 실제 추종 성능을 증명하지 않는다.

| 명목 이벤트 | 시각(s) |
|---|---:|
| START | 0.00 |
| marker0 관측점 | 3.85 |
| marker1 관측점 | 7.65 |
| marker2 관측점 | 11.45 |
| gate12 중심 통과 | 18.95 |
| ring1 중심 통과 | 27.65 |
| gate23 중심 통과 | 39.25 |
| gate23 이탈 | 43.05 |
| 로버 추적 전환 | 120.00 |

마커 관측점 이벤트는 검출 성공 증거가 아니다. M3 최종점도 착륙점이 아니다. ID가 미정인 표본은 `target_marker_state=unassigned`이며 ID 0으로 바꾸지 않는다.

## 4. 산출물 일관성 대조

[수치 요약 JSON](../outputs/validation_summary.json)의 CSV/JSON/YAML/2D·3D PNG 해시 5개가 실제 파일과 모두 일치함을 확인했다. CSV 표본 수·시간·미션별 수·열 이름, JSON 설정 hash도 대조 대상이다. 설정 hash는 다음과 같다.

```text
2dfb3c16e9588e1f66c9c4d696e15255c693a032527516568b796b1a99b99d47
```

이번 문서화의 자동 대조 결과는 [documentation_audit.json](evidence/documentation_audit.json)에 기록한다. 원래 ROS2 소스 조사 목록 `source_inventory.json`은 별도 과거 조사 근거로 보존하며 새 코드의 hash 목록과 혼용하지 않는다.

## 5. 재현 명령

```bash
cd ros2_ws/drone_arena
./test.sh
./run.sh --output outputs/reproduced_reference.csv --plots
./run.sh --output outputs/reproduced_reference.json
../.venv/bin/python examples/read_reference.py outputs/reproduced_reference.csv
```

`test.sh`는 외부 ROS pytest 플러그인의 자동 적재를 막기 위해 `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`을 설정한다. GUI 표시 환경이 없어도 시험할 수 있도록 offscreen을 사용하며 Matplotlib 캐시는 쓰기 가능한 임시 경로를 사용한다. 기존 결과 파일은 test.sh 실행 시 갱신되므로 제출 근거를 보존하려면 실행 전에 로그와 XML을 별도로 보관한다.

## 6. 주장하지 않는 결과

실기체 비행 성공, 현재 프로그램의 ROS/MuJoCo 통합 성공, 실제 1m/s 이동 로버 착륙, ±30cm를 넘는 환경 오차 허용, 모든 가능한 배치의 경로 발견, 온라인 인지·Safety Guard의 성능은 검증하지 않았다. 기존 ROS2 프로젝트의 과거 실험 결과를 이 프로그램의 시험 결과로 합산하지 않는다.
