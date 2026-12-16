# 문서 안내 — 드론 경기장 플래너

현재 v0.4.0: [R3 통합·사용법·검증](R3_UPGRADE.md). 이전 v0.3.0 기록: [사진 기반 M3 가상 지도](PHOTO_ARENA_UPDATE.md). 아래 목록과 종합 보고서는 v0.2.1 기준 기록이며 최신 변경은 이 문서를 우선한다.

아래 과거 문서 목록의 정리 기준: 2026-11-16. 당시 애플리케이션 버전은 **0.2.1**, 지도·궤적 데이터의 `version`은 **1**이다. 현재 프로그램은 오프라인 참고 궤적 생성기이며 실제 기체 제어 프로그램이 아니다.

## 목적에 따라 읽기

| 목적 | 문서 | 주요 내용 |
|---|---|---|
| 전체 개발 결과를 보고하거나 검토 | [종합 구현 보고서](IMPLEMENTATION_REPORT.md) | 목표, 구현 범위, 결과, 한계, 후속 과제 |
| 처음 실행하거나 지도 편집 | [사용자 매뉴얼](../README.md) | 실행, 마우스 조작, M1/M2/M3 입력, 오류 안내 |
| 계산 방식과 코드 구조 이해 | [구조·알고리즘 설명](ARCHITECTURE_AND_ALGORITHMS.md) | 모듈 분리, 좌표, A*, 충돌, 오차, 시간 궤적 |
| 설정 파일을 읽거나 다른 프로그램에서 활용 | [설정·데이터 규격](CONFIGURATION_REFERENCE.md) | 객체 필드, 마커 ID, 로버 시간·오프셋, 출력 선택 |
| 시험 근거와 재현 방법 확인 | [검증 보고서](VALIDATION_REPORT.md) | 81개 시험 기록, 샘플 수치, 해시 대조, 검증 한계 |
| 기존 ROS2에 후속 연결 | [CSV·ROS2 연동 계약](ROS2_INTEGRATION.md) | 메시지, frame, 시간, 주기, 미구현 어댑터 |
| 다른 개발자에게 인계 | [인수인계·운영 안내](HANDOFF.md) | 설치, 파일 위치, 재현 명령, 문제 해결, 유지보수 |
| 변경 이유와 수정 내역 확인 | [변경 이력](CHANGELOG.md) | v0.1.0 → v0.2.0 → v0.2.1 |

권장 순서: **종합 보고서 → 사용자 매뉴얼 → 구조·알고리즘 → 데이터 규격 → 검증 보고서**. 실제 연동 담당자는 ROS2 계약과 인수인계 안내까지 확인한다.

## 참고 자료와 이력

- [기존 프로젝트 조사 및 초기 설계](PROJECT_SURVEY_AND_DESIGN.md): 기존 ROS2 워크스페이스를 읽기 전용으로 조사한 기록. 현재 UI 설명서는 위 사용자 매뉴얼을 사용한다.
- [UI 재개발 상세 기록](UI_REDESIGN_REPORT.md): 초보자용 화면, 도 단위 입력, 부착 마커, 로버 재배치 수정 과정.
- [v0.1 구현 보고서 원본 보존](history/IMPLEMENTATION_REPORT_v0.1.md): 과거 기능·시험 수를 기록한 역사 자료. 최신 기능·시험 수와 혼합하지 않는다.
- [기존 ROS2 소스 조사 목록](evidence/source_inventory.json), [문서화 근거 대조 결과](evidence/documentation_audit.json), [시험 목록](evidence/test_inventory.csv).

## 바로 확인할 산출물

- [과거 v0.2.1 지도 샘플](../configs/beginner_arena.yaml): 마커 ID 미정, ±30cm 오차 포함.
- [참고 CSV](../outputs/mission_reference.csv): 120초·2,401표본의 시간 궤적.
- [통합 JSON](../outputs/mission_reference.json): 전체 지도·마커 정보·경로·시간 궤적.
- [2D 그림](../outputs/mission_reference.2d.png), [3D 그림](../outputs/mission_reference.3d.png).
- [지도 편집 화면](../outputs/editor_v2_map.png), [마커 속성 화면](../outputs/editor_v2_marker.png), [결과 화면](../outputs/editor_v2_result.png).
- [시험 로그](../outputs/test_results.log), [JUnit XML](../outputs/test_results.xml), [수치 요약](../outputs/validation_summary.json).

CSV는 궤적 중심이며 모든 장애물 메타데이터를 포함하지 않는다. **지도와 모든 부착 마커까지 한 파일로 전달하려면 통합 JSON/YAML을 사용한다.** 모든 산출물은 `REFERENCE_ONLY`이며 비행 권한을 부여하지 않는다.
