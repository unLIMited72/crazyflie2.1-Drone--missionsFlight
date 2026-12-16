# 설정·데이터 규격 — 애플리케이션 v0.2.1 / 스키마 version 1

이 문서는 현재 Python 검증기와 출력 형식을 설명한다. 별도 JSON Schema 파일이 아니라 [`model.validate()`](../arena_planner/model.py)가 실제 검증 기준이다. 초보 사용자는 [GUI 매뉴얼](../README.md)을 사용하면 된다.

## 1. 파일 선택

| 파일 | 용도 |
|---|---|
| `configs/beginner_arena.yaml` | 현재 기본 샘플. 모든 마커 ID가 미정인 가상 배치 |
| `configs/sample_mission.yaml` | 초기 예제. 일부 가상 마커 ID가 지정되어 있음. 실측 ID가 아님 |
| `configs/default_arena.yaml` | 초기 기본 예제 보존. 현재 GUI 기본 파일과 구분 |
| `configs/safety_limits.yaml` | limits 참고 조각. 단독 실행 가능한 전체 지도 아님. 자동 병합하지 않음 |
| 지도 YAML/JSON | 편집 상태, 모든 객체, 방문 순서, 로버 경로, 보정값 |
| 궤적 CSV | 표본별 참고값. 전체 장애물 지도는 포함하지 않음 |
| 궤적 JSON/YAML | `configuration`에 전체 지도, `path`에 기하 경로, `samples`에 시간 표본을 포함 |

파일 확장자가 같아도 **지도 JSON**과 **궤적 JSON**은 루트 구조가 다르다. 궤적 JSON을 지도 불러오기에 직접 넣지 않는다. 필요한 경우 그 안의 `configuration` 객체를 별도 지도 파일로 저장한다.

## 2. 지도 공통 구조

| 필드 | 내용 |
|---|---|
| `version` | 정수 1. 프로그램 버전 0.2.1과 다른 개념 |
| `frame_id` | `arena` |
| `units` | `m_rad_s` |
| `bounds` | `[[xmin,ymin,zmin],[xmax,ymax,zmax]]` |
| `objects` | 환경 객체 배열. `id` 고유, start 정확히 하나 |
| `sequence` | `[{mission: M1|M2|M3, object: 객체이름}, ...]` |
| `limits` | 기체 여유·오차·속도·시간·탐색 설정 |
| `camera` | 명목 시야각·거리·확인 여부·사전 메타데이터 |
| `registration` | arena와 로컬 좌표 사이의 위치·Yaw 등록 및 epoch |
| `survey_confirmed` | 경계·연결 실측 확인 표시. false이면 경고 |
| `regions` | UI 미션 구역 배경/자동 미션 선택용 사각 영역. 실제 벽이 아님 |
| `background` | 배경 이미지 경로. 현재 상대 경로는 프로그램 루트 기준으로 해석 |
| `calibration` | null 또는 픽셀→미터 호모그래피와 대응점·잔차 |
| `vehicle` | 기체·Deck 구성 등의 메타데이터. 실측 외형 판정은 limits 설정과 별도로 확인 필요 |

모든 위치·방향·크기의 수치는 유한해야 한다. 위치와 치수는 m, 파일 각도는 rad, 속도는 m/s, 시간은 초다. 초안 편집에서는 `sequence: []`를 허용하지만 경로 생성은 거부한다. sequence에 marker는 M1, ring은 M2, rover는 M3로 지정하며 mission 순서는 오름차순이어야 한다. Rover 목표는 하나의 마지막 목표로만 허용한다. Gate·Waypoint는 미션을 선택할 수 있다. Pillar/Wall/No-Fly/Start는 sequence 목표로 사용하지 않는다.

## 3. limits

| 필드 | 기본값 | 의미 |
|---|---:|---|
| `body_radius` | 0.12 | 기체를 둘러싼 구형 반경 m; 실측 필요 |
| `margin` | 0.05 | 추가 여유 m |
| `map_error` | 0.30 | 각 X/Y/Z 축 위치 오차 ±m |
| `speed` | 0.5 | 기체 속도 벡터 크기 상한 m/s |
| `acceleration` | 0.4 | 기체 가속도 벡터 크기 상한 m/s² |
| `yaw_rate` | 0.8 | rad/s; GUI에서는 약 45.84°/s |
| `yaw_acceleration` | 1.0 | rad/s²; GUI에서는 약 57.30°/s² |
| `dt` | 0.05 | 표본 간격 상한 초. 코어는 0보다 크고 0.1 이하 |
| `grid` | 0.25 | A* 격자 m. 0.05 이상 |

`body_radius`, speed, acceleration, yaw 제한 등은 양수이며 margin/map_error는 0 이상이다. 지도 오차를 낮추는 것은 통과를 보장하는 편의 기능이 아니라 가정을 바꾸는 일이므로 실측 근거를 별도로 남겨야 한다.

## 4. 객체 공통 필드와 마커 의미

공통 `id`는 고유한 비어 있지 않은 문자열, `kind`는 객체 종류, `position`은 3차원 위치다. `yaw`는 기본 0rad, `clearance`는 기본 0m의 객체별 추가 여유, `measured`는 실측 여부 표시다. `measured=true`가 좌표나 형상을 자동 인증하는 것은 아니다.

마커·링·문에는 3차원 `normal`을 저장할 수 있다. 길이가 0인 법선은 거부하고 계산 시 정규화한다. normal이 없으면 yaw로부터 수평 법선을 만든다. 둘 다 있는 경우 통과·관측 방향 계산에는 normal을 사용한다. GUI에서 방향을 수정하면 normal과 yaw를 함께 갱신한다. plane의 별도 roll 입력은 제공하지 않고 직교축 생성 규칙을 따른다.

| 개념 | 예시 | 해석 |
|---|---|---|
| 지도 이름 `id` | `마커 1` | 사람이 붙인 이름. sequence 참조 키 |
| 방문 순번 | 첫 번째 | sequence 배열 위치. 실제 인쇄 ID 아님 |
| `marker_id` | 37 | 실제 ArUco 코드 번호 |
| `marker_id: null` | 미정 | 마커는 존재하나 실제 번호는 아직 모름 |
| 필드 미존재 | 미부착 | 링·기둥·벽에서만 마커 없음 의미. M1/로버는 마커 존재 전제 |

M1·로버·링·기둥·벽의 실제 ID는 0~49의 정수 또는 null이다. 숫자 0은 유효한 ID이며 미정과 다르다. 현재 검증기는 객체 이름 중복은 거부하지만 여러 물체의 동일한 실제 marker ID를 자동으로 구분하거나 온라인 식별 충돌을 해결하지 않는다. 기본 사전 `DICT_4X4_50`은 메타데이터이며 실제 검출기를 실행하지 않는다.

## 5. 종류별 필드

| kind | 위치 의미 | 추가 필드 |
|---|---|---|
| `start` | 이미 공중인 초기 기체 위치 | `yaw`. 이륙 경로를 생성하지 않음 |
| `marker` | 마커 중심 | `marker_id`, `normal` 또는 yaw, `code_size`, `print_size`, `standoff` |
| `ring` | 링 중심 | `inner_diameter`, `outer_diameter`, `thickness`, `approach`, normal/yaw, 선택 `marker_id` |
| `pillar` | 기둥 바닥 중심 | `radius`, `height`, 선택 `marker_id` |
| `wall` | 벽 바닥 시작점 | `end: [x,y]`, `height`, `thickness`, 선택 `marker_id` |
| `gate` | 내부 통과 영역 중심 | `width`, `height`, `frame`, `thickness`, `approach`, normal/yaw |
| `no_fly` | 금지 box 중심 | `size: [x길이,y길이,z길이]` |
| `waypoint` | 방문할 기체 위치 | 선택 yaw |
| `rover` | 초기 로버 바닥 기준 위치 | 아래 로버 표 참조 |

크기·거리 필드는 양수다. Ring 외경은 내경보다 커야 하고 marker 코드 크기는 인쇄 크기보다 클 수 없다. Gate의 width/height는 프레임을 제외한 **내부 통과 크기**이며 frame은 주변 테두리 두께다. Wall의 end는 시작점과 달라야 한다. 모든 기하 검사와 실측 치수 검증을 스키마 검사만으로 대신하지 않는다.

아래는 개별 객체를 설명하는 **설정 조각**이며 단독 지도 파일은 아니다.

```yaml
# 이름은 '마커 1'이지만 실제 ArUco ID는 37
id: 마커 1
kind: marker
position: [0.8, 2.0, 1.2]
normal: [1, 0, 0]
marker_id: 37
code_size: 0.16
print_size: 0.20
standoff: 1.0
measured: false
```

```yaml
# 링에 마커가 부착되어 있지만 아직 번호는 미정
id: ring1
kind: ring
position: [2, 7, 1.5]
normal: [0, 1, 0]
inner_diameter: 2.0
outer_diameter: 2.3
thickness: 0.08
approach: 0.9
marker_id: null
measured: false
```

## 6. 로버 필드

| 필드 | 의미 |
|---|---|
| `position` | 초기 바닥 기준 XYZ. XY는 `route[0]`과 일치해야 함 |
| `yaw` | 출발 전 초기 방향 rad |
| `size` | 차체 X/Y/Z 크기 m. 기본 `[0.322,0.220,0.251]` |
| `route` | 2개 이상 XY 점. 폴리라인이며 실제 자동차 조향 모델 아님 |
| `speeds` | N−1개 선분 속도, 모두 양수 m/s |
| `dwell` | N개 점의 정지 시간, 0 이상 초. 정지는 speed=0 대신 dwell로 표현 |
| `pattern` | `once`, `pingpong`, `loop` |
| `start_time` | 임무 기준 로버 출발 초 |
| `handoff_time` | 임무 기준 드론의 예상 관측 위치 도착·추적 전환 초 |
| `marker_id` | 실제 로버 마커 ID 또는 null |
| `marker_offset` | 로버 기준점에서 마커까지 로버 로컬 XYZ m |
| `marker_yaw` | 로버 heading에 대한 마커 바깥쪽 방향의 상대 각도 rad |
| `pad_offset` | 로버 기준점에서 패드까지 로컬 XYZ m. 저장하지만 착륙 생성에는 사용하지 않음 |
| `standoff` | 마커 관측 목표 거리 m |

로버 로컬 X는 heading 방향, Y는 그 왼쪽, Z는 위쪽으로 회전·이동한다. offset의 예시 Z=0.85m는 마커 높이 가정이다. 0.70~1.00m 밖의 높이는 경고로 남긴다. once는 마지막 점에서 정지한다. loop는 마지막 점을 첫 점과 같게 명시해야 한다. pingpong은 순방향 속도·정지 정보를 역방향 이동에도 적용한다. 현재 pingpong 시간표는 시작점의 dwell을 출발 전과 복귀 후 모두 합산한다. 따라서 반복 주기 경계에서 시작점 정지가 연속 누적될 수 있다. 원하는 정지 시간과 일치하는지 재생 및 `schedule()` 결과로 확인한다.

```yaml
id: rover1
kind: rover
position: [2, 13, 0]
yaw: 1.5707963267948966
size: [0.322, 0.220, 0.251]
route: [[2, 13], [2, 14], [2, 15]]
speeds: [1.0, 0.5]
dwell: [0, 1, 0]
pattern: once
start_time: 0
handoff_time: 120
marker_id: null
marker_offset: [0, 0, 0.85]
marker_yaw: 3.141592653589793
pad_offset: [0, 0, 0.251]
standoff: 1.1
measured: false
```

## 7. 카메라·좌표 등록·보정

`camera`는 dictionary, verified, horizontal_fov/vertical_fov(rad), min_range/max_range(m)를 보존한다. verified=false이면 명목 검출 범위 미확인 경고가 나온다. verified=true여도 실제 영상·렌즈 왜곡·장착 오프셋·검출 확률이 검증되는 것은 아니다.

`registration`은 local_origin, arena_origin, yaw(rad), epoch(0 이상 정수), verified를 저장한다. 실제 기존 ROS2 등록 JSON과 필드명이 다르므로 [연동 계약](ROS2_INTEGRATION.md)의 변환 규칙을 적용해야 한다.

`calibration`은 matrix(3×3), pixels, meters, rms_m, max_error_m, verified 등을 저장한다. GUI에서는 네 점을 받으며 코어는 4개 이상 지원한다. 4점 fit 잔차와 실제 지도 측정 오차는 다르다.

## 8. 출력 계약

CSV의 모든 열·단위·이벤트 의미는 [CSV·ROS2 계약](ROS2_INTEGRATION.md)에 정리했다. `timestamp`는 상대 임무 시각, `yaw`는 연속 rad이다. 마커 정보는 `target_marker_id`와 `target_marker_state`로 구분한다. ID 미정과 미부착 모두 CSV 값은 빈칸이므로 상태 열을 함께 읽어야 한다.

통합 JSON/YAML의 주요 루트는 다음과 같다.

```text
version, frame_id, time_basis, status, flight_authorized
config_sha256
configuration   전체 지도 입력
warnings        미확인 사항과 인계 안내
interpolation   시간 보간 방식 설명
path            기하 경로 및 이벤트
samples         CSV와 같은 시간 표본 객체 배열
```

`config_sha256`는 정렬한 JSON 설정에 대한 SHA-256이다. 시간 궤적 파일 전체의 hash나 전자서명이 아니며 입력 변경 추적용이다. 같은 좌표라도 설정이나 부가 메타데이터가 바뀌면 달라질 수 있다. `status=REFERENCE_ONLY`, `flight_authorized=false`는 실제 비행 승인을 뜻하지 않는다는 고정 계약이다.
