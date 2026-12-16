# 단일 마커 시험 경로

- **활성:** `replanned_20261117/reference.json` + `settings.field.json`. 실제 실행기는 이 파일을 사용합니다.
- `settings.json`: 기본 설정. 현장 experimental 선택을 포함한 파일과 구분합니다.
- `confirmed_dimensions/`: 검정 테두리 21×20cm 반영 당시 경로와 회귀 fixture.
- `height1_marker1p3_stop1/`: 초기 높이/접근 거리 구상 기록.

과거 경로의 summary나 settings를 현재 실행 설정으로 해석하지 마세요. 현재 마커 조건은 전방 2m, 중심 높이 1.3m, 이륙 높이 1m, 목표 거리 1m, hold_s=1.0입니다. 지도 좌표는 현장 초기 전방 방향에 등록한 로컬 경기장 좌표입니다.

새 경로 생성 도구는 `tools/plan_marker0.py --help`를 참고하세요. 원본 플래너는 외부 `ros2_ws/drone_arena`를 사용합니다.
