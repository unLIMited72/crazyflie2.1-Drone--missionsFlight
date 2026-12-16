# 새 카메라 보정 적용과 개선

입력: `$WORKSPACE/cali/camera_calibration_20261116.zip`.

ZIP 내부 SHA256SUMS의 7개 파일을 모두 검증하고 JSON/NPZ K,D 일치를 확인했습니다. `config/camera_raw.json`을 새 camera_params.json의 정확한 사본으로 교체했습니다. 원본 ZIP의 전달 파일은 `config/calibration_history/validated_capture_20261116/`에 보존했고 이전 활성 설정은 `config/calibration_history/camera_raw_handoff_20261116.json`에 보존했습니다. 원본 ZIP과 외부 프로젝트는 수정하지 않았습니다.

| 항목 | 이전 | 새 기본값 |
|---|---:|---:|
| fx | 94.90754938 | 92.67435379 |
| fy | 94.98818627 | 92.61620307 |
| cx | 82.12232539 | 79.87387368 |
| cy | 82.08450160 | 80.57598530 |
| k1 | -0.07975350 | -0.06966254 |

원본 160×160 Mono8 검출 + raw K,D PnP 경로를 유지합니다. 새 주점은 픽셀 시선과 횡방향 상대 위치에, 초점거리는 크기 기반 거리 추정에 영향을 줍니다. 거리 오차가 일정한 비율로 개선됐다고 단정하지 않습니다. 체커보드 칸 크기 0.06m를 ArUco 크기로 사용하지 않습니다.

개선 사항:

- `calibration.py`: 해상도·pinhole 모델·행렬 유효성·왜곡 계수 순서·명시된 영상 영역을 확인합니다. ROS 중복 배열이 있는 경우 K,D와 일치해야 합니다. 선언된 정류 영상 파라미터를 raw pipeline에 넣으면 거부합니다. 실제 픽셀 자체의 flip/rectification 여부를 자동 판별하는 기능은 아닙니다.
- `ray(u,v)`: 새 K,D를 이용해 왜곡을 제거한 카메라 단위 광선을 계산합니다. 광선만으로 거리를 알 수는 없습니다.
- `inspect`: calibration ID/상태/해시와 게이트 전체 개구의 명목상 시야 조건을 출력합니다. 화면 밖으로 큰 각도의 왜곡 다항식을 외삽하지 않고 화면 경계에서 역산한 광선을 사용합니다.
- 출력 명령 로그에 `calibration_id`, `calibration_sha256`을 포함해 관측·유도 시험의 설정을 추적할 수 있게 했습니다.
- 카메라→기체 외부 변환과 metric_verified는 원본 보고서에 맞춰 미검증으로 유지했습니다. 비행 허용이나 제어 이득을 RMS 개선만으로 변경하지 않았습니다.

현재 샘플 gate12(2.4×2.4m)의 정면·중앙·경계 2px 조건 최소 광축 깊이는 약 **1.377m**입니다. 기존 approach=1m는 해당 조건에서 전체 개구를 담지 못합니다. 이 수치는 기체 위치가 아닌 카메라 광축 기준이며 장착 offset/기울기/개구 pose 오차를 제외한 진단값입니다. 실제 경로는 여유를 두고 플래너에서 재계산해야 하며 여기서 임의 변경하지 않았습니다.

## 검증

`tools/check_camera_calibration.py`로 고정 보고서의 실제 검증 PNG 16장을 읽고, 같은 코너 검출 및 프레임별 PnP 절차로 이전/새 K,D를 비교했습니다. 원본 PNG의 해시도 결과에 기록했습니다. 카메라 행렬을 재학습하거나 원본 검증 자료를 수정하지 않았습니다.

| 현재 환경 재검사 | RMS |
|---|---:|
| 이전 K,D | 0.13634182 px |
| 새 K,D | 0.11854255 px |
| 감소율 | 13.0549% |

OpenCV 4.5.4 결과입니다. 전달 보고서의 0.13711887 / 0.11900322px와 소폭 다르며, 이 차이의 원인을 확정하지 않습니다. 동일 세션 영상의 pose를 재추정한 재투영 비교이며 독립 세션·실측 거리·비행 정확도 검증은 아닙니다.

자동 시험 **27 passed**. 새 보정값의 off-axis PnP와 잘못된 보정 설정 차단 시험을 추가했습니다. 합성 관측 폐루프 시험도 31.55초 모의 시간에 마커 2개와 gate12 완료를 유지했습니다. 이 폐루프는 이미지 검출 대신 합성 관측을 사용하므로 카메라 개선 효과의 증거로 사용하지 않습니다.

재실행:

```bash
cd $WORKSPACE/ros2_ws
./tools/mission1 inspect
python3 tools/check_camera_calibration.py --output /tmp/calibration_recheck.json
PYTHONPATH=src/cf_mission1 python3 -m pytest -q tests
```

증거: `results/calibration_import.json`, `results/calibration_recheck.json`, `results/inspect_calibration_updated.json`, `results/pytest.xml`, `results/closed_loop_updated_calibration_summary.json`.
