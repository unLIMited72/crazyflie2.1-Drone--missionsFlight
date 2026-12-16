# AI-deck 카메라 보정·인지 자료

AI-deck 1.1 (GAP8 + Himax HM01B0) 영상은 NanoCockpit 스트리머로 **160×160 Mono8** 해상도로 받습니다.
이 폴더에는 그 영상의 내부 파라미터 보정 도구와 결과, GAP8 자동 노출 패치가 있습니다.

## 현재 사용 값 (잠정)

```text
K = [[92.6743537894, 0,            79.8738736780],
     [0,             92.6162030660, 80.5759853027],
     [0,             0,             1]]
D = [-0.0696625441755, 0, 0, 0, 0]      # k1,k2,p1,p2,k3 (k2 이후는 모델 선택으로 0 고정)
```

- 학습 64장 RMS 0.130 px, 검증 16장 RMS 0.119 px (같은 촬영 세션에서 분리)
- **한계:** 과거 세션(fx ≈ 87 px)과 이후 세션(fx ≈ 93~95 px)의 초점거리 차이가 해결되지 않았습니다. 실제 거리 정확도는 현장 검증이 필요합니다.
- ROS 런타임이 읽는 파일: `ros2_ws/config/camera_raw.json`

## 구성

| 경로 | 내용 |
|---|---|
| `calibration/watch.py` | 녹화 세션(`dataset/*/camera_raw/*.png`)을 감시하며 6 cm 체커보드(5×4 내부 코너)를 자동 검출·선별하고 K, D를 실시간 재추정. 결과는 `live_calibration/`(views.json, status.json, view_*.png) |
| `calibration/validate_capture.py` | 선별된 보정 영상을 다시 검사해 최종 보정 세트를 고르고 검증 보고서 생성 |
| `calibration/result_20261116/` | 최종 결과: `camera_params.json`, `camera_info_raw.yaml`(ROS CameraInfo), `camera_160x160.npz`, `validation_report.json`, `mission_camera.py`(로드 헬퍼), 보고서 `CAMERA_CALIBRATION_KO.md` |
| `perception_handoff/` | 인지 개발용 보정 패키지(**이전 보정값** fx ≈ 94.9 기준): 원본/왜곡보정 K·D(`calibration/*.yaml`), 카메라 사양(`hardware/camera_spec.json`), 예제(`examples/rectify.py`, `examples/verify_bundle.py`), 보정 재현 스크립트(`reproduction/calibration_scripts/`), 인지 적용 가이드(`docs/PERCEPTION_GUIDE_KO.md`), 품질·이력(`docs/QUALITY_AND_HISTORY_KO.md`) |
| `gap8_patches/auto_exposure.patch` | [bitcraze/aideck-gap8-examples](https://github.com/bitcraze/aideck-gap8-examples) `322361f1` 의 `nanocockpit/examples/streamer` 에 Himax 자동 노출을 켜는 패치 |

## 사용법

```bash
# 실시간 보정 (CALI_ROOT 아래에 dataset/<세션>/camera_raw/*.png 가 쌓이는 구조)
CALI_ROOT=/path/to/cali python3 camera/calibration/watch.py

# 선별 결과 검증
CALI_LIVE_DIR=/path/to/cali/live_calibration python3 camera/calibration/validate_capture.py

# 왜곡 보정 예시
python3 camera/perception_handoff/examples/rectify.py --input raw.png --output rect.png --mode same_K
```

두 스크립트는 사전값으로 `perception_handoff/calibration/raw_camera_160x160.yaml`을 사용하며 `CAMERA_PRIOR`로 바꿀 수 있습니다.
`reproduction/calibration_scripts/`는 원래 녹화 경로를 기준으로 작성된 분석 기록이므로 재실행 시 경로 조정이 필요합니다.
원본 녹화·보정 영상(수십 MB~수백 MB)은 저장소에 포함하지 않았습니다.

### GAP8 자동 노출 패치 적용

```bash
git clone https://github.com/bitcraze/aideck-gap8-examples.git
cd aideck-gap8-examples
git checkout 322361f18fe6e198fe4e2721e9694994f86561e3
git apply --directory=nanocockpit/examples/streamer ../crazyflie2.1-Drone--missionsFlight/camera/gap8_patches/auto_exposure.patch
```

## 카메라 외부 변환

카메라→기체(FLU) 변환은 **장착 가정값**(전방 2.5 cm, 위 1 cm)이며 정밀 측정되지 않았습니다
(`perception_handoff/calibration/unmeasured_extrinsics.json`).
