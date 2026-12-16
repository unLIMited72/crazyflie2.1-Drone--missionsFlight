# AI-deck 1.1 실기체 카메라 인지용 보정 패키지
작성일: 2026-11-16. **개발·검증용 잠정값이며 세션 간 초점거리 불일치가 미해결이다.**

## 최신 잠정 원본 K,D
```text
K = [[94.9075493788, 0,             82.1223253865],
     [0,             94.9881862670,82.0845015966],
     [0,             0,             1]]
D = [-0.0797535014735, 0, 0, 0, 0]
# 순서: k1,k2,p1,p2,k3
```
k2,p1,p2,k3는 모델 선택으로 0에 고정했다. 실제 값이 정확히 0이라는 측정 결과가 아니다. 학습80장 RMS0.152016px, 고정 검증5장 RMS0.203455px. 60회 시간 블록 부트스트랩 fx/fy 표준편차 약2.02/1.92px. 과거87px와 최신95px 차이 때문에 실제 거리 정확도는 미확정이다.

## 빠른 사용 순서
1. `docs/QUALITY_AND_HISTORY_KO.md`에서 한계를 확인한다.
2. `hardware/camera_spec.json`에서 160×160 Mono8, HALF, 반전·크롭 적용 상태를 확인한다.
3. 원본은 `calibration/raw_camera_160x160.yaml`의 K,D를 사용한다.
4. 왜곡보정 영상을 사용하면 `rectified_same_K.yaml` 또는 `rectified_alpha1.yaml`의 K와 D=0을 사용한다. 보정 예제는 `examples/rectify.py`.
5. ArUco·링·기둥·벽·로버 적용 기준과 외부 변환은 `docs/PERCEPTION_GUIDE_KO.md`를 따른다. 카메라→기체 외부 변환은 미측정이다.

## 포함 내용
- calibration/: 원본·두 보정 좌표계의 행렬, ROS CameraInfo, NPZ, 미측정 외부 변환 표시.
- hardware/: 실제 설정과 사용자 확인 체커보드6cm 사양.
- evidence/: 실제 재보정 보고서·선별 프레임·재투영 잔차·반복 검증·분포 그림.
- historical_reference/: 과거 후보. 기본값으로 혼용하지 않는다.
- samples/: 실제 원본6장, 두 방식 보정12장, 비교 그림, remap과 출처 manifest.
- reproduction/: 분석 코드. 전체 녹화 미포함; 기존 절대 경로는 재실행 시 조정 필요.
- firmware/: 이전 제작 AE/수동 펌웨어 번들 및 현재 사용자 실행 상태 설명.
- examples/: 패키지 상대 경로를 사용하는 보정 CLI와 무결성/행렬 일관성 검사.

## 확인 및 보정 예제
Python에 numpy, OpenCV가 필요하다. 아래 명령은 압축 해제한 패키지 루트에서 실행한다.
```bash
sha256sum -c SHA256SUMS
python3 examples/verify_bundle.py
python3 examples/rectify.py --input samples/original_copies/01_00224.png --output /tmp/aideck_rectified.png --mode same_K
```
`rectify.py`는 기존 출력 파일을 덮어쓰지 않는다. 생성 영상은160×160이며 방향 변경이나 ROI 크롭이 없다. 예제는 검출기/비행 제어기가 아니다. 사용 중인 미션 노드의 설정 스키마를 확인하여 K,D를 전달한다.

이번 작업은 기존 계산값과 자료를 정리한 것이며 새로운 캘리브레이션이나 실기체 인지/비행 성능 측정을 수행한 것은 아니다. AE 적용은 밝기 제어이고 렌즈 왜곡보정과 별개다. 원본 녹화·기존 코드·기체 펌웨어는 이번 패키징으로 변경하지 않았다.
