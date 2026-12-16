# Crazyflie 2.1 펌웨어 수정분

이 폴더에는 펌웨어 **전체 소스 트리가 아니라** upstream 대비 패치와 설계·검증 문서, 호스트 도구만 들어 있습니다.

- Upstream: [bitcraze/crazyflie-firmware](https://github.com/bitcraze/crazyflie-firmware)
- 기준 커밋: `d794c5ca081d19aa1e1bbcb6fd4a3711784fb8b1` ("Add sourced console service #1689")
- 대상: Crazyflie 2.1 STM32 + Flow deck v2 (+ AI-deck)

## 패치 (`patches/`)

각 패치는 **기준 커밋에 단독으로 적용**합니다 (서로 누적 적용하지 않음). 모두 `git apply --check` 확인을 마쳤습니다.

| 패치 | 문서 | 내용 |
|---|---|---|
| `baseline_tof_guard.patch` | [`variants/baseline`](variants/baseline/README.md) | **baseline_v2**: 텔레메트리 A~H 로그 블록, 센서 상태 `dd_health`, **ToF 급감 보호** `kalman_core/tof_guard` (보드·장애물 위에서 ToF가 갑자기 짧아질 때 EKF 오염 방지·보류·복귀) |
| `landing_a.patch` | [`variants/baseline_landing`](variants/baseline_landing/README.md) | baseline_v2 + **착륙 추력 A/B** (`landing_core`, `landing_thrust`). `LANDING_PROFILE=1`(A: 50% → 로그 감소) / `2`(B: 하강속도 조절·제동). 종료 시 4모터 0·disarm·재시작 금지 latch, `land.*` 진단 로그 20개 |
| `m3_bridge.patch` | [`variants/baseline_m3`](variants/baseline_m3/README.md) | baseline_v2 + **M3 로버 패드 관측**: AppChannel 패킷(`m3_protocol`, `m3_bridge`)으로 패드 상대 위치·로버 속도 수신, 26 cm 패드 표면 ToF 보정(`m3_fusion`). 호스트 API `tools/m3/host` |
| `a4_flow_guard.patch` | [`docs/a4_flow_guard`](docs/a4_flow_guard/), [`docs/a4_active_final`](docs/a4_active_final/) | **A4**: 광류 품질 가드, ToF 표면 인지 모델(`tof_surface_model`), `a4_fusion`, 저고도 Flow 분리, EKF reset·시작 계약 |

패치에는 각 기능의 오프라인 단위 테스트(`tools/tof_guard/tests`, `tools/landing/tests`, `tools/m3/tests`, `tools/dynamic_drone/tests`)도 포함되어 있습니다.

## 빌드된 바이너리

[Release v1.0.0](https://github.com/unLIMited72/crazyflie2.1-Drone--missionsFlight/releases/tag/v1.0.0)에 패치별 빌드 결과 5종(`cf2_baseline_v2_tof_guard.bin`, `cf2_landing_a_log.bin`, `cf2_landing_b_brake.bin`, `cf2_m3_candidate.bin`, `cf2_a4_pad_only.bin`)과 SHA256SUMS가 있습니다.

## 직접 빌드·플래시

```bash
# 빌드 도구: arm-none-eabi-gcc (bitcraze 문서 참고)
git clone https://github.com/bitcraze/crazyflie-firmware.git
cd crazyflie-firmware
git checkout d794c5ca081d19aa1e1bbcb6fd4a3711784fb8b1
git submodule update --init --recursive
git apply ../crazyflie2.1-Drone--missionsFlight/firmware/patches/landing_a.patch

make cf2_defconfig
make -j"$(nproc)"                      # landing_a.patch는 프로파일 지정 필요: make KCFLAGS=-DLANDING_PROFILE=1 (A) / =2 (B)

pip install cflib==0.1.34
cfloader flash build/cf2.bin stm32-fw -w radio://0/82/2M/E7E7E7E777   # cfloader는 cflib에 포함
```

원래 펌웨어로 복귀하려면 패치 없이 같은 커밋을 빌드해 플래시합니다.
각 변형의 `verify.sh` / `verify.py`는 원래 빌드 환경 기준의 검증 스크립트이며, 경로는 환경에 맞게 조정해야 합니다.

## 기타 구성

| 경로 | 내용 |
|---|---|
| `docs/` | 텔레메트리 인터페이스 사양, 센서 상태 설계, 빌드 검증, 소스 감사, 호스트 수신기 가이드, A4 설계·검증 문서 |
| `telemetry_host/` | 호스트 측 **읽기 전용** 텔레메트리 도구: `dd_telemetry_receiver.py`(CRTP 로그 수신 → JSONL), `dd_telemetry_health.py`, `dd_flight_readiness.py`(이륙 전 정지·추정 상태 판정), `inspect_toc.py`(로그 TOC 조회), `dd_telemetry_selftest.py` |
| `landing_flash_kit/` | 착륙 A 펌웨어 설치 키트 스크립트(`setup_tools.py`, `flash_landing_a.py`)와 트리거 문서. 바이너리는 [Release v1.0.0](https://github.com/unLIMited72/crazyflie2.1-Drone--missionsFlight/releases/tag/v1.0.0)의 `cf2_landing_a_log.bin`을 `landing_flash_kit/firmware/cf2.bin`으로 받아 사용 |

`ros2_ws/tools/radio_preflight`는 `telemetry_host/dd_telemetry_receiver.py`를 사용합니다
(`CF_TELEMETRY_PYTHON`, `CF_TELEMETRY_RECEIVER`, `CF_URI` 환경 변수로 변경 가능).

## 상태

모든 변형은 **빌드·오프라인 검사를 마친 실험 후보**입니다. 착륙 A/B와 M3 패드 보정은 실비행 검증이 끝나지 않았습니다.

## 라이선스

crazyflie-firmware는 GPL-3.0이며, 이 폴더의 패치도 GPL-3.0을 따릅니다.
