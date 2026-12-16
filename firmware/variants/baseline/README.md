# Crazyflie 2.1 Telemetry baseline — ToF 급감 보호 작업본

현재 `firmware/`에는 원래 Telemetry 기준 소스에 **baseline_v2 (ToF transient guard v1)**을 적용했다.
기존 A~H 텔레메트리·수신기와 PID/Commander/Flow 수학을 유지하며, A4/PAD 기능은 포함하지 않는다.

## 사용할 파일

| 목적 | 파일 |
|---|---|
| 새 ToF 급감 보호 후보 플래시 | `artifacts/baseline_v2/cf2.bin` |
| 새 후보 디버깅 | `artifacts/baseline_v2/cf2.elf` |
| 원래 Telemetry 기준본으로 복귀 | `artifacts/telemetry_original/cf2.bin` |
| 현재 빌드 출력 | `firmware/build/cf2.bin` (새 후보와 동일) |

새 BIN은312224 bytes, SHA-256:
`501d8393695d6b95b44b8f181a5d7f6d93017109ba4736a596ae712a44e24bcb`

원래 BIN은311072 bytes, SHA-256:
`2969147bef30fe1331ff321de9b849a771089bdfc6ca289c7d575eed0937505c`

## 문서

- [설계·문턱값·지상/복귀 정책·한계](docs/tof_guard/DESIGN.md)
- [빌드 및 시험 결과](docs/tof_guard/BUILD_AND_TEST.md)
- [플래시·원본 복귀·실기체 확인](docs/tof_guard/FLASH_AND_HARDWARE_CHECK.md)
- [기존 Telemetry 명세](docs/TELEMETRY_INTERFACE_SPEC.md)

`docs/` 최상위의 기존 보고서와 `provenance/`는 원래 Telemetry 단계의 기록이다.
그 문서의 예전 `build/cf2.bin`은 이제 `artifacts/telemetry_original/cf2.bin`에 해당한다.
새 변경의 기록은 `docs/tof_guard/`와 `artifacts/baseline_v2/`를 사용한다.
상위 프로젝트의 별도 `crazyflie-firmware/build/cf2.bin`은 PAD-only이므로 혼동하지 않는다.

## 플래시

프로펠러 제거, Crazyradio 연결, 다른 radio 프로그램 종료 후 대상 기체만 부트로더 모드로 진입한다.
기체가 꺼진 상태에서 전원 버튼을 약3초 눌러 파란 LED 두 개의 점멸을 확인한다.

```bash
cd $WORKSPACE/crazyflie_firmware
./telemetry_test/.venv/bin/cfloader flash \
  baseline/artifacts/baseline_v2/cf2.bin stm32-fw
```

## 검증 및 재빌드

```bash
cd $WORKSPACE/crazyflie_firmware/baseline
bash verify.sh
cd firmware
make cf2_defconfig
make -j8
```

Git metadata는 로컬 원본 저장소에서 기준 커밋과 vendor 커밋으로 복원하여 재빌드 가능하다.
작업 branch는 `feature/tof-transient-guard`, 현재 변경은 미커밋 상태다.
`provenance/package.json`은 처음 baseline 구성 시점의 기록이며 새 후보 provenance는
`artifacts/baseline_v2/manifest.json`과 source-hashes/patch에 있다.

`verify.sh`는 저장된 패키지 해시, Host8개, 실제 Kalman/CMSIS native26개,
ELF 전체584 logs/336 parameters 호환성, C ddHealth 시험을 실행한다. 하드웨어에 접속하지 않는다.
`SHA256SUMS`는 배포 시점 파일 목록이다. 소스나 build 출력이 바뀌면 무결성 검사가 실패하는 것이 정상이며,
새 검증/산출물 갱신 없이 해시만 바꾸어 통과시키지 않는다.

실제 비행·Radio·Flash는 이번 작업에서 수행하지 않았다. 새 후보는 짧은 ToF 가림 실험용이며
긴 가림, 완만한 표면 변화, Flow의 장애물 추적 문제까지 해결한 펌웨어가 아니다.
