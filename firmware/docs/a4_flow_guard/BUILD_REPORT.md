# STM32 build report

2026-11-17, feature/a4-tof-flow-guard, HEAD d794c5ca081d19aa1e1bbcb6fd4a3711784fb8b1.
미커밋 Telemetry 포함 working tree를 보존·확장. 원본과 변경 파일은 baseline archive/source diff로 식별.
Toolchain arm-none-eabi-gcc10.3.1. 기존 펌웨어 independent output build-a4-baseline,
새 펌웨어 build. 두 .config SHA256 동일:
`4f44c14672569e7c841f0b94f70781e519d2fba81cd46878de7ac98b3778dd3b`.

```text
make KBUILD_OUTPUT=build-a4-baseline cf2_defconfig
make KBUILD_OUTPUT=build-a4-baseline -j8
make cf2_defconfig
make -j8
```

기준 independent build exit0, 6.445초. 신규 최종 incremental exit0, 1.079초.
실제 ELF/BIN 생성 및 ELF sanity611logs/347params PASS. Compiler warning/error 없음(기록된 빌드 로그 기준).

| Memory bytes | 동일 설정 기준 재빌드 | 신규 | 증분 |
|---|---:|---:|---:|
| Flash | 310608 | 315840 | +5232 |
| RAM | 103312 | 103596 | +284 |
| CCM | 55640 | 55640 | +0 |

기존 보관 image Flash310616과 이번 기준 재빌드310608 사이8B 차이가 있다. source/config를 보존하고
동일 toolchain/output 비교를 별도로 제공했으며 bit-identical binary 재현이라고 주장하지 않는다.
사용자 참고 image 대비 Flash 증가5224B,RAM+284B,CCM+0.
최종 사용률 Flash31%,RAM79%,CCM85%; 실제 task stack high-water와 CPU overhead는 미측정.

| Artifact | bytes | SHA256 |
|---|---:|---|
| [build/cf2.bin]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/build/cf2.bin) | 316296 | `0236ea99f38e527cd3f05c92d5509e5bb0b14c4f027ef1e7d95dbfc7a42af3a9` |
| [build/cf2.elf]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/build/cf2.elf) | 5322772 | `18213db1c7f612ab5bb4a80adf41d28dc3ca55bf4b795f8b5c4b76ecdc25f0ac` |
| [tools/dynamic_drone/a4/baseline/cf2.bin]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/tools/dynamic_drone/a4/baseline/cf2.bin) | 311072 | `2969147bef30fe1331ff321de9b849a771089bdfc6ca289c7d575eed0937505c` |
| [tools/dynamic_drone/a4/baseline/cf2.elf]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/tools/dynamic_drone/a4/baseline/cf2.elf) | 5298676 | `5d157b03e6df58aa22682893d825b697983c6298f586943c81734ecfadecfee7` |

기존 검증 바이너리를 삭제하지 않았다. default run=LEGACY이고 모델 mode=Hybrid3/pad=.26m.

## 변경 파일

새 코드: src/modules/{interface,src}/kalman_core/{tof_surface_model,a4_fusion}.{h,c}.
추가 수정: estimator_kalman.c (tick/reset/Flow gate),mm_tof.c (prepare/complete),mm_flow.c (relative height/consistency),
stabilizer_types.h (내부 metadata),range.h/range.c,zranger2.c,flowdeck_v1v2.c (metadata),
dd_health.h/c (faultEpoch 내부 accessor; 기존 logs 동일),kalman_core/Kbuild,bindings/setup.py.
Host config/receiver/types 확장, 새 tests/docs,독립 build .gitignore 추가.
기존 telemetry용 Supervisor/PMW 변경은 이번 작업의 새 변경이 아니다.

Host 설치본은 기존 파일을 backup한 뒤 관리본과 비교/갱신한다. 기존 docs6개/results 보존.
bindings/setup.py에 새 소스 dependency를 추가했지만 전체 Python SWIG binding build는 이번 검증 범위가 아니다.

FLASH EXECUTED: NO
