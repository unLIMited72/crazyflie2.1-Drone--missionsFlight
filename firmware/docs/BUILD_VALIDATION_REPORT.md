# Build and offline validation

기준 commit: d794c5ca081d19aa1e1bbcb6fd4a3711784fb8b1 (수정 working tree).
브랜치: feature/dynamic-drone-telemetry. cf2 STM32F405, make cf2_defconfig exit0.
공식 docs/building-and-flashing/build.md 절차 사용. compiler arm-none-eabi-gcc10.3.1.
submodules 초기화 확인. 최종 명령 make -j8 exit 0, 1.158s.
결과 PASS: 실제 ELF/BIN 존재, 링크/ELF sanity 통과. 기존 build 디렉터리를 사용한 incremental build이며
cold clean build 시간/원본 대비 memory delta는 측정하지 않았다. 처음 구현 빌드는5.053s/exit0.
최종 build log에서 compiler warning/error 없음. 전체 원본의 경고 부재를 주장하지 않는다.

a) Firmware 보고: Flash310616/1032192 bytes(30%), RAM103312/131072(79%), CCM55640/65536(85%).
남은 공간 Flash721576, RAM27760, CCM9896. BIN 크기는 image gap/alignment 때문에 Flash 집계와 다를 수 있다.
b) arm-none-eabi-size 전체 section 집계: text302128/data8928/bss150320 (CCM 및 메타데이터 포함 방식 차이).
c) dd_health.o text576/data32/bss45, supervisor flag 및 호출부/linker overhead 별도.

| 산출물 | bytes | SHA256 |
|---|---:|---|
| [build/cf2.bin]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/build/cf2.bin) | 311072 | `2969147bef30fe1331ff321de9b849a771089bdfc6ca289c7d575eed0937505c` |
| [build/cf2.elf]($WORKSPACE/crazyflie_firmware/crazyflie-firmware/build/cf2.elf) | 5298676 | `5d157b03e6df58aa22682893d825b697983c6298f586943c81734ecfadecfee7` |

## 실행된 검사

- Host unittest8개 PASS: identity/yaw±90/roll/pitch, malformed/NaN/Inf,
  block sizes/types/compatibility, valid-invalid-stale, timestamp wrap/duplicate/reorder,
  counter wrap/reset/session, cross-block skew, supervisor masks.
- C offline PASS: 실제 dd_health.c를 RTOS/log stubs로 컴파일·실행.
  Flow/ToF valid→invalid/API error, age saturation/tick wrap, actual counter overflow/reset 증가/bounds 검사.
  센서 HW나 실제 Kalman task reset trigger를 실행한 테스트는 아니다.
- validate_elf.py PASS: linked584 unique logs, ddHealth10/ddSafety1,
  모든8 blocks의 실제 numeric LOG type 일치/26B 제한/128 operations 이내.
  upstream elf_sanity의 표시용 integer type 문자열 테이블과 실제 log.h 숫자 mapping이 달라,
  이 추가 검사에서는 log.h의 numeric mapping으로 직접 비교했다.
- 기존 Host venv cflib로 LogConfig8개 오프라인 구성 PASS. Radio open 없음.
- Python py_compile PASS, git diff --check PASS.

증거: evidence/dd-build-final.log/json, dd-config.log, host-tests.txt, elf-tests.txt, c-tests.txt.
재현:
```bash
python3 tools/dynamic_drone/host/dd_telemetry_selftest.py
python3 tools/dynamic_drone/tests/validate_elf.py
cc -std=c11 -Wall -Wextra -Wno-unused-variable -Itools/dynamic_drone/tests/stubs -Isrc/modules/interface tools/dynamic_drone/tests/test_health.c -o /tmp/dd-health-test
/tmp/dd-health-test
```

## 미검증 / 다음 시험

Flash 미실행. AI-deck 수정/Flash 없음. USB/Radio/JTAG 접속, ARM/모터/이륙/착륙/제어 명령 없음.
실제 Flow/ToF Health 정확성, 센서 통신 오류 및 invalid status 주입, 미갱신/상판 전환 반응,
EKF 실제 reset/재부팅,20Hz 수신률, Commander 동시 운용, 비행 정확도/M1·M2·M3 성공률 모두 UNVERIFIED.
다음 단계는 별도 승인/시험 계획 하에서 firmware provenance와 deck/sensor 구성을 확인하고,
프로펠러 없는 bench에서 old/new TOC/type·sensor freshness·reset/통신 단절을 비교하는 것이다.
이후에만 Commander 공존/부하 시험과 비행 안전 절차를 검토한다. 본 작업에는 그 실행 권한을 사용하지 않았다.
