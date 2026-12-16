# Final build

작업 root `$WORKSPACE/crazyflie_firmware/crazyflie-firmware`. 원본 HEAD `d794c5ca081d19aa1e1bbcb6fd4a3711784fb8b1`, branch `feature/a4-active-final-flight-candidate`.
미커밋 기존 telemetry/A4 수정 위에 최종 수정. 작업 전과 최종 source hash manifest로 비교 가능.
`tools/dynamic_drone/final/baseline/a4-source.tar.gz`는 변경 전 소스,
`artifacts/a4_active_final_candidate/modified-source.tar.gz` 및 source-hashes.json은 최종 소스 근거.
기존 source/build/results 삭제 없음. 이전 BIN/ELF는 baseline에 먼저 보존 후 현재 build 갱신.

명령 `make cf2_defconfig`, `make -j8`. Exit0, elapsed 1.562s (incremental build).
Toolchain `arm-none-eabi-gcc (15:10.3-2021.07-4) 10.3.1 20210621 (release)`. 이 빌드 출력에 warning: 없음. 기존 변경되지 않은 object를 모두 재컴파일한
clean build라고 주장하지 않는다. 최종 touched C의 컴파일/링크/ELF sanity를 실제 수행했다.
빌드 로그: `$WORKSPACE/crazyflie_firmware/crazyflie-firmware/tools/dynamic_drone/final/build.log`.
config는 이전 A4 .config와 byte-identical. SHA256 `4f44c14672569e7c841f0b94f70781e519d2fba81cd46878de7ac98b3778dd3b`.
source-hashes.json SHA256 `0a6ebbaff7c57c8b228b2c3fe1431e811d176603bebb6c1deb0daac37fcd1a80`.
ELF parameter 저장값까지 check_defaults.py로 run2/mode3/pad.26/bootstrap1/postPad0/min.10/hyst.03 확인 PASS.

| 버전 | Flash B | RAM B | CCM B | BIN B | Logs |
|---|---:|---:|---:|---:|---:|
| 사용자 검증 Telemetry 참고 |310616|103312|55640|311072|584|
| 기존 A4 보존 ELF |315840|103596|55640|316296|611|
| Final Candidate |317784|103676|55640|318240|621|
| Final - A4 |1944|80|0|1944|10|
| Final - telemetry 참고 |7168|364|0|7168|37|

최종 Flash31%,RAM79%,CCM85%; 여유 Flash714408,RAM27396,CCM9896B.
이 값은 linker 정적 사용량이며 runtime task stack 여유 검증이 아니다.
telemetry 참고 수치는 사용자 기록이며 앞선 독립 재빌드의 Flash310608과8B 차이가 있었다.
동일config/toolchain의 이전 A4 보존 ELF를 이번 증분의 주 기준으로 사용했다.

최종 산출물 directory `$WORKSPACE/crazyflie_firmware/crazyflie-firmware/artifacts/a4_active_final_candidate/`:

| 파일 | bytes | SHA256 |
|---|---:|---|
|cf2.bin|318240|`785a830f711024284a89f9a035162b60f79897a3f3a6425629211a12c6b8bab4`|
|cf2.elf|5326664|`12331b2327363a725bc1d25769ea485248d900a88f448ff6060fce3edd4dce2f`|

manifest.json,sha256sums.txt,build.config,source-hashes.json도 포함.
621 logs/351 parameters, 611+584 호환 검사 PASS, native32/Host20 PASS.
최종 실제 Radio 수신/Commander 공존/TaskStack/비행 안정성은 NOT PERFORMED.
빌드 검증과 실기체 적용 승인은 별개다. FLASH EXECUTED: NO.


기준: 2026-11-17, HEAD `d794c5ca081d19aa1e1bbcb6fd4a3711784fb8b1`, branch `feature/a4-active-final-flight-candidate`, 미커밋 사용자 작업 보존. Final Candidate는 빌드 후보이며 비행 안전성 인증이 아니다. REAL HARDWARE VALIDATION: NOT PERFORMED. FLASH EXECUTED: NO.
