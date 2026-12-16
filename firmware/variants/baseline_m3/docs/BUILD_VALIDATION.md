# 빌드·검증·플래시 기록

2026-11-17, 대상 Crazyflie 2.1 STM32 (`cf2_defconfig`). 기준은 보존한 baseline_v2이며 다른 과거 펌웨어를 가져와 합치지 않았다. 초기 전체 빌드 후 통신·관측 쌍 처리·경계값 수정에 따라 재빌드/관련 테스트를 수행하고 마지막에 통합 검사를 실행했다.

## 결과

|검사|결과 / 근거|
|---|---|
|STM32 ARM 빌드|성공, [최종 로그](evidence/build-final.log)|
|기존 v2 ToF guard|26 시나리오 통과, [로그](evidence/v2-native.log)|
|M3 실제 Kalman C/CMSIS 실행|35 시나리오 통과, UBsan, [로그](evidence/m3-native.log)|
|실제 bridge C + RTOS/CRTP mocks|4 시나리오 통과, nonblocking/처리상한/overflow/stale/reset, [로그](evidence/m3-bridge.log)|
|Python client→실제 C parser + ROS 형태 메시지|33 테스트 통과, [로그](evidence/m3-host-ros.log)|
|기존 telemetry host|8 테스트 통과, [로그](evidence/telemetry-host.log)|
|기존 ddHealth 실제 C|통과, [로그](evidence/health-native.log)|
|전체 linked ELF 인터페이스|584 logs / 336 parameters 이름·타입·flags 동일, config 동일, [로그](evidence/compatibility.log)|
|기존 A~H 크기/형식|통과, [로그](evidence/telemetry-elf.log)|
|기준 소스 보호|12,078개 v2 snapshot 확인, 허용한 기존 파일9개만 수정; 원래 baseline 트리도 동일, compatibility 로그|
|CLI help / whitespace|통과|

M3 C 검사는 M1/M2의 상태/공분산 S/P bit-for-bit 비교, 패드 세계 Z 유지, .5m/s 로버와 동속 비행, 세계→body 변환, 실제 Flow 높이, innovation outlier 무변경, 경계 영역 보류, ToF/Flow 영역 차이, 근접12cm Flow 차단, stale/lease/END/ground release/reset lock, camera 차분, timestamp/sequence wrap, 부분 쌍/invalid 재사용, 10,000 malformed frames 등을 포함한다.

Python은 실제 펌웨어 parser를 shared library로 빌드해 송신 프레임을 넣는다. 무선 transport와 ROS runtime은 모사했다. RTOS queue mock은 기능/상한 검증이며 실제 RTOS 스케줄 검증이 아니다. 전체 upstream 펌웨어 시험 모음이나 실제 cflib 무선 왕복 시험을 실행한 것은 아니다.

## 빌드 파일

`artifacts/m3_candidate/`:

- `cf2.bin`: 319,104 bytes, STM32 flash 대상.
- `cf2.elf`: 디버깅/linked 인터페이스 확인용.
- `build.config`: 적용한 설정.
- `manifest.json`, `SHA256SUMS`: 기준·빌드·도구·검증·해시 기록.
- `change-from-baseline-v2.patch`: 보존 v2 소스 대비 변경. upstream HEAD 대비 diff가 아니다.
- `modified-source.tar.gz`, `source-hashes.json`: 변경 및 신규 코드/host/tests.

binary SHA256:

```text
e0362cba447cde66aace6b791466db16f2f5eea50c84ebc53dd2749d687ed55b
```

최종 linker 사용량: Flash318,648 /1,032,192 bytes, RAM104,064 /131,072 bytes, CCM55,640 /65,536 bytes. bin 파일 크기는 address alignment 등을 포함하여 linker Flash 수치와 다르다. RAM 여유27,008, CCM 여유9,896 bytes는 static linker 결과이며 실제 최대 스택 여유의 측정값이 아니다.

컴파일러: `arm-none-eabi-gcc (15:10.3-2021.07-4) 10.3.1 20210621`.

## 재빌드와 재검사

```bash
cd $WORKSPACE/crazyflie_firmware/baseline_m3/firmware
make cf2_defconfig
make -j8
cd ..
python3 verify.py
```

또는 기존 설정을 유지해 `python3 baseline_m3/verify.py --build`를 프로젝트 루트에서 실행한다. host `cc`, Python3, ARM 툴체인이 필요하다. 검사는 무선 접속 없이 실행한다. firmware 소스에는 v2의 기존 미커밋 변경을 포함하므로 `git diff HEAD`에는 이전 telemetry/ToFguard 수정도 보인다. 이번 변경만 보려면 제공 패치를 사용한다. 공유 clone의 git object 의존성이 있으므로 원본 repository의 `.git`을 삭제하지 않는다.

## 플래시

소스 빌드와 파일 준비까지만 수행했으며 **실제 플래시는 하지 않았다**. 프로펠러/모터 상태를 확인하고 기존 cold bootloader 진입 절차를 사용한다.

```bash
cd $WORKSPACE/crazyflie_firmware
./telemetry_test/.venv/bin/cfloader flash \
  baseline_m3/artifacts/m3_candidate/cf2.bin stm32-fw
```

이 명령은 별도 nRF 펌웨어를 변경하지 않는다. URI를 사용하는 warm flash는 기존 환경의 검증된 절차를 따른다. flash 후에는 바닥에서 기준을 잡고 [정지 로버 시험 절차](STATIONARY_ROVER_TEST_PLAN.md)를 진행한다. 기존 프로그램은 같은 cf 객체에 M3Client를 추가해야 하며 firmware를 flash한 것만으로 M3 보정이 자동 활성화되지 않는다.

## baseline_v2 복귀

```bash
cd $WORKSPACE/crazyflie_firmware
./telemetry_test/.venv/bin/cfloader flash \
  baseline/artifacts/baseline_v2/cf2.bin stm32-fw
```

원래 v2 binary SHA256은 `501d8393695d6b95b44b8f181a5d7f6d93017109ba4736a596ae712a44e24bcb`이며 변경하지 않았다.

## 남은 실기체 검증

카메라 검출/외부 파라미터/TF/covariance, 시간동기 실오차, 실제 ROS executor, 무선·기존 telemetry와 동시 부하, RTOS stack/CPU 지연, 센서 재질·빛·근접 정확도, 패드 경계, 실제 착륙 및 motor stop은 아직 검증하지 않았다. 패드회전/승강을 포함한 범용 이동착륙기나 완전한 상대 EKF를 제공하는 버전도 아니다. 정지 시험 통과 후 일정한 낮은 직선속도로 범위를 넓혀야 한다.
