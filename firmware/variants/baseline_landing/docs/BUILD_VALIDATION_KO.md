# 빌드 및 검증 기록

대상: Crazyflie 2.1 / cf2, 원본 baseline_v2 기반. ARM GCC10.3.1. 원본 config를 동일하게 유지하고 `KCFLAGS=-DLANDING_PROFILE=1` 또는 `=2`만 선택했다. 두 버전은 별도 출력 디렉터리에서 빌드했다.

## 재현 명령

```bash
cd $WORKSPACE/crazyflie_firmware/baseline_landing/firmware
make KBUILD_OUTPUT=build_a cf2_defconfig
make KBUILD_OUTPUT=build_a KCFLAGS=-DLANDING_PROFILE=1 -j8
make KBUILD_OUTPUT=build_b cf2_defconfig
make KBUILD_OUTPUT=build_b KCFLAGS=-DLANDING_PROFILE=2 -j8
cd ..
python3 verify.py
```

`python3 verify.py --build`는 기존 설정을 유지하며 두 빌드도 수행한다. `firmware/build`는 기존 v2 검사 도구 호환을 위한 `build_a` 심볼릭 링크다. 소스 clone은 원본 git object를 공유하므로 원본 `.git`을 삭제하지 않는다. 파일 배포/패치는 v2 기준으로 따로 기록했다.

## 검사 결과

|검사|결과|
|---|---|
|A/B ARM 빌드|성공, 최종 compiler warning/error 없음|
|A 순수 C 상태기·mixer|13 시나리오 통과|
|B 순수 C 상태기·mixer|21 시나리오 통과|
|실제 bridge/parser + RTOS/기체 mocks|A12 / B12 시나리오 통과|
|실제 변경 motor driver 함수 본문·PID helper + mocks|4 묶음 검사 통과|
|Python SDK → 실제 C bridge/parser|13 테스트 통과|
|원래 ToF guard 실제 Kalman/CMSIS|26 시나리오 통과|
|기존 telemetry host|8 테스트 통과|
|기존 ddHealth C|통과|
|전체 ELF log/param 비교|원래584 logs /336 params의 이름·타입·flags 동일. land20 logs 추가, 파라미터 추가 없음|
|설정 비교|A/B `.config` 모두 원본 v2와 동일|
|원본 소스 보존|12,091개 파일 hash 검사, 원본 baseline 트리 동일|
|수정 범위|허용한 기존11개 파일 + 신규 landing 모듈/host/tests만 변경|

검증 로그는 [evidence](evidence/)에 있다. 세부 파일은 `landing-core.log`, `landing-bridge.log`, `landing-output.log`, `landing-host.log`, `v2-guard.log`, `telemetry-host.log`, `compatibility.log`, `build-a.log`, `build-b.log`이다.

상태기와 bridge native 검사는 UBsan을 사용했다. 10,000개 mixer 배분에서 평균/범위를 검사하고, STOP/disarm/override/reset/stale/malformed/overflow/중복 요청/재시작 방지를 검사했다. 실제 motor 함수 본문을 추출하여 timer/mock 하드웨어 대상으로 실행했으며, 전기적인 모터 출력이나 실제 인터럽트 스케줄을 측정한 것은 아니다. Python은 실제 parser/bridge를 shared library로 빌드해 패킷을 넣었으나 radio transport는 모사했다.

B의 이상적인 수직 점질량 수치 검사는 REDUCE→DESCEND→FLARE→CONTACT→DONE이 약2.035초에 전환되는 것을 확인했다. 이 모델에는 실제 모터 지연, 자세, 센서 오류, 패드 이동/탄성, 근거리 ToF 무효화가 없다. 실제 착륙 성공이나150% 출력 가능성의 근거가 아니다.

## 변경 이유

- 안정적인 common thrust 분리를 위해 position PID 실행만 착륙 중 생략하고 attitude/rate PID는 유지한다.
- entry mode-change 후 남은 이전 `outI` 로그를 실제 적분 상태로 착각하지 않도록, 적분 동결은 `ki × integ`로 계산한다. 출력을 제한하고 D 이력은 유지한다.
- 원래 ToF guard / mm_tof / mm_flow / Kalman core 수학, 기존 telemetry host는 동일하다. estimator에는 reset/갱신 유효성 알림, ToF 드라이버에는 별도 raw 관측 전달만 추가했다.
- 기존 command 형식은 동일하며 STOP/disarm의 내부 알림과 latch 재arming 차단을 추가했다.

## 아티팩트

`artifacts/landing_a_log/`, `artifacts/landing_b_brake/` 각각 BIN/ELF/MAP/build.config/manifest/SHA256SUMS를 보관한다. `artifacts/shared/`에는 v2 대비 patch, 변경 소스 압축, source hashes와 공통 추적 정보를 보관한다. upstream HEAD 대비 diff에는 기존 v2 수정도 나타나므로 이번 변경만 볼 때는 공유 패치를 사용한다.

최종 크기·memory·SHA256은 각 manifest가 기준이다. static linker의 RAM/CCM 여유는 실제 스택 최대 사용량을 측정한 값이 아니다. 초기 전체 빌드와 수정 후 재빌드를 수행하고 최종 통합 검사를 통과했다.

## 아직 하지 않은 검증

실제 flash, radio/ROS 노드 연결, STM32 실시간 지연/스택, 전류·회전·실제 추력 비율, 자세 외란, 15mm 근거리 ToF, 실제 기체 질량/프로펠러 모델 일치, 이동 패드/접촉/바운스 및 비행 시험은 미수행이다. 전체 upstream 테스트를 모두 실행한 것도 아니다. 기존 동작의 소스/인터페이스 보존과 선택한 native 회귀 검증을 완료한 실험 후보로 취급한다.
