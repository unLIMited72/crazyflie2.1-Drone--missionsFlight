# baseline_v2 — ToF transient guard v1 — 빌드 및 검증

## 산출물

사용 파일: `baseline/artifacts/baseline_v2/cf2.bin`
원래 Telemetry 기준본: `baseline/artifacts/telemetry_original/cf2.bin`
현재 `baseline/firmware/build/cf2.bin`은 새 후보와 동일하다.

| 항목 | 원래 Telemetry | ToF guard 후보 |
|---|---:|---:|
| BIN 크기 | 311072 B | 312224 B |
| Flash 정적 사용 | 310616 B | 311768 B |
| RAM 정적 사용 | 103312 B | 103364 B |
| CCM 정적 사용 | 55640 B | 55640 B |
| 로그 / parameter | 584 / 336 | 584 / 336 |

새 BIN SHA-256:
`501d8393695d6b95b44b8f181a5d7f6d93017109ba4736a596ae712a44e24bcb`

ELF 크기 5306312 B, SHA-256:
`0bbbfe4ee4d07ff4f4756ff79be183e2f014b7d55039db488b6fa23b8f612c81`

메모리 차이는 보관된 원본 산출물 기준이다. 버전 metadata 차이도 포함될 수 있다.
동일 환경의 원본 clean rebuild와의 엄밀한 코드 크기 비교라고 주장하지 않는다.

## 빌드

로컬 원본 Git에서 기록된 기준 커밋과 vendor 커밋의 metadata를 복원했다.
외부 네트워크 패키지 다운로드 없이 기존 ARM GCC 10.3.1을 사용했다.
기준 커밋: d794c5ca081d19aa1e1bbcb6fd4a3711784fb8b1.
작업 branch: feature/tof-transient-guard, 미커밋 Telemetry+guard 변경 포함.

```bash
cd $WORKSPACE/crazyflie_firmware/baseline/firmware
make cf2_defconfig
make -j8
```

처음에는 기존 BIN/ELF/설정만 있던 디렉터리에서 전체 소스를 컴파일했다.
최종 보완 후 증분 컴파일/링크까지 exit 0 확인. `.config`는 원본과 byte-identical.
초기 shallow Git의 tag 부재로 describe 메시지가 있었으나 로컬 tag/history 복원 후
최종 빌드에서는 해결되었다. 최종 빌드 로그에 compiler warning/error/fatal 없음.

## 오프라인 검증 결과

- 실제 Kalman/CMSIS를 링크한 native 26개 시나리오 PASS (UBSan 활성화).
- 지상2cm·비정상값 후 이륙·200ms 활성화·급감 첫 샘플·장애물 지속·timeout·기준점 보존.
- 복귀3회·invalid/gap 복귀 초기화·무측정 timeout·정상 하강/착륙·비행 flag 순간 손실.
- 운동/자세로 설명되는 거리 변화·stale/future/duplicate·EKF reset·timestamp wrap.
- NaN/Inf/잘못된 noise/자세 입력 거부.
- 정상 ToF+Flow replay의 S/P가 원래 측정 함수와 bit-identical.
- 장애물 첫 샘플에서 원본 추정이 낮아지지만 guard는 상태/공분산을 그대로 유지함.
- 보류 중 실제 예측/프로세스 노이즈 갱신 지속.
- 25ms/50ms에 대한 시간 기반 문턱, 공백 이후 불일치, 실제 새 측정으로 복귀 완화.
- 완만한 표면 전환을 검출하지 못하는 알려진 한계도 시험에 명시.
- 기존 Host 8개 PASS, C ddHealth 전이 시험 PASS, A~H ELF 타입/크기 검사 PASS.
- 원본/후보 ELF 전체 로그·parameter 이름/타입/flags 동일.
- 원본 host, Supervisor, ddHealth, Flow driver/math, Kalman core, PID/Commander 소스 보존 검사 PASS.
- git diff --check PASS.

시험 과정에서 harness의 헤더/초기화/링크 stub 누락을 수정했다.
착륙 시험의 25ms 내 8cm 계단 입력은 정상 연속 하강 시퀀스로 수정했다.
firmware 검출 기준을 시험 통과를 위해 완화하지 않았다.

## 재실행

```bash
cd $WORKSPACE/crazyflie_firmware/baseline
bash verify.sh
```

증거는 `evidence/`에 있다. Native 시험은 RTOS/실센서/모터/무선/폐루프 비행 시험이 아니다.
실제 RangeStatus와 근거리 특성, task 시간/stack/CPU, 실제 비행 flag, 장애물 통과,
가림 중 Flow 영향 및 비행 안정성은 검증하지 않았다. Flash도 실행하지 않았다.
