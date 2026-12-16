# baseline_v2 — ToF transient guard v1 — 설계 및 변경 기록

Telemetry 기준 펌웨어에 게이트/링 아래 프레임 등으로 ToF 거리가 급격히 짧아지는 구간의
측정 수용 보호를 추가했다. A4/PAD 표면 높이 보정·Flow 격리는 포함하지 않는다.
이 기능은 장애물 인식기가 아니다. 설명하기 어려운 짧은 거리를 바닥 관측으로 사용하지 않는 정책이다.

## 측정 경로와 수정 위치

1. `zranger2.c`: raw 거리와 기존 ddHealth 기록은 유지한다. 같은 측정의 API 성공,
   RangeStatus=0, 0<거리<5m 조건을 만족할 때만 estimator 큐에 넣는다.
   이전에는 RangeStatus가 비정상이어도 API 읽기가 성공하고 5m 미만이면 큐에 들어갈 수 있었다.
   API read 실패 시 이전 raw 로그가 남는 기존 동작도 유지한다.
2. `estimator_kalman.c`: 측정 timestamp를 RTOS tick에서 ms로 변환하여 guarded ToF 함수로 전달.
   매 루프 시간/비행 상태를 갱신하고 EKF 초기화 때 보호 이력도 초기화한다.
3. `mm_tof.c`: 기존 투영 모델의 예상 거리와 HPH'+R을 계산한 뒤 보호 판정.
   ACCEPT일 때만 원래 `kalmanCoreUpdateWithTof()`를 호출한다.
   기존 함수 본문과 일반 scalar update 수학은 변경하지 않는다.
4. 신규 `tof_guard.c/.h`: STARTUP / NORMAL / HOLD / UNRESOLVED 관리.
5. Kbuild와 Python binding 소스 목록에 신규 모듈을 추가한다. 전체 SWIG 빌드 검증은 하지 않았다.

원본 대비 변경 파일의 정확한 목록·SHA·patch는 `../../artifacts/baseline_v2/`에 있다.

## 초기 시험 상수

| 항목 | 현재 구현 |
|---|---|
| 급감 문턱 | `0.03 + 2.0 * dt_seconds` m, 초과 시 판정 |
| 원시 거리 급감 | previousDistance - distance > 문턱 |
| 운동/자세 보상 급감 | 원시 급감 - (previousPrediction - prediction) > 문턱 |
| 음의 잔차 | prediction - distance > max(0.06m, 4*sigma) |
| sigma | sqrt(Pzz / projection² + measurementStdDev²) |
| 샘플 나이 | 최대 100ms, 미래/중복/역순/리셋 이전 샘플 거부 |
| 연속 측정 간격 | 최대 100ms, 초과하면 qualification/recovery 연속성 초기화 |
| 활성화 | flying + 투영 측정/예측 높이 각각 0.15m 이상 + 잔차 5cm 및 4sigma 이내가 200ms 지속 |
| 정상 복귀 | 연속 3개의 새 유효 샘플이 예측과 5cm/4sigma 이내, 기존 바닥 기준과 5cm 이내 |
| 복귀 완화 | 실제 새 측정의 stdDev 배율 3.0, 2.6, 2.2, 1.8, 1.4 후 1.0 |
| 짧은 보류 범위 | 300ms 이상이면 UNRESOLVED; 강제 수용하지 않음 |
| 지상 재설정 | supervisor flying=false가 연속 300ms면 STARTUP |

이 값들은 실기체에서 조정·검증하지 않은 초기 시험값이며 runtime parameter로 노출하지 않는다.
수정 후 재빌드해야 한다. 25ms는 드라이버 설정 주기이지 측정 간격 보장이 아니다.
실제 샘플 timestamp 차이를 쓴다. timestamp는 읽기 완료 후의 시간이며 정확한 노출 시작 시간이 아니다.

정상 활성 상태에서 100ms보다 긴 공백 후 도착한 첫 측정은 변화율을 신뢰할 수 없다.
이때 예상 거리보다 위 잔차 기준 이상 짧으면 급감 판정 없이도 HOLD로 들어간다.
공백 이후 현재 값을 무조건 새로운 정상 바닥으로 받아들이지 않는다.

## 지상·이륙·착륙

STARTUP에서는 유효한 근거리 측정을 기존 모델에 반영한다. 2cm라는 이유만으로 차단하지 않는다.
센서 status 비정상/0 거리/API 오류는 큐에 넣지 않으며, NaN/비정상 표준편차/자세는 모델 진입 전 거부한다.
0.15m는 보호 기능 활성화 높이이며 센서의 최소 유효 거리라는 뜻이 아니다.

STARTUP qualification은 실제로 도착한 유효 샘플들의 연속성을 검사한다. 드라이버에서 걸러진
비정상 샘플에 대한 별도 이벤트는 전달하지 않는다. 그에 따른 공백이 100ms를 넘으면 연속성이 끊긴다.
따라서 이 정책을 '모든 물리 센서 프레임이 200ms 동안 유효했음'으로 해석하면 안 된다.

비행 중 짧은 raw 값 하나로 지상이라고 판정하지 않는다. 비행 상태는 기존 Supervisor를 읽는다.
300ms 지상 debounce는 순간적인 flying=false로 HOLD가 풀리는 것을 피한다.
Supervisor 판단 자체가 틀리면 지상 구분도 틀릴 수 있다. 이륙/착륙의 실제 flag 타이밍은 미검증이다.
EKF reset은 보호를 STARTUP으로 되돌리므로 리셋 직후에는 급감 보호가 아직 활성화되어 있지 않다.

## HOLD와 복귀

거부한 ToF에 대해서는 상태 S와 공분산 P의 측정 보정을 아예 호출하지 않는다.
과거 값/예측값을 새 측정처럼 넣지 않고, raw 로그를 가짜 고도로 바꾸지 않는다.
IMU 예측·프로세스 노이즈·다른 측정·제어기는 기존대로 실행한다.

정상 수용한 마지막 거리를 자세 투영한 anchorZ와 그 시점의 world Vz를 저장한다.
world Vz는 R[2][0]*PX + R[2][1]*PY + R[2][2]*PZ로 구한다.
보류 중 anchorZ를 장애물 거리로 덮어쓰지 않는다. anchorZ+anchorVz*elapsed를 현재 자세로
거리 투영해 복귀 검사하며, elapsed는 최대 300ms로 제한한다.
따라서 EKF 예측이 장애물 쪽으로 끌려가도 그 예측만으로 복귀하지 않는다.

UNRESOLVED에서도 같은 복귀 조건을 만족하면 복귀할 수 있지만 시간 경과만으로는 복귀하지 않는다.
상태를 장시간 고정하거나 자동 착륙/모터/Commander 명령을 추가하지 않았다.
장시간 가림, 가림 중 큰 수직 운동, 가림 후 다른 높이의 바닥에서는 복귀가 오래 지연될 수 있다.
이 경우 고도 정확성을 보장할 관측이 부족하다. 이 펌웨어는 짧은 가림 실험 후보이다.

## 유지한 인터페이스와 범위

- 584개 로그와 336개 parameter의 이름·타입·flags가 원본 ELF와 동일하다.
- 기존 A~H, host receiver/config/types/health/selftest, ddHealth와 ddSafety 정의 유지.
- `ddHealth.tofProcCnt`는 dequeued ToF를 처리한 횟수이며 accepted update 횟수가 아니다.
  비정상 센서 샘플을 큐에서 제외하므로 카운터 증가량 자체는 달라질 수 있다.
- 센서 health valid는 바닥으로 수용했다는 뜻이 아니다. UNKNOWN_SURFACE를 센서 고장으로 표시하지 않는다.
- 추가 log/parameter가 없으므로 HOLD/UNRESOLVED 상태를 기존 텔레메트리에서 직접 읽을 수 없다.
  디버거에서 `tofGuard`를 보거나 native 시험으로 검사할 수 있다. raw/추정 상태 로그만으로
  모든 샘플의 수용 여부를 확정할 수 없다. Host E 블록 10Hz는 약40Hz 센서 전체 프레임을 포함하지 않는다.
- PID/Commander/Supervisor/Flow driver/Flow 수학/Kalman core 수학은 baseline과 동일하다.
- Optical Flow가 가까운 프레임을 추적할 때의 오차는 별도로 해결하지 않았다. Flow도 Z에 영향을 줄 수 있다.
- 기압계 보정은 기존 기본값인 비활성 상태를 유지한다. ToF 보류 시 자동 기압계 대체는 없다.
- 천천히 변하는 표면, 큰 추정 불확실성, 보호 활성화 이전의 장애물은 검출되지 않을 수 있다.
- 다른 estimator용 보호는 추가하지 않았다. cf2 + Flow deck v2의 Kalman 경로가 대상이다.
