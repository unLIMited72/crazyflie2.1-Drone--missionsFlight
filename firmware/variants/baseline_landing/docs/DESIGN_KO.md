# 착륙 공통 추력 설계

## 기존 동작 보존과 내부 변경

출발점은 `baseline/firmware`, 원본 BIN hash `501d8393695d6b95b44b8f181a5d7f6d93017109ba4736a596ae712a44e24bcb`이다. 신규 요청이 없을 때 기존 position/attitude/rate PID와 mixer 경로를 유지한다. `landingIsActive()`가 참인 동안에만 다음을 수행한다.

1. Stabilizer가 직전 controller의 Legacy collective를 원자적으로 한 번 캡처한다. 진입 직전 제어주기의 값으로, 네 모터 출력 평균이나 PWM 재생 값이 아니다.
2. 기존 commander/supervisor 처리 이후 로컬 setpoint만 XYZ disable, roll/pitch=0°, yaw=진입 heading으로 구성한다. 기존 setpoint timestamp를 유지하고 watchdog을 갱신하지 않는다. 외부 hover/velocity 패킷 형식과 송신 흐름은 그대로다.
3. 외부 position PID 실행을 생략한다. 기존 mode-change 재초기화가 위치 적분기/필터를 재설정한다. 내부 attitude/rate PID는 계속 실행하되 적분항을 유지해 저출력 포화 중 windup을 방지한다. D 필터 이력을 매 주기 초기화하지 않는다.
4. A 또는 B collective와 PID torque를 별도 mixer로 배분한다. roll/pitch 우선, 남는 여유로 yaw를 배분한다. 4개 명령 평균을 collective로 유지하며 0..가용 per-motor command 범위를 지킨다. 자세 보정을 축소한 경우 `rpScale`, `yawScale`로 기록한다. 기존 battery compensation → cap → motorsSetRatio를 거친다.
5. 완료/FAULT 시 torque까지0, motorsInhibit, supervisor disarm을 적용한다. 이 latch는 재부팅 전까지 유지하며 일반 hover 또는 재arming으로 해제되지 않는다.

지원은 **PID + Legacy output + Kalman estimator**다. 다른 controller/estimator에서는 시작을 거부한다. 신규 기능이 없을 때 PID gain/기존 Flow/ToF/EKF 수학은 바꾸지 않았다. 강제 정지의 raw override 우선순위 수정은 기존 일반 경로에도 적용된다.

관련 파일: `landing_core.c` 순수 수치/상태기, `landing_thrust.c` RTOS/센서/제어 연결, `stabilizer.c` 출력 선택, `controller_pid.c` 위치 PID 생략, `attitude_pid_controller.c` 적분 유지, `motors.c` 강제0/override 방지. commander/supervisor에는 기존 STOP/disarm을 새 상태기로 알리는 작은 hook만 추가했다. 기존 통신 패킷 번호/필드 의미는 변경하지 않았다.

## A: 정확한 명령 곡선

`u=clamp(elapsed_ms/500,0,1)`

`U=U_entry × 0.5 × [1-ln(1+9u)/ln(10)]`

0/100/200/300/400/500ms에서 진입 직전 공통 명령 대비 약50.0/27.6/16.9/9.7/4.3/0%다. 이 비율은 collective 명령 단위다. battery compensation과 모터 모델 최소 추력 때문에 실제 PWM 또는 실제 추력이 같은 비율을 정확히 따르지는 않는다. THRUST_MIN 아래에서는 일부 모터가 곡선 종료 전0이 될 수 있다.

전체 모터 PWM에 배율을 곱하지 않는다. 저 collective에서는 차동 자세 보정을 모두 유지할 여유가 없어 먼저 yaw, 필요하면 roll/pitch도 줄인다. 엄격한 평균 추력과 무제한 자세 제어를 동시에 보장하지 않는다. 낮은 추력, 바람, 접촉 외란에 대해 수평 유지가 보장되는 버전은 아니다.

A는 단조 감추력이다. 마지막 제동 기능이 아니며500ms 완료 전에 패드에 닿을 수 있다. A에는 새로운 접촉 검출을 붙이지 않았고 정상 스케줄 종료 또는 기존 STOP/FAULT로 끝난다.

## B: 모델 호버 추력 비율

질량 m을 kg으로 받아 `T_hover=m×9.80665 N`, `U_hover=T_hover/(4×THRUST_MAX)×65535`로 변환한다. 기존 baseline의 cubic voltage→thrust 모델과 inverse battery compensation을 사용하며 `thrustSi`를 Legacy 필드에 직접 넣지 않는다. 실제 추력 보증이 아닌 **보정 모델상 뉴턴 기준**이다.

baseline config의 THRUST_MAX=.12N/rotor이면 전체 모델 상한은 .48N이다. 35g 호버는 약.343N, 150%는.515N으로 상한을 넘는다. 따라서 그 요청을 낮은 값으로 몰래 clamp하지 않고 거부한다. 130%는 약.446N이지만 배터리·모델·자세 여유도 통과해야 한다. 프로펠러/모터 모델과 실제 기체가 다르면 이 계산은 유효하지 않다.

가용 출력은 현재 배터리의95% 전압에서 cubic 모델이 예측한 per-motor force와65535 상한 중 작은 값이다. B는 제동 요구 collective가 그 값의95% 이하인지 검사한다. 배터리3.3~4.4V 범위 밖, NaN, 실행 중 헤드룸 상실이나 PWM cap 발생은 FAULT0이다. 보수적인 정적 모델 여유이며 실제 모터 지연/노화/부하를 측정한 보증값은 아니다.

### 전환

- REDUCE: 호버 모델의50%로 즉시 진입. 최대80ms 또는 하강속도≥.35m/s이면 DESCEND로 이동한다.
- DESCEND: 수직 속도 목표 -.35m/s를 바탕으로 호버 대비 .65~1.15 범위에서 collective를 조절한다.
- FLARE: 남은 높이가 제동거리 기준 아래이면 요청한1.3~1.5배로 증가한다. 증가율은20 hover-ratio/s이며 고정 펄스 시간이 아니다. 이미 빨리 내려가는 상태에서는 REDUCE를 생략할 수 있다. 진입 시 제동거리 자체가 부족하면 시작을 거부한다.
- CONTACT: 하강속도가 -.12m/s 이상으로 줄면 목표 -.08m/s, collective .85~1.05배로 접근한다. FLARE 최대400ms, CONTACT 최대1500ms, 전체 기본3000ms(허용500~4000ms)다. 시간 초과는 정상 착륙이 아니라 FAULT0이다.
- DONE: 높이≤10mm, |vz|≤.12m/s, 최근150ms 내 낮은 높이에서 가속도 크기≥1.25g 및<4g의 징후, 이 조건의50ms 유지가 모두 필요하다. 단일 ToF 점프나 시간 경과만으로 DONE이 되지 않는다.

제동 기준:

`a_brake=.6×g×(brake_ratio×cos(roll)×cos(pitch)-1)`

`h_trigger=v_down²/(2a_brake)+v_down×.10+.25×g×.10²+.04`

추가 하강 가속도와 지연100ms, 여유40mm를 포함한 초기 근사다. 물리계 측정으로 동정한 값은 아니다. roll/pitch 각각10° 이내, 패드 수직운동 없음, 수평 속도는 호스트가 로버와 이미 맞춘 조건을 전제로 한다. 수평 정렬·로버 추종·마커 검출·마지막 전진4회는 바꾸거나 구현하지 않았다.

### 높이·속도·근접 제한

패드 상대 접촉 여유는 `valid_raw_ToF×cos(roll)×cos(pitch) - contact_offset`으로 계산한다. raw ToF를 기존 EKF에 추가로 넣지 않는다. 수직 속도는 Kalman 세계 vz를 사용하며 패드의 수직 속도는0으로 가정한다. ToF5개 이상/100ms 이상 연속 유효, 샘플 간격10~60ms, 거리 변화와 vz의 속도 차<.35m/s 및 residual<25mm일 때만 신뢰한다. **패드 경계의 거리 급락을 그대로 미분해 하강 속도로 쓰지 않는다.**

마지막 유효 거리의 최대75ms 나이 안에서 vz로 지연을 보상한다. 드라이버가 invalid라고 보고하면 즉시 신뢰를 잃는다. B 진입 높이는60~600mm이고 원시거리는10mm~2m 범위다. 이 수치가 센서의 최소거리 정확도를 보증하지 않는다. ToF guard가 보류하는 동안 EKF vz와 raw 거리 변화가 맞지 않으면 보정값을 지어내지 않고 거부/FAULT 처리한다. EKF reset/20ms 초과 갱신 지연/비정상 자세도 종료 조건이다.

**15mm 접촉 오프셋은 사용자 근사값이다.** 센서가 그 근거리에서 valid 값을 주지 못하면 접촉 확정이 불가능할 수 있다. 그때는 FAULT 정지이며 실제로는 약간 떨어져 접촉할 수 있다. 고정 시간 flare로 보완하지 않았다. 정확한 오프셋·발/패드 변형·근거리 센서 품질을 측정하고 필요하면 외부 접촉 센서를 별도로 설계해야 한다. 소프트 터치가 IMU 문턱을 넘지 않아도 DONE이 아니라 unconfirmed fault로 종료할 수 있다.

## 정지와 재시작 방지

raw override가 활성화되어 있으면 START 거부. 활성화 뒤 raw override가 켜지면 실제 driver 단계에서도0으로 막고 상태기에서 FAULT한다. `motorsStop()`은 override 및 idle 요구와 관계없이 CF2 brushed 모터에0을 전달하도록 수정했다. Stop 함수와4개 driver 출력 선택 함수의 실제 본문을 native mock hardware로 검사했다. 실제 타이머/전류 측정은 하지 않았다.

최종 latch는 모터 드라이버에서도 적용하고 auto-arming 요청도 거부한다. latch를 해제하는 무선 명령은 없다. 재비행은 착지·모터0 확인 후 전원을 끄고 바닥에서 재부팅/기존 초기화 절차를 거친다. 새 일반 setpoint가 와도 이전 임무로 복귀하지 않는다. 기존 watchdog을 끄거나 새 START로 연장하지 않는다. B가2초 이상 걸릴 수 있으므로 기존 명령 송신 루프는 계속 실행해야 한다. 그 명령은 watchdog용으로 수신되지만 활성 착륙 자세/collective를 덮어쓰지 못한다.

## 근거

[Bitcraze battery compensation 설명](https://www.bitcraze.io/2025/10/keeping-thrust-consistent-as-the-battery-drains/)의 비선형 motor-voltage/thrust 관계를 참고하고, 실제 baseline의 `motorsCompensateBatteryVoltage()`와 `platform_defaults_cf2.h` 계수를 확인했다. PWM 비율과 물리 추력 비율을 구분한 이유다. [AppChannel 공식 문서](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/crtp/crtp_platform/)의13:2를 신규 trigger/status에 사용한다. 제동/접촉 임계값은 이번 실험 설계값이며 제조사가 검증한 착륙 정책이 아니다.
