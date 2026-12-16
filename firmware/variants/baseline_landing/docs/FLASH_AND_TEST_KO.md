# A/B 플래시 및 시험 순서

실제 플래시/모터 작동은 이번 작업에서 수행하지 않았다. 기체2.1 + Flow deck v2에 대한 실험 후보이다. 두 BIN 중 하나만 선택한다. 기존 프로그램의 raw motorPowerSet 착륙 경로와 중복 사용하지 않는다.

## 플래시

프로펠러를 제거하고 다른 Crazyradio 사용 프로그램을 종료한다. 기체 전원을 끈 상태에서 버튼을 약3초 눌러 부트로더 모드에 진입한다. 주변 부트로더 기체는 대상 한 대만 둔다. 완료 전에 배터리/무선 동글을 분리하지 않는다.

A: 진입50%에서500ms 로그 감소

```bash
cd $WORKSPACE/crazyflie_firmware
./telemetry_test/.venv/bin/cfloader flash   baseline_landing/artifacts/landing_a_log/cf2.bin stm32-fw
```

B: 감추력 → 센서 기반 제동 → 접촉 확인 정지

```bash
cd $WORKSPACE/crazyflie_firmware
./telemetry_test/.venv/bin/cfloader flash   baseline_landing/artifacts/landing_b_brake/cf2.bin stm32-fw
```

플래시만으로 실행되지 않는다. [공유 cflib trigger](INTERFACE_KO.md)를 기존 미션의 착륙 종료 위치에 연결해야 한다. query로A는profile1, B는profile2를 확인한다. 실제 URI로warm boot를 쓸 경우 기존 cfloader 명령 끝에 `-w radio://...`를 추가할 수 있다.

## 원래 baseline_v2 복귀

```bash
cd $WORKSPACE/crazyflie_firmware
./telemetry_test/.venv/bin/cfloader flash   baseline/artifacts/baseline_v2/cf2.bin stm32-fw
```

이 바이너리는변경하지 않았다. baseline_m3는 이번 복귀 대상이 아니다.

## 지상·비행 검증 구분

1. 프로펠러 없는 초기 상태에서 firmware profile, 로그 TOC, Flow/ToF와 기존 telemetry를 확인한다. disarmed/지상 START는 NOT_FLYING 또는 STOP으로 거부되는 것이 정상이다. flying flag를 억지로 켜는 도구는 제공하지 않는다.
2. raw override 상태에서 START가 거부되는지, 기존 강제 STOP이 네 모터 출력을 0으로 만드는지 안전한 출력 관측 환경에서 확인한다.
3. 고정 시험장비에서 자세 보정 차동 출력, curve/PWM, 배터리 전류를 관찰한다. A 곡선 끝에 torque가 남지 않는지, latch 뒤 hover/arm 명령으로 다시 돌지 않는지 확인한다. 재시험에는 전원 재부팅을 사용한다.
4. 제한된 기존 비행 범위에서 **트리거 없이** 일반 비행과 ToF guard 회귀를 먼저 확인한다. 기존 command/telemetry가 정상인지 검사한다.
5. A는 하강·충돌 가능성을 고려한 낮은 에너지의 시험으로 곡선과 자세 여유를 확인한다. 500ms를 기다리면 항상 착륙에 성공하는 것이 아니다.
6. B는 총질량, 센서-접촉면 오프셋, 프로펠러 모델을 측정한 뒤 추력 시험대와 근거리 range/IMU 응답을 확인한다. 약15mm를 정확한 값으로 단정하지 않는다. 패드/바닥 혼합, ToF invalid, EKF vz 오차가 FAULT를 만드는 조건을 확인한다.
7. 정지 패드부터 시험하고 그 후 수직 운동 없는 로버 직선 이동으로 확장한다. 수평 상대속도를 줄인 상태에서 시작한다. 기존 마지막 전진4회는 수정하지 않았으며 기울기0°가 수평속도0을 보장하지 않는다.

필수 기록: trigger 시각/sequence, 기존 명령, land 상태와 entry/target/applied/ratio, raw range, 추정 Z/Vz, 자세/각속도, 모터4개 출력 로그, 배터리, supervisor. B에서는 brakeDist/height/ToF age/impact 여부도 기록한다. DONE과 FAULT 정지를 구분한다.

통신 단절, 높이 불확실성, 잘못된 접촉 판단, 배터리 저하에서 부드러운 착륙은 보장하지 않는다. 현재 실패 정책은 출력0/disarm/latch이며 공중에서는 낙하할 수 있다. 안전한 시험 환경에서 이 정책부터 확인한다.
