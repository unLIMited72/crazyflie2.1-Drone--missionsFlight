# baseline_v2 플래시 및 실기체 확인

대상: Crazyflie 2.1 + Flow deck v2. 이 파일은 초기 실험 후보이며 실기체 비행 검증 전이다.

## 플래시

프로펠러를 제거하고 Crazyradio를 PC에 연결한다. cfclient/수신기 등 radio 사용 프로그램을 종료한다.
기체를 끈 상태에서 전원 버튼을 약3초 눌러 파란 LED 두 개가 깜빡이는 부트로더 모드로 진입한다.
주변에서 부트로더 모드인 기체는 대상 한 대만 둔다.

```bash
cd $WORKSPACE/crazyflie_firmware
./telemetry_test/.venv/bin/cfloader flash \
  baseline/artifacts/baseline_v2/cf2.bin stm32-fw
```

정상 실행 중이며 실제 URI를 알고 있다면 대안으로 사용한다. URI는 기체 설정으로 교체한다.

```bash
./telemetry_test/.venv/bin/cfloader flash \
  baseline/artifacts/baseline_v2/cf2.bin stm32-fw \
  -w radio://0/80/2M/E7E7E7E7E7
```

완료 전 전원/Crazyradio를 분리하지 않는다. 실제 플래시는 이번 개발 작업에서 실행하지 않았다.

## 파일 확인 및 원본 복귀

```bash
cd $WORKSPACE/crazyflie_firmware/baseline/artifacts/baseline_v2
sha256sum -c SHA256SUMS
```

원래 Telemetry로 돌아갈 때도 동일한 부트로더 준비 후 다음 명령을 사용한다.

```bash
cd $WORKSPACE/crazyflie_firmware
./telemetry_test/.venv/bin/cfloader flash \
  baseline/artifacts/telemetry_original/cf2.bin stm32-fw
```

프로젝트 상위 `crazyflie-firmware/build/cf2.bin`은 별도의 PAD-only 파일이므로 사용하지 않는다.

## 확인 순서

1. 프로펠러 없는 지상 상태에서 정상 부팅, Flow deck 인식, 기존584 logs/336 parameters,
   range.zrange와 ddHealth 측정값 확인. 지상 근거리 invalid에서 이후 유효값으로 회복되는지 확인한다.
2. 이 벤치 단계에서는 supervisor flying=false이므로 guard가 활성화되지 않는다.
   손으로 들어 올리고 아래에 프레임을 넣는 것만으로 비행 중 gate 보호 시험을 했다고 볼 수 없다.
   flying flag를 억지로 바꾸는 명령은 제공하지 않는다.
3. 별도 통제된 비행 시험에서 장애물 없는 이륙/호버/정상 하강/착륙부터 baseline과 비교한다.
   목표 높이, raw range, 추정 Z/Vz, reset counter, Flow health, supervisor 상태를 함께 본다.
4. 충분한 통과 여유가 있는 짧은 가림 조건에서 비교한다. 가림 전 15cm 이상 정상 바닥 관측과
   비행 상태가200ms 이상 확보되어야 보호 활성화 조건이 성립한다.
5. 고도 급변, 큰 수평 드리프트, reset, 가림 후 높이 회복 지연이 있으면 gate 통과 성공으로 판정하지 않는다.
   원본 로그와 비교하고 원본 BIN으로 복귀해 원인을 분리한다.

기존 로그에는 guard mode/accepted count가 없다. 따라서 raw10Hz와 추정값만으로 전체40Hz
측정의 거부 여부를 확정할 수 없다. 상태별 정밀 관측은 디버거의 `tofGuard` 또는 별도 후속 계측이 필요하다.
300ms 초과 가림은 장시간 고도 유지가 검증된 동작이 아니다. 이 후보는 자동 착륙/중단 동작을 추가하지 않는다.
