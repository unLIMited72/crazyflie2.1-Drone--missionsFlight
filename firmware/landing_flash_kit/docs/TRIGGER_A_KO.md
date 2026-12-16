# A 감추력 트리거 연결

이 문서는 flash 후 기존 비행 프로그램에 연결할 때 사용합니다. flash 스크립트는 landing trigger, arm, takeoff 명령을 보내지 않습니다.

## 연결 방식

기존 PC/ROS가 소유한 `Crazyflie` 객체를 공유합니다. CrazyRadio 연결을 새로 만들지 않습니다. 압축을 푼 실제 경로의 `host`를 Python import 경로에 추가하세요.

```python
import sys
sys.path.insert(0, '/실제/압축해제/landing_a_log_flash_kit/host')
from landing_a_example import prepare_landing_a, trigger_landing_a

# 비행 전 capability 확인. 기존 연결의 cf 객체를 전달.
landing = prepare_landing_a(existing_cf)

# 기존 착륙 조건이 만족한 시점의 별도 worker에서 한 번 호출.
# 이전 host motorPowerSet 감소를 동시에 호출하지 말 것.
result = trigger_landing_a(landing)

# callback만 해제. 기존 cf 연결은 유지.
landing.close()
```

파일을 실행/import하는 것만으로 기체가 연결되거나 동작하지 않습니다. `trigger_landing_a()`는 실제 감추력 동작을 시작하므로 단순 연결 확인에 사용하지 마세요. 연결 확인은 `prepare_landing_a()` 또는 `LandingClient.capability()`로 합니다.

기존 제어 명령 timer/watchdog 루프는 별도로 계속 실행합니다. `start()`/`wait_done()` 호출로 이 timer를 막지 마세요. firmware가 착륙 동안 이전 hover/velocity 목표를 다시 적용하지는 않지만 기존 supervisor/watchdog 정지는 항상 우선합니다.

## 동작과 실패

A 요청은 `start(1)`이며 진입 직전 collective50%에서500ms 로그 감소입니다. 내부 자세/각속도 PID는 유지하지만 XY/고도 유지가 감추력을 상쇄하지 않도록 분리합니다. 수평0° 목표가 수평속도0을 의미하지는 않습니다.

SDK는 capability를 확인하고 동일 sequence/바이트로만 제한 재전송합니다. START 전 capability 확인 실패에는 시작하지 않습니다. **START를 보낸 뒤의 거부/ACK timeout, FAULT, 완료 상태 timeout에는 기존 STOP와 disarm을 요청합니다.** 공중에서는 즉시 추력 정지가 될 수 있습니다. 이 정책을 검토한 뒤 기존 mission의 실패 처리와 연결하세요.

정상 DONE은 스케줄 완료이며 별도 접촉 센서의 성공 확인이 아닙니다. 실제4모터 출력 로그와 supervisor/기체 상태를 확인합니다. 완료/FAULT latch를 새 hover 명령으로 풀 수 없으며 바닥에서 전원 재부팅 후 재시작합니다.

기존 raw `motorPowerSet` 감소를 반드시 끄세요. 활성 override가 있으면 새 START는 거부됩니다. 이 패키지는 ROS 노드/마커 검출/접근/이륙/기존 전진4회 코드를 수정하거나 제공하지 않습니다.

## 진단

기존584 logs/336 parameters에 `land.*` 로그20개가 추가됩니다. state, sequence, start/end, entry/target/applied, torque 제한 등과 기존 모터4개 출력/자세/ToF를 함께 확인하세요. `land.applied`는 mixer의 collective 명령 평균이며 실측 추력 또는PWM 평균이 아닙니다.

SDK는 원래 공통 A/B 소스를 그대로 포함했지만, 이 패키지의 firmware는A/profile1만 지원합니다. A 전용 예제는profile1을 확인하고 `start(1)`만 호출합니다.
