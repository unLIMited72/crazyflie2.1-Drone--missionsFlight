# 신규 trigger 및 기존 PC/ROS 연결

기존 cflib Crazyflie 객체를 공유한다. 기존 commander 명령과 상태 A~H를 변경하지 않는다. 새 AppChannel13:2 prefix `0xD4`만 예약한다. M3의0xD3와도 다르지만 이 빌드에 M3 기능은 포함되지 않았다. raw motorPowerSet 감소와 동시에 사용하면 안 된다.

## Python 사용

```python
import sys
sys.path.insert(0, '$WORKSPACE/crazyflie_firmware/baseline_landing/firmware/tools/landing/host')
from landing_client import LandingClient

landing = LandingClient(existing_cf)  # 새 radio 연결을 열지 않음
cap = landing.capability()            # 비행 전 지원 profile 확인; 착륙 시작 아님
```

기존 마지막 전진/자세 전환 이후, 예전 호스트 motorPowerSet 감소를 실행하던 지점에서 아래 둘 중 설치한 firmware에 맞는 한 가지를 호출한다. **별도 worker에서 호출하고 기존 command timer를 막지 않는다.**

```python
# A firmware
accepted = landing.start(1)

# B firmware: 다음 호출은 A와 동시에 실행하는 코드가 아님.
# measured_mass_g는 배터리/Flow deck을 포함해 직접 측정한 정수 g 값.
accepted = landing.start(2, mass_g=measured_mass_g,
                         contact_mm=15, brake_ratio=1.3,
                         calibrated=True, timeout_ms=3000)

finished = landing.wait_done()  # 상태 DONE 수신; 실제 출력 로그/기체 정지는 별도 확인
landing.close()                # callback 제거; radio 연결은 유지
```

`contact_mm=15`는 임시 추정이다. `calibrated=True`를 측정 없이 기본으로 켜지 않는다. 현재 firmware config는2.1+ 프로펠러 모델이므로 실제 하드웨어도 확인한다. 질량 미제공, calibration 미확인, profile 불일치는 실행되지 않는다. B에서35g/150%는 모델 최대 추력 부족으로 거부될 수 있다.

START는 한 번 요청하고 재전송이 필요하면 같은 바이트/sequence만 사용한다. SDK 자동ACK가 아니라 firmware STATUS를 기다린다. 시작 실패/FAULT/status 유실/wait timeout에는 이 클라이언트가 기존 `send_stop_setpoint()`와 `platform.send_arming_request(False)`를 호출한다. **이는 비행 중 즉시 추력을 끌 수 있는 정책이다.** 정상 착륙 완료로 숨기거나 raw 모터 감소로 조용히 fallback하지 않는다. `capability()`만 실패한 경우는 시작하지 않았으므로 자동 STOP하지 않고 오류를 전달한다.

**B는 ToF 급락 직후가 아니라 최소100ms/5개 이상의 연속 유효 관측이 필요하다.** capability의 trusted-range flag가 없으면 SDK는 START를 보내지 않고 오류를 반환한다. 이 경우 자동 STOP을 호출하지 않으며 기존 미션이 계속 접근할지 중단할지 결정해야 한다. 현재의 급락 즉시 raw 감소 위치를 B 호출로 단순 치환하면 준비되지 않을 수 있다. START를 실제 보낸 이후의 거부/timeout은 위 STOP/disarm 정책을 적용한다.

현재 ROS 노드와 전진 명령 코드는 수정하지 않았다. 예전 raw motorPowerSet 경로를 호출하지 않도록 선택 분기를 실제 호스트에 연결해야 한다. capability 확인 전 비행하지 않는다. 반복 START용 새 client를 자동 생성하지 않는다. 완료 후 재비행에는 바닥 재부팅이 필요하다.

## Wire format v1 (little endian)

공통12byte header: `<BBBBII>`.

|offset|형식|내용|
|---|---|---|
|0|u8|0xD4|
|1|u8|version1|
|2|u8|QUERY1 / START2 / STATUS128|
|3|u8|QUERY는0, START는profile1(A)/2(B), STATUS는firmware profile|
|4|u32|nonzero sequence|
|8|u32|START: QUERY에서 받은 firmware ms; STATUS: 생성 ms; QUERY:0|

QUERY=12byte. IDLE에서 해당 sequence를500ms challenge로 등록한다. START의 시각은 firmware 현재 기준0~100ms age여야 한다. 호스트는 query RTT≤40ms를 요구하고 즉시 START한다. boot-time clock을 사용하므로 호스트 wall time을 넣지 않는다.

START=28byte, header 뒤 `<fHHHHHH>`:

|offset|형식|내용|
|---|---|---|
|12|f32|initial_ratio=.5 고정|
|16|u16|A duration=500ms 고정; B에서도wire값500 고정, B 전체시간은별도|
|18|u16|B 전체 질량 g,20..50; A는0|
|20|u16|B sensor-contact 거리 mm,5..60; A는0|
|22|u16|B brake ratio×1000,1300..1500; A는0|
|24|u16|전체 timeout ms,500..4000; A SDK는500|
|26|u16|B calibration확인1; A는0|

START를 검증한 challenge는 거부됐어도 소비한다. 나중에 비행 조건이 바뀌었다고 같은 rejected 요청이 자동 실행되지 않는다. 이미 accepted된 정확한 재전송은 시작시각/추력 캡처를 변경하지 않는다. 실행 중 새 sequence는 거부한다. 완료/fault 뒤에도 재실행하지 않는다.

STATUS=30byte, header 뒤 `<BBHfffH>`:

|offset|형식|내용|
|---|---|---|
|12|u8|phase: IDLE0 LOG1 REDUCE2 DESCEND3 FLARE4 CONTACT5 DONE6 FAULT7|
|13|u8|요청 응답 또는 주기 상태의 reason|
|14|u16|flags|
|16|f32|U_entry, Legacy collective 명령 단위|
|20|f32|목표 collective|
|24|f32|mixer 명령 평균; **실측 물리 추력이나PWM 평균이 아님**|
|28|u16|시작 이후 ms,65535 포화|

flags bit0 active, bit1 output latch, bit2 armed, bit3 supervisor motor-allowed, bit4 trusted range, bit5 torque allocation limited, bit6 impact evidence, bit7 raw override. `motor-allowed`가1이어도 별도 latch가 출력을 막을 수 있다.

reason: OK0, PACKET1, PROFILE2, OLD3, BUSY4, CONFIG5, NOT_FLYING6, CONTROLLER7, OVERRIDE8, SENSOR9, HEADROOM10, STOP11, TIMEOUT12, SATURATION13, RESET14, QUEUE15, CONTACT_UNCONFIRMED16.

응답은 nonblocking이다. 요청에는 즉시 해당 stabilizer 처리주기의 STATUS, 실행/종료 후에는20Hz 주기 STATUS를 보낸다. 최대4개 고정큐,1개/loop 처리,큐 대기100ms 초과 거부. overflow 중 실행하고 있었다면 FAULT0. STATUS ACK는 실제 모터0 측정 확인을 대신하지 않는다.

## 추가 진단 로그

기존 로그와 파라미터를 삭제/재정의하지 않는다. 새 `land.*`20개:

`phase, reason, reqReason, seq, reqMs, startMs, endMs, entry, target, applied, ratio, height, vz, brakeDist, rpScale, yawScale, yawTarget, flags, tofAge, tofValid`.

A `ratio`는entry기준, B는모델hover기준. height는m, vz는m/s(z-up), brakeDist는m, tofAge는ms다. A에서는B 전용 height/vz/brakeDist를 착륙 판정 자료로 사용하지 않는다. yaw target은진입시각고정deg. 기존 controller roll/pitch/yaw, gyro, motor4개출력, range.zrange, stateEstimate와 ddHealth/ddSafety를 함께 기록한다. 통신량을 고려해 필요한 로그 블록만 추가한다.
