# 정렬 속도2배 및 종료 전 기수 들기

후속 변경: [좌우±10cm·정렬 중 전진·8cm ToF 감소·전진2회·pitch-up5°](CONTINUOUS_APPROACH_TOF.md)가 현재 기본 동작이다. 아래는 이전 설정의 기록이다.

사용자 지정: 좌우/yaw 정렬을2~2.5배 빠르게 하고, 기존 종료 전1m/s 명령 다음에 기수 들기 약20° 명령을 보낸 뒤 종료한다. 구현은2배를 선택했다.

MARKER_STOP_TEST 영상 정렬에만 alignment_speed_scale=2.0을 적용한다. center_gain 실효값0.2→0.4, 최대 vy0.15→0.30m/s, yaw_gain0.5→1.0, 최대 yaw rate0.4→0.8rad/s(약45.8°/s)이다. 최초 탐색, 일반 DRY_RUN, 전진 최대0.3m/s, 좌우8px/yaw10°/0.25초 안정 조건, yaw 필터, 영상 소실 후 수평 정지 정책은 유지한다. 이득/상한이2배라는 의미이며 실제 정렬 완료 시간이 정확히 절반이 된다는 뜻은 아니다. Flow 무효 시 기존 합성 수평 속도 제한도 유지한다.

## 종료 순서

마커 실측 직선거리50cm 이하 일회 래치 →이후 기존 원시 ToF 감소 조건 →아래 순서:

1. hover vx=1m/s, vy=0, yaw rate=0, 기존 목표 높이로1회 송신하고0.05초 대기.
2. zDistance roll=0°, API pitch=+20°, yaw rate=0, 같은 목표 높이로1회 송신하고0.05초 대기.
3. STOP setpoint 후 disarm(false). 이후 이동 명령 차단.

두 번째 패킷은 첫 번째 속도 명령을 자세/높이 모드로 대체한다. 실제 속도1m/s나 실제 기수20° 도달을 기다리지 않는다. 총 명령 대기는0.10초이고 통신/OS 스케줄링으로 정확한 물리적 지속 시간은 보장되지 않는다. 기수 들기는 전진을 제동하는 방향이므로 종료 시점과 낙하 위치에 영향을 줄 수 있다. 추가 고도 목표 변경은 없다.

전진 전 확인할 추정기/높이/자세/모터 허용/통신 상태가 없으면 두 추가 명령을 생략하고 STOP한다. 첫 번째 전송/대기가 실패하면 pitch 명령으로 진행하지 않는다. 어느 전송/대기가 실패하거나 KeyboardInterrupt가 발생하더라도 finally에서 STOP/disarm을 시도한다. 무선 전달 또는 실제 모터 종료를 보장하는 의미는 아니다. tof_stop_pitch_up_enabled=false로 두 번째 자세 명령만 비활성화할 수 있다.

## FLU와 API pitch 부호

FLU는 전방+X, 좌측+Y, 위쪽+Z이다. 오른손 법칙의 수학적 +Y 회전은 기수를 아래로 돌리므로 기수 들기20°는 수학적 pitch−20°이다.

Crazyflie의 이 경로는 별도의 Euler attitude pitch 관례를 쓴다. 확인한 로컬 baseline 소스:

- baseline/firmware/src/modules/src/crtp_commander_generic.c의 zDistanceDecoder와 legacyZDistanceDecoder는 수신 pitch를 attitude.pitch로 그대로 전달한다. 두 프로토콜의 차이는 yaw rate 부호이며 여기서는 yaw0이다.
- baseline/firmware/src/modules/src/controller/position_controller_pid.c에서 전진+vx 속도 오차에 attitude->pitch=-runPid(...)를 사용한다. 즉 전진 가속은 음수 attitude pitch, 기수 들기는 양수 attitude pitch이다.
- cflib commander.send_zdistance_setpoint는 pitch를 반전하지 않고 패킹한다. send_setpoint의 pitch 반전 규칙을 이 API에 적용하지 않는다.

따라서 send_zdistance_setpoint(0,+20,0,height)를 사용한다. radio_bridge가 quaternion에서 계산하는 수학적 pitch와 이 API pitch의 부호를 혼동하면 안 된다. 이는 로컬 baseline 소스에 근거한 확인이며 탑재된 바이너리 동일성이나 실기체 방향 시험을 새로 검증한 것은 아니다. 펌웨어 수정/flash는 수행하지 않았다.

## 검증

자동 시험180개 통과. 이득과 포화 상한2배, DRY_RUN 비영향, 이상적 평면 정렬 수렴, 전진/기수 들기 각1회 및 높이 유지, 단계별 송신 실패/대기 실패/인터럽트에도 STOP, 재시작 차단, 잘못된 각도 거부, zDistance API의+20° 전송을 검증했다.

20:04:57 로그 모의 전송은 forward_pulse →pitch_up →send_stop_setpoint →disarm, 대기[0.05,0.05]로 확인했다. 결과: results/alignment_pitchup_20261118/tof_replay_200457.json. 실비행/실제 기수20° 도달/수정 후 착륙 결과는 검증하지 않았다.

비행 명령은 동일하다:

```bash
./tools/aruco_drop_test.sh --fly --marker-stop-test --approve-air-stop --viewer
```
