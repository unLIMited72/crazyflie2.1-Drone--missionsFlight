# PC/ROS: 하나의 cflib 연결 공유

선택한 연결 방식은 기존 PC/ROS 프로세스가 소유한 `Crazyflie` 객체를 공유하는 방식이다. 별도 CrazyRadio 연결을 동시에 열지 않는다. M3Client는 AppChannel 관측/상태만 처리하며 commander, arm, motor, reset 또는 파라미터 명령을 보내지 않는다.

## Python API

```python
import sys
sys.path.insert(0, '$WORKSPACE/crazyflie_firmware/baseline_m3/firmware/tools/m3/host')
from m3_client import M3Client, M3Error
from m3_protocol import Config, PadObservation, RoverMotion

# existing_cf: 기존 연결 객체. 시작/종료는 명령 timer 밖 worker에서 수행.
m3 = M3Client(existing_cf)
m3.start(Config(stationary=True, pad_height_m=0.26,
                pad_width_m=0.30, pad_length_m=0.30,
                sensor_z_body_m=calibrated_sensor_z))

# 실제 센서의 새로운 capture timestamp를 사용해 nominal20Hz 호출.
pad = PadObservation(camera_capture_monotonic,
                     pad_minus_drone_in_cf_world,
                     measured_position_sigma,
                     yaw_world_rad=pad_world_yaw,
                     tilt_rad=pad_tilt,
                     target_id=1, valid=True)
rover = RoverMotion(rover_capture_monotonic,
                    measured_rover_velocity_in_cf_world,
                    measured_velocity_sigma,
                    yaw_rate_radps=measured_rover_yaw_rate,
                    target_id=1, valid=True)
m3.send_observation(pad, rover)
status = m3.latest_status()  # None이면 오래됐거나 아직 없음
```

위 변수는 기존 카메라/로버 관측에서 공급해야 한다. 예시 자체는 실행형 자동 비행 스크립트가 아니다. 정지 시험에서도 로버 정지 확인과 신규 MOTION timestamp가 필요하다. 불확실성을 임의로0 또는 과도하게 작게 지정하지 않는다.

기존 명령 루프는 그대로 유지한다.

```python
existing_cf.commander.send_hover_setpoint(vx_body, vy_body, yaw_rate_deg_s, height_world_m)
```

cflib 인자 순서는 **vx, vy, yaw_rate, height**다. M3 relative position의 축과 Hover vx/vy의 축은 다르다. yaw_rate 명령은 deg/s, 관측 yaw_rate는 rad/s다. 세계 높이 datum은 지면이다. 패드 위25cm를 원하면 센서/원점 오프셋을 제외한 단순 예에서는 세계 height≈.51m이며 `.25`를 그대로 명령하는 것은 다른 목표다.

M3 예외 처리 시 기존 미션 상태기에 관측 실패를 전달한다. 예외를 잡아 fake 관측/반복 timestamp로 덮거나 END로 지면 모델을 강제로 되살리지 않는다. 클라이언트 clock worker가 일시 실패한 경우 `last_error`, 상태 age, firmware active를 점검한다. 상태 유실이 계속되면 외부 제어기의 사전 시험된 중단 정책을 사용한다.

정상 종료는 패드에서 벗어나 지면 기준 회복을 확인한 뒤 `m3.end()`와 `m3.close()`다. `end()`는 EXIT를 반환할 수 있다. 종료 후에도 status callback이 필요하면 BASE 확인 전 `close()`하지 않는다. 다음 세션은 새 M3Client를 만든다. close 실패 시에도 callback은 제거되며 펌웨어는500ms lease 정책을 적용한다.

## ROS 메시지 계약

`m3_ros_adapter.py`는 ROS 라이브러리 의존성이 없는 callback adapter다. ROS2 형태의 `sec/nanosec` stamp를 읽는다. ROS1 `secs/nsecs`는 upstream에서 변환해야 한다. 실제 노드/토픽 이름은 제공된 프로젝트에 없으므로 생성하지 않았다. 기존 노드에 아래 callbacks를 연결한다.

- `on_pad(PoseWithCovarianceStamped, ros_now_ns, target_id=1)`: frame_id=`cf_world`; position은 **패드중심-기체원점**을 EKF 세계축으로 표현. orientation은 패드 세계 orientation. position covariance 대각은 양수이며 같은 프레임의 불확실성.
- `on_rover(Odometry, ros_now_ns, target_id=1)`: header.frame_id와 child_frame_id 모두 `cf_world`; twist.linear는 세계속도, twist.angular.z는 세계 수직축 yaw rate. 일반 body-frame Odometry를 바로 넘기면 거부한다.
- `send_latest()`: 별도 관측 worker에서20Hz 호출. 둘 모두 신규일 때만 송신하고 기존 캐시를 계속 재송신하지 않는다.

```python
from m3_ros_adapter import ROSObservationAdapter
adapter = ROSObservationAdapter(m3)
# 카메라/로버 callback에서 capture 시각 기준 TF 변환을 마친 메시지를 전달
adapter.on_pad(pad_msg, node.get_clock().now().nanoseconds, target_id=1)
adapter.on_rover(rover_msg, node.get_clock().now().nanoseconds, target_id=1)
# 별도 timer/worker
adapter.send_latest()
```

camera optical axes → drone body → EKF world 변환은 upstream 책임이다. 카메라 외부 파라미터, 기체 자세 시각, 로버 odom origin/yaw, 패드 중심 위치를 맞춰야 한다. 송신 순간의 최신 자세를 오래된 영상에 적용하지 않는다. `/use_sim_time` jump/pause 또는 불일치 시 mapper는 실패를 유지하므로 clock 기준을 고치고 새 adapter/session으로 시작한다. 현재 테스트는 ROS 모양의 메시지로 수행했으며 실제 ROS executor/QoS/TF 연동은 검증하지 않았다.

## CLI는 벤치 연결 확인용

```bash
cd $WORKSPACE/crazyflie_firmware
./telemetry_test/.venv/bin/python baseline_m3/firmware/tools/m3/host/m3_cli.py --help
```

`--uri radio://...`만 주면 SYNC/status 확인 후 종료하고 M3를 활성화하지 않는다. `--stream --stationary`는 실시간 JSONL 입력을 받아 M3를 켠다. 이 CLI는 독립 연결을 소유하므로 비행 중 기존 cflib 프로세스와 동시에 실행하지 않는다. 실제 비행에서는 위 공유 객체 API를 사용한다.

JSONL은 `pad`와 `rover` 객체를 요구한다. 각 객체에 `captured_monotonic_s`, `target_id`, `valid`가 필요하다. pad에는 `relative_world_m:[x,y,z]`, `position_sigma_m`, 선택 `yaw_world_rad`, `tilt_rad`; rover에는 `velocity_world_mps:[vx,vy,vz]`, `velocity_sigma_mps`, 선택 `yaw_rate_radps`. 예전 캡처를 현재 timestamp로 바꾼 재생 입력을 실제 비행에 사용하지 않는다.
