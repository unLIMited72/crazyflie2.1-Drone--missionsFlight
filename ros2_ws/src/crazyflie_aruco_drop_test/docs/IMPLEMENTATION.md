# 구현·감사 보고서 — 2026-11-18

## 후속 수정: M1 카메라 설정 승계

사용자 요청에 따라 M1 번들 `results/m1_prepared_VHK7H2/bundle/settings.json`의 회전 행렬 `[[0,0,1],[-1,0,0],[0,-1,0]]`와 위치 `[0.025,0,0.01]m`를 적용했습니다. 다른 최근 번들 IBRKmO/aChw1w와도 일치합니다. intrinsic 파일도 SHA256이 동일합니다. 출처·해시·원본 검증 상태는 `config/m1_camera_profile.json`에 보존했습니다. 이 값은 실측이 아닌 사용자 승인 근사값이며 metric_verified/extrinsics_measured는 false를 유지합니다. 정확히 승계한 DRY_RUN에 한해서 이를 허용하며 CONTROLLED_DROP_TEST의 거리 검증을 우회하지 않습니다.

이하 최초 구현 시점의 “외부 파라미터 미입력으로 기본 비행 차단” 설명은 이 후속 변경으로 대체됩니다. 현재 실행 명령은 `./tools/aruco_drop_test.sh --check`와 `./tools/aruco_drop_test.sh --fly --viewer`입니다. 영상만 확인했던 이전 명령에는 --fly가 없었습니다.


## 범위와 최신 요청 반영

독립 ament_python 패키지 `crazyflie_aruco_drop_test`를 추가했습니다. M1 런타임, Mission Manager, 경로 계획기에 대한 import/실행 의존성이 없습니다. 기존 펌웨어 및 M1 소스는 수정하지 않았습니다. 실물 통신·비행·모터 정지·flash는 이번 작업에서 실행하지 않았습니다.

초기 요구서 이후 사용자가 변경한 동작을 우선했습니다.

- 지상에서 마커가 없어도 기체 상태 점검 후 이륙합니다. 최초 관측 전에는 제한된 yaw 탐색을 합니다.
- 영상 공백만으로 착륙/중단하지 않습니다. 기존 관측이 있으면 기체 XYZ/yaw에 따라 상대 위치를 예측하여 접근합니다. 관측 이후 최대 3초/.30m/휴리스틱 오차 .15m 한도로 이동하며, 한도 초과 시 착륙 없이 높이 유지·yaw 탐색합니다. 재관측 후 접근을 재개합니다.
- 예측만으로 근접/상승을 승인하지 않습니다. 이동 기록은 `prediction.csv`에 분리합니다. 영상 공백 대기 시간은 임무 제한 시간에서 제외합니다.
- 사용자 제공 총중량 **35g**을 설정/이론적 낙하 분석에 반영했습니다. 질량을 이유로 실기체 제어 게인을 임의 변경하지 않았습니다.

## 조사 결과 및 재사용

실제 확인한 프로젝트는 `ros2_ws`, `$WORKSPACE/crazyflie_firmware`, `~/NanoCockpit_Calibration`, `$WORKSPACE/Drone/Dynamic_Drone_Missions_ROS2`, `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL`입니다. 요청한 `~/Dynamic_Drone_Missions_ROS2`는 해당 위치에 없고 `~/Drone/` 하위에서 확인했습니다.

재사용한 최소 코드:

| 원본 | 새 파일 / 변경점 |
|---|---|
| `cf_mission1/camera.py` | `camera_receiver.py`: CPX metadata-v10/CRC/160 Mono8 수신을 복사, device sequence/tick 보존 |
| `cf_mission1/radio.py` | `radio_transport.py`: 검증된 A–H log TOC와 cflib transport를 독립 복사, 미사용 reset/level-height 등 기존 메서드는 호출하지 않음 |
| `config/camera_raw.json` | 같은 내용의 독립 설정 복사; 실제 intrinsic 수치 아래 표기 |
| `telemetry.py`의 health bit 해석 | `radio_bridge.py`: baseline-v2 health word 검사 원리를 재구현 |

새로 작성한 모듈은 ArUco 검출, 관측 추적, 접근 제어, 예측 유도, FSM, safety guard, motor stop interlock, radio bridge adapter, ROS node, 비동기 logger, replay, analysis입니다. 복사 소스 감사 SHA256은 `source_audit.json`에 저장합니다. 외부 cflib가 시스템에 없으면 기존 telemetry_test venv의 site-packages를 추가합니다. 기존 코드/의존성 설치를 덮어쓰지 않습니다.

SITL에서 참고한 소스:

- `crazyswarm2_ws/src/dynamic_drone_m3_guidance/src/core.cpp`: 검출/pose freshness 분리, `sqrt(2*a*거리)` 기반 제동 속도 제한과 지연 여유. 새로운 저속 정지 마커 접근에 적용했습니다. 실제 제동 능력은 미검증입니다.
- `dynamic_drone_m3_guidance/config/m3_guidance_integrated_v2.yaml`: border margin, 관측 연속성, pad safe region. 이동 피드포워드/terminal coast/이동 로버/큰 패드 설정은 이식하지 않았습니다.
- `crazyflie_final_landing/src/final_landing_fsm_core.cpp`: touchdown dwell과 **명령 이후 수신한 새로운 supervisor 상태의 disarm 확인**을 구분하는 원칙. 지상 착륙 종료에도 적용했습니다. disarm bit 확인은 개별 모터 RPM 확인과 다릅니다.
- 기존 `Dynamic_Drone_Missions_ROS2/.../aruco_core.cpp`에서 직사각형 코너 모델과 reprojection 계산을 대조했습니다. 시뮬레이션의 카메라 offset .03m 등을 실측 extrinsic으로 사용하지 않았습니다.

## 펌웨어 및 명령 인터페이스

사용자가 지정한 `baseline/artifacts/baseline_v2/cf2.bin`의 SHA256은 `501d8393695d6b95b44b8f181a5d7f6d93017109ba4736a596ae712a44e24bcb`입니다. manifest와 실제 파일 해시가 일치합니다. 소스 HEAD는 `d794c5ca081d19aa1e1bbcb6fd4a3711784fb8b1`입니다. 이것은 디스크상의 근거이며 **현재 연결 기체의 flashed image를 읽어 확인한 결과가 아닙니다**.

`crtp_commander_generic.c`의 hover decoder는 XY 속도를 body frame으로, Z를 modeAbs로 해석합니다. 실제 호출은 `commander.send_hover_setpoint(vx_body, vy_body, yawrate_deg_s, height_estimator_m)`입니다. 호스트 내부 yaw rate는 rad/s이며 송신 시 deg/s로 변환합니다. `send_velocity_world_setpoint`와 혼용하지 않습니다. `vz`는 측정값으로 기록하고 직접 송신하지 않습니다. 이륙/상승/착륙은 절대 Z 목표의 slew로 구현합니다. 하드웨어 지원 TOC를 연결 때 모두 검사하며 없거나 type이 다르면 시작하지 않습니다.

저수준 `send_stop_setpoint()`는 generic STOP(type 0) 패킷이고, firmware stopDecoder는 초기화된 영 setpoint를 유지하도록 작성되어 있습니다. 모터 정지/낙하를 의도하는 명령이며 송신 후 arming false를 요청합니다. high-level `stop()`은 high-level trajectory를 중단하는 별도 명령입니다. commander priority 때문에 low-level 스트리밍과 섞어 사용하지 않습니다. `stabilizer.stop` emergency 파라미터는 supervisor emergency 조건에 연결되므로 본 시험에서 사용하지 않습니다. emergency 이후 재시작 조건과 실제 출력 지연은 기체에서 검증하지 않았습니다.

조사한 supervisor 소스에는 commander age 500ms 경고, 2000ms shutdown 조건이 있습니다. 명령을 보내지 않는 것과 특정 시점에 STOP을 송신하는 것은 같지 않습니다. 링크 단절 시 명령 도달/착륙/STOP 응답을 보장할 수 없습니다. 프로세스가 예외 상태에서 송신을 멈추면 펌웨어 watchdog이 개입할 수 있습니다.

ToF health는 last-valid/ever-valid/ever-seen/API error/age를 검사합니다. 유효 health bit도 EKF 융합 완료를 증명하지 않습니다. `range.zrange`는 raw ToF mm → m 변환, `stateEstimate.z`와 구분합니다. 추정기 reset counter, EKF bounds/estimator ID, quaternion 유효성, 배터리, 자세, 위치/속도 제한을 검사합니다. 접지/패드 전환으로 ToF-Z 차이가 갑자기 변하면 영상 소실과 다른 센서 이상으로 처리합니다.

## 실제 사용 카메라 파라미터

캘리브레이션 ID: `aideck_160x160_20261116_validated_capture`.

```
K = [[92.67435378941106, 0, 79.87387367802873],
     [0, 92.61620306598999, 80.5759853027277],
     [0, 0, 1]]
D = [-0.06966254417545603, 0, 0, 0, 0]
```

raw 160×160 Mono8, 추가 crop/flip/resize/rotation 없음. 원본 calibration status는 **PROVISIONAL_REQUIRES_STABILITY_AND_METRIC_VALIDATION**입니다. `R_BC`, `t_BC`는 null/NOT_MEASURED입니다. 따라서 실제 자동 비행은 metric/code dimensions/extrinsics 검증과 측정값 입력 전에는 차단합니다. unit test의 이상적인 전방 장착 행렬은 실측값이 아닙니다.

DICT_4X4_50 ID4, 코너 간 가로 .21m·세로 .20m의 직사각형 object points를 사용합니다. 검정 코드 크기를 종이 크기와 혼동하지 않도록 별도 확인 플래그를 둡니다. 검출 크기, 코너, bbox, 폭/높이/면적 점유율, 중심 오차, rvec/tvec, depth/range, reprojection, 처리 시각과 거부 이유를 기록합니다. 근접 판정 기본값은 폭·높이 **모두 78% 이상**, 코너 경계 여유 ≥5px, 중심 오차 ≤.08, yaw 오차 ≤.15rad, PnP depth ≤.22m, 5개 이상 관측/.5초 안정입니다. 관측 동일 frame을 반복 사용해 안정 관측 수를 늘리지 않습니다.

Planar PnP는 저해상도/정면에 가까울 때 법선이 불안정할 수 있습니다. reprojection/거리/중심/yaw/연속 관측 검사를 적용하지만, 실제 ID4 배치에서 오차 분포와 평면 자세 모호성은 아직 실측하지 못했습니다. 영상 점유율은 패드 중심 도달 증거가 아닙니다.

## 유도·상승·착륙과 승인

영상 중심 오차를 R_BC로 body 좌우/상하에 변환하고, PnP 면 법선으로 yaw를 별도로 정렬합니다. 전진은 정렬되었을 때만 수행하며 점유율 증가에 따라 감속하고 제동 거리 상한을 적용합니다. 시각 정렬의 높이 보정은 새로운 프레임당 한 번만 적용합니다.

영상 손실 때 예측은 마지막 마커 body 위치를 onboard XYZ/yaw로 등록한 위치를 사용합니다. 실제 촬영시간이 없으므로 지연 보상된 ground truth는 아닙니다. 예측 접근 중 높이는 유지하고, 예측 완료를 영상 성공으로 기록하지 않습니다. 한도 후 탐색은 yaw만으로 ±.35rad입니다. 첫 관측이 없으면 마커 좌표를 만들어서 전진하지 않습니다.

근접 후 수평/수직 속도가 작게 유지되면 해당 시점의 Z를 저장하고 목표를 **Z+.10m**로 설정합니다. .04m/s 목표 slew, 높이 여유 제한, 실제 고도 도달/안정 확인 후 다음 단계로 전환합니다. APPROACH_ONLY는 상승 없이 착륙합니다. DRY_RUN에서는 motor-stop 예정 이벤트를 남기고 정상 착륙합니다.

착륙 목표는 올라가지 않으며, ToF·지상 기준 Z·속도·목표고도·연속 접지 증거를 확인한 뒤 STOP/disarm을 송신합니다. 이후 새로운 G block의 armed=false가 있어야 disarm 확인으로 기록합니다. 실제 모터 출력은 별도 계측이 없어 확인되지 않습니다. landing timeout 또는 height disagreement를 착륙 성공으로 기록하지 않습니다.

위험 모드는 설정의 enable_drop/보호 장치/패드 측정과 PRE_STOP_CHECK 시점의 실행별 승인 서비스가 모두 필요합니다. 패드 중심의 추정기 좌표 XYZ, XY 허용오차, 상대 낙하 높이, 속도, 자세를 최종 확인합니다. 승인은 10초 내 1회, STOP 이후 hover/재arming 금지입니다. BENCH_TEST는 프로펠러 제거·고정 확인 후 STOP API 송신 경로만 시험하며 회전 중 정지 실증은 별도입니다.

## 상태별 처리

| 상태 | 완료 조건 / 실패 처리 |
|---|---|
| PREFLIGHT_CHECK | 신선한 A/B/D/E/F/G, 정상 센서·배터리·지상 상태 1초; 준비 불가 시 시작하지 않음 |
| WAIT_FOR_MARKER | 선택한 경우에만 지상 관측 대기, 시간 제한 착륙 없음 |
| ARMING / TAKEOFF | 새 armed 상태 확인 / 목표 고도·안정; timeout 또는 상태 이상은 예외 처리 |
| MARKER_APPROACH / ALIGNMENT / NEAR_MARKER_CHECK | 유효 영상으로 순차 검증; 영상 소실 시 MARKER_LOST |
| MARKER_LOST | 예측 접근 → 한도 소진 시 yaw 탐색; 관측 복구 후 접근 재개; 영상 대기 timeout 없음 |
| STOP_HORIZONTAL_MOTION | 실제 저속 유지 후 Z 기준 저장 |
| ASCEND_10CM / STABILIZE | 상대 목표 도달 및 안정, 총 상승/높이 제한 |
| PRE_STOP_CHECK | DRY_RUN은 착륙, 위험 모드는 최신 승인·최종 조건; 승인 timeout은 정상 착륙 |
| NORMAL_LANDING | 하강·연속 접지 증거, 착륙 timeout은 성공 처리하지 않음 |
| MOTOR_STOP | 송신 이후 기록 지속, 지상 시험은 새 disarm 상태 확인 필요 |
| CONNECTION_LOST / TELEMETRY_INVALID / EMERGENCY | 불확실한 높이 명령을 계속 보내지 않음, 기록 유지. 자동 착륙 보장 없음 |

일반 상태 제한 기본 30초/능동 시험 120초입니다. 영상 대기는 제외합니다. 낮은 배터리/운용 거리 초과는 유효 상태 하에서 착륙 요청, 기체 상태 소실·고도 점프 등은 별도 예외입니다.

## 기록·분석 및 35g 반영

host monotonic / wall clock / Crazyflie timestamp / camera device seq,tick를 보존합니다. device tick은 시간 동기화되지 않았으므로 촬영 지연을 산출하지 않습니다. 명령 요청값·API 반환·실제 측정 상태를 구분하고 `delivery_confirmed:false`를 남깁니다. `MOTOR_STOP_CONFIRMED`를 추정으로 만들지 않습니다.

PNG 큐와 CSV 큐를 별도 thread로 처리합니다. frame queue 포화·저장 오류·record overflow를 기록하며 결측은 null입니다. CSV 각 행은 host_time + JSON payload입니다. headless 동작, 선택 OpenCV overlay, ROS status, offline replay/분석 명령을 제공합니다. rosbag 디렉터리는 예약하며 자동 bag 기록은 하지 않습니다.

분석은 고도/ToF, 속도, 자세, 중심, 오차, 점유율, PnP, 명령/응답, FPS, 수신 간격, 상태 전이를 그림으로 저장합니다. 낙하 요청이 있는 경우에만 실측 추정 높이와 등록 패드 높이로 이론값을 분리 계산합니다. 질량 .035kg, 낙차 .43m의 예는 약 **0.296s, 2.904m/s, 0.1476J**입니다. 공기저항 없는 정지 출발 모델이며 충격력은 정지 거리/시간 없이 계산하지 않습니다. 질량으로 낙하 시간이나 속도가 바뀐다고 가정하지 않습니다.

## 검증과 남은 사항

검증 결과 JSON/XML과 replay 결과는 `ros2_ws/results/aruco_drop_implementation/`에 있습니다. 합성 코드 검출, 실제 PNG 40장 replay, FSM/인터록 단위시험, ROS2 빌드 및 CLI/launch 로딩을 수행합니다. 실제 과거 영상 40장에서는 ID4 유효 검출 0건입니다. 이 결과는 기록/거부 경로 검증이며 ID4 실물 인지 성공으로 보고하지 않습니다.

현재 미검증: live firmware identity, 실제 radio 연결/명령 전달, live video, 실제 카메라 장착/거리 정확도, 35g 기체의 제동·고도 응답, 패드 등록/발판 여유, 실제 상승/착륙/모터 정지/낙하 응답. 특히 sensor fault 때 host가 안전한 착륙을 보장하지 못하고 watchdog이 개입할 수 있습니다. 이 한계를 제거하려면 펌웨어/독립 고도 근거 및 실기체 계측이 필요하며 이번에는 펌웨어를 변경하지 않았습니다.

정확한 단계별 실행 명령은 패키지 README에 있습니다. 기본 설정으로 가능한 첫 단계는 영상/telemetry 기록입니다. 자동 비행은 외부 파라미터·실측 검증 설정을 준비한 뒤 별도 명령으로 활성화합니다.

## 후속 수정: 15:37:33 실패의 이륙 회귀시험

M1Runtime의 WAIT_READY/ARMING/TAKEOFF 및 HostEstimator의 vertical_only/continue_without_valid_flow 처리를 참고했습니다. min_battery_v=3.1, ready=2s, arming settle=1s/timeout=3s, takeoff slew=.2m/s를 적용했습니다. 이륙 목표 .65m와 별도 높이 명령 오차 제한은 기존 정지 마커 시험 설정을 유지합니다. M1의 지도 등록/rebase/경로 실행은 가져오지 않았습니다.

Flow invalid는 수직 단계에서 허용하고, DRY_RUN 접근에서는 상태 저하로 기록하며 XY 벡터 .12m/s 상한을 적용합니다. ToF/estimator invalid는 개별 오류 이름으로 분리했습니다. 배터리/운용 범위 초과로 착륙할 때는 중요 센서 검사를 다시 통과해야 명령을 송신하도록 변경해, 저전압 오류가 다른 오류를 가리던 문제를 제거했습니다. 지상 준비 검사 실패 시 연속 안정 시간을 초기화합니다. 잠긴 오류 상태가 ok로 표시되지 않도록 마지막 오류도 상태 출력에 반영합니다.

회귀 자료: `tests/fixtures/startup_94c88a03.json`은 원본 실행 telemetry.csv에서 8468.3~8471.9 host monotonic 초의 센서 기록을 추출한 것입니다. 이 기록은 실제 실패 시의 상태이며 새 제어기의 폐루프 실비행 결과는 아닙니다.

## 15:45 실패 후 M1 TAKEOFF 직접 적용

이륙 프로파일은 `m1_takeoff.py`에 M1Runtime TAKEOFF의 실제 식을 옮겼습니다. 지상 추정 Z와 M1 지상 기준 .04m로 local_target을 등록한 후, `height += clip(target-height, -.2*dt, .2*dt)`로 진행합니다. 이륙 중 현재 EKF Z+5cm로 목표를 끌어내리던 제한은 제거했습니다. 절대 목표고도·수직 명령·고도 유효성 검사는 유지합니다. 착륙 제어는 이 변경의 대상이 아닙니다.

완료 판정도 M1 immediate branch와 같이 실제 Z 오차 <.10m, 목표 명령 오차 <.01m, 실제 속도 ≤.35m/s, supervisor flying bit를 함께 확인합니다. arming/송신 허용은 armed bit만 보는 대신 M1의 ddSafety.flags motor permission 및 supervisor can-fly bit를 확인합니다. M1 식과 새 프로파일 결과를 직접 비교하는 시험을 추가했습니다.

수신 허용은 M1 `period*3*5`에 맞춰 A/B .75초, D/E/F 1.5초, G 3초입니다. 이 구간의 지연으로 명령을 중단하지 않습니다. 무제한 단절 허용은 아니며, 음수 고도·추정기 고장·실제 모터 허용 상실은 수신 지연과 구분합니다.

15:45 기록에서 최초 오류 시 EKF Z=-.03206m, ToF=0m였습니다. 이전 명령은 0.07613m에서 0.03091m로 내려갔습니다. 이륙 프로파일의 잘못된 추정고도 추종은 수정했지만, ToF 0의 물리적 원인이나 수정 후 실비행 성공은 아직 확인하지 않았습니다. 설정 takeoff_height_m=.65는 M1 지상 좌표 기준 목표이며 송신하는 local Z는 시작 지상 추정값에 따라 조금 다릅니다.

M1 `ros_bridge.py`와 동일하게 --fly 시작 시 로그를 시작하기 전에 kalman.resetEstimation을 1→0으로 요청하고 2초 대기하는 기존 cflib 방식도 적용했습니다. 영상 확인/--check/벤치 모드에서는 추정기를 reset하지 않습니다. 이륙 준비 timeout은 radio 초기화와 reset이 끝난 뒤부터 계산합니다. 비행 중 reset은 수행하지 않습니다.

## 15:53 실행 후 최신 요청 반영

실행 `2026-11-18_15-53-55_b597cba1`: 1602 처리 프레임 모두 target_not_detected, 검출된 ID 없음. TAKEOFF 완료 후 최초 관측 anchor가 없어 yaw 탐색만 했고, 이후 TELEMETRY_TIMEOUT_G로 중단되었습니다.

이에 최초 anchor가 없어도 InitialSearch가 초기 방향으로 .08m/s, 최대 1.2m/20초 전진하도록 구현했습니다. 지상 마커 검출 없이 이륙한 뒤에만 동작합니다. 한 프레임 유효 관측에서 전진을 멈추고 연속 관측 후 시각 유도로 전환합니다. 탐색 한도는 재진입으로 초기화하지 않습니다.

사용자의 추가 지시에 따라 DRY_RUN telemetry_age_checks=false로 수신 시간 초과 판정을 제거했습니다. 마지막 수신값과 age 진단값을 분리하여 기록합니다. no-data/connection-lost/sensor-invalid는 시간 초과와 구분합니다. 위험 모드에는 명시적인 최신 상태 조건을 유지합니다. 이전 문서의 DRY_RUN 수신 age 제한 설명은 이 변경으로 대체합니다.

## 16:06 실행 수정: M1 수직 이륙 및 수평 전환 경로

최초 지상 준비 단계에서 raw vx/vy가 약 .15→.49m/s로 증가했으나 vz는 거의 0이었습니다. 새 패키지의 3D ground-speed/.4m/s SPEED_LIMIT 검사 때문에 준비 판정을 통과하지 못했습니다. M1은 vertical_only에서 XY 속도를 제어 판단에 사용하지 않습니다.

이제 INIT/PREFLIGHT_CHECK/ARMING/TAKEOFF는 `m1_startup.py`의 M1 전용 검사 경로로 분리했습니다. 지상 Z=.04±.04m, |vz|<.05m/s, 펌웨어 허용 여부로 준비를 판정합니다. 해당 구간에는 별도로 추가했던 raw XY 속도/이동거리, EKF Z 하한, 고도 점프, ToF-Z 차이 검사를 중첩하지 않습니다. M1의 EKF 상태 및 Z 분산 .5, 펌웨어 오류/모터 허용, 배터리3.1V, 수직 모드 기울기20도, 비현실적인 |vz|>2m/s 검사는 유지합니다. M1과 같이 지상/arming 및 지상 기준 +.10m 이하 이륙에서는 ToF 무효를 예외 처리합니다. 무한 지상 준비 대기를 임의 10초/30초 timeout으로 종료하지 않습니다.

수평 전환은 M1 immediate branch의 고도 오차 <.10m, 높이 명령 오차 <.01m, 원시 3D 속도 ≤.35m/s, flying bit 조건이며, 추가 dwell은 없습니다. 전환 시 host 항법 기준점을 다시 잡아 지상 XY 드리프트를 운용 거리로 계산하지 않습니다. 비행 중 펌웨어 EKF reset은 하지 않습니다. 항법 단계 원시 속도 .4m/s 검사도 M1의 비현실적 속도 >2m/s 판정으로 대체했습니다. 명령 속도 제한과 최초 전진 탐색 한도는 그대로입니다.

`tests/fixtures/startup_6c36023a.json`은 실패 실행 원본 상태에 raw F/G에서 읽은 분산/펌웨어 상태를 결합한 재생 자료입니다. 이 자료로 수정본의 arming/이륙 명령 발생을 확인하지만 실제 기체 이륙 성공으로 해석하지 않습니다. 별도 시험은 현재 저장소의 M1Runtime 원본 AST에서 grounded/reached 식을 읽어 같은 입력의 판정을 비교합니다.
