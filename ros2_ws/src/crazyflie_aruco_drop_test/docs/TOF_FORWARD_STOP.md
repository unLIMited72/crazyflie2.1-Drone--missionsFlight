# baseline_v2: 패드 근접 + 원시 ToF 급변 → 즉시 공중 정지

이 문서는 과거 패드 근접 정책의 개발 기록입니다. 현재 기본 동작은 [마커50cm 일회 충족 후 ToF 감소 종료](MARKER_RANGE_TOF_STOP.md)이며, 아래 패드 거리/예측 만료 조건은 적용하지 않습니다.

이 문서는 이전의 1초 추가 전진 정책을 대체한다. 추가 상승·추가 전진·감속 대기를 하지 않는다. MARKER_STOP_TEST에서만 적용하며 DRY_RUN에는 공중 정지를 적용하지 않는다.

## 현재 동작

1. 이륙 후 고정 높이에서 기존 마커 접근·정렬을 수행한다.
2. 최신 유효 마커 관측이 가로/yaw 정렬 조건을 만족하면 카메라→기체→수평 세계 좌표로 변환한다. 마커 법선 수평 방향으로 기체 쪽15cm를 이동한 점을 패드 중심 모델로 사용한다.
3. 다음 관측까지 Flow 유효 속도로 수평 위치를 갱신한다. Flow가 무효이면 송신 명령 적분 모델로 구분한다. 영상 소실 후 최대10초, 추정 패드 중심 수평 거리38cm 이내를 접근 구역으로 정의한다. 38cm는 접지/기체 전체가 패드 안에 있다는 조건이 아니며 센서가 패드 경계를 보기 시작하는 접근 구역이다. 오래된 영상/속도/설치 오차로 실제 위치와 다를 수 있다.
4. 새 원시 range.zrange가 최근0.75초 내 최대 원시 값보다100mm 이상 감소하고, 직전 샘플보다도 감소 중이면 즉시 tof_stop을 반환한다. 반등/상승 또는 같은 값 유지에서는 종료하지 않는다. health 유효성은 트리거 조건에 사용하지 않는다. health만 무효로 변하고 raw 거리가 그대로면 종료하지 않는다. 유한 raw 값0..65535mm를 처리하며 무효 상태의 거리 변화도 포함한다.
5. 이 검사와 STOP을 일반 이동용 센서 검사보다 먼저 처리해, 같은 시점의 ToF/고도 오류로 종료 명령이 가려지지 않게 한다. 새 E 샘플은 큐로 소비하므로 한 제어 주기 사이에 수신된 급변/복귀를 최신 snapshot으로 덮어쓰지 않는다. 연속 샘플 간격 및 수신 후 나이는 각각250ms 이내여야 한다. 간격이 초과되면 비교 이력을 초기화한다. 연속 수신된 값들의 비교 구간은 최대0.75초다.
6. 같은 제어 주기에서 generic STOP setpoint 후 disarm(false)을 송신한다. 상승·전진·착륙 명령을 추가하지 않는다. 이후 이동 송신을 차단한다. 새 G 블록의 armed=false가 없으면 disarm_confirmation_missing으로 기록한다.

제어20Hz / E 로그20Hz다. '즉시'는 감지한 제어 주기에서 요청한다는 뜻이며 센서·무선·호스트 지연 및 펌웨어 적용 지연이 있다. 로그 사이에서 끝나는 미수신 센서 변화는 감지할 수 없다. STOP/disarm은 모터 정지 요청이지 배터리 전원 차단이 아니다.

## baseline_v2 인터페이스

운용자 플래시 경로: $WORKSPACE/crazyflie_firmware/baseline/artifacts/baseline_v2/cf2.bin.

baseline/docs/tof_guard/DESIGN.md와 SENSOR_HEALTH_DESIGN.md, baseline/firmware/src/modules/src/crtp_commander_generic.c와 platformservice.c를 확인했다. raw range.zrange는 uint16 mm다. baseline_v2의 EKF 급감 보류는 raw 거리를 변경하지 않는다. ddHealth.tofHealth는 센서 health이고 EKF 수용 여부가 아니다. tofProcCnt도 수용 확인이 아니다. HOLD/UNRESOLVED 직접 로그는 없다.

generic STOP은 zero setpoint, arming=false는 supervisor disarm 경로다. STOP API 실패 때도 disarm을 시도한다. M3 패드 보정이 없는 baseline_v2에 맞춰 m3_enabled=false다. 이번에 firmware를 다시 플래시하지 않았고 live firmware 식별과 실제 모터 정지는 확인하지 않았다.

## 이전 정책의 18:32:13 실행 분석

원본: runs/aruco_drop/2026-11-18_18-32-13_e147942d.

- 18:32:51.643: raw782→462mm, -320mm/54.5ms. 당시 MARKER_LOST, 마지막 유효 영상8.73초 전, 해당 health 무효.
- 기존 정책은 MARKER_LOST/오래된 영상에서 트리거하지 않았고 TOF_STOP_TRIGGERED 및 STOP 명령이 없었다.
- 접근 이후 송신 높이는0.978672m로 일정했다. 로그에서 별도 상승 목표나 TOF_FORWARD는 없었다. 관측된 실제 상승의 원인을 이 사실만으로 확정할 수 없다.
- 이후 BATTERY_LOW로 NORMAL_LANDING 전환했지만 height command disagreement로 명령이 거부됐다. 최종 CONNECTION_LOST, disarm 미확인이다.
- 새 로직 오프라인 재생: 첫 급감 수신 후 약13ms의 다음 제어 주기에서 종료 조건 성립. 추정 패드 수평 거리6.8cm, 마지막 영상 나이8.74초, Flow 속도 전파다. 실제 패드 위치나 실제 정지 검증이 아니다.

재생 결과: results/aruco_drop_implementation/raw_tof_stop_183213.json.
재생 도구: tools/review_raw_tof_stop.py. 원본 로그를 수정하지 않는다.

## 실행

```bash
cd ros2_ws
./tools/aruco_drop_test.sh --check --marker-stop-test
# 실제 이륙/접근/공중 모터 정지:
./tools/aruco_drop_test.sh --fly --marker-stop-test --approve-air-stop --viewer
```

config/test_params.yaml: tof_jump_threshold_m=0.10, tof_jump_window_s=0.75, tof_pad_horizontal_max_m=0.38, tof_pad_prediction_max_s=10.0, tof_trigger_max_age_s=0.25. 기존 tof_forward_duration_s/tof_forward_mps 설정 및 TOF_FORWARD 상태는 제거했다.


## 이전 정책의 18:47:24 실행 분석

원본 runs/aruco_drop/2026-11-18_18-47-24_7fbee479에서 접근 중 인접 raw 샘플 최대 변화는29mm다. 기존의 인접 샘플100mm 조건은 전체 하강/반등을 놓쳤다. STOP 송신은 없었으며 최종 종료 사유는 operator_signal이다. 접근 중 높이 명령은0.978113m로 일정했다.

현재는 최근0.75초 이내의 raw 변화도 비교한다. 100mm 임계값과35cm 패드 거리 조건은 유지한다. 새 로직의 원본 로그 재생에서는 raw984→874mm, 약0.738초간110mm 하강에서 트리거된다. 당시 추정 수평 거리33.5cm, 영상 나이1.54초다. 해당 raw 수신 약20.5ms 뒤의 제어 주기이며 추가 전진/상승 명령은 없다. 이는 오프라인 조건 재생이지 실기체 STOP 전달/모터 정지 확인이 아니다.

상세 결과: results/aruco_drop_implementation/raw_tof_stop_184724.json. 여러 샘플로 분산된 변화, 느린 드리프트 제외, 수신 공백 후 이력 초기화 등을 포함해126개 시험을 통과했다.

## 이전 정책의 전체 송신 경로 검증

이전 정렬 관측을 획득한 후에는 현재 영상 소실 또는 현재 마커 미정렬로 저장된 패드 위치를 지우지 않는다. 기존 Flow 속도/명령 모델로 접근 거리를 갱신한다. 새 정렬 관측이 오면 위치를 갱신하지만 새 관측이 종료의 필수 조건은 아니다. 이전 관측의10초 유효기간 및35cm 거리 조건은 유지한다. 초기 정렬 관측 자체가 없으면 패드 위치를 만들어내지 않는다.

종료 로그에 prior_aligned_marker_frame/time, current_marker_visibility_required=false, current_marker_alignment_required=false를 추가했다.

18:47:24 로그를 실제 FSM.step, MotorStopInterface.execute, RadioBridge.stop까지 재생하되 전송기는 가짜 객체로 교체했다. 177번 정렬 프레임(1.54초 전)을 기준으로 raw984→874mm/0.738초, 패드 중심33.5cm, 마커48.0cm, 패드 끝단15.9cm에서 tof_stop → send_stop_setpoint → disarm(false) 호출을 확인했다. 현재 마커는 fresh=true, aligned=false였다. 정지 인터페이스에 detection=None, visual_stable=False를 전달해도 STOP/disarm이 실행됐다. 이후 이동 명령은 거부됐다.

결과: results/aruco_drop_implementation/full_stop_path_184724.json. 현재 마커가 완전히 없는 경우와 현재 마커가 미정렬인 경우 모두 별도 회귀시험으로 확인했다. 이 검증은 호스트 호출 경로의 검증이며 실제 무선 전달/펌웨어 적용/모터 출력 확인이 아니다. 실제 비행은 하지 않았다.


## 현재 정책: H 제거 / 하강 중 즉시 종료

H 검출 모듈, 화면 오버레이, h_pad_candidates 기록, 설정 및 관련 실행 문서를 제거했다. 과거 실험 원본 영상/로그와 분석 결과는 보존했다.

19:05:10 성공 비행은 당시 ±변화 조건에서875→979mm 반등으로 종료됐다. 하강100mm 조건이 먼저 성립했을 때 패드 거리는37.3cm여서35cm 조건 밖이었다. 현재 접근 구역을38cm로 조정하고 하강 방향만 수용한다. 하강량 문턱100mm, 비교창0.75초, 이전 마커 관측 최대10초는 유지한다. 현재 마커 재검출/재정렬은 필요하지 않다.

현재 제어 시각(stamp + A age), 저장된 tof_samples 큐, 상태 전이의 검사 전 순서를 반영해 로그를 재생했다. 변경 전 정책 재생은 실제 로그와 같은20947.186680812초에서 발동했다. 변경 후는20946.836441705초에서 발동한다: 995→878mm/0.554초, 직전 샘플 대비-19mm, 패드 중심37.32cm. 실제 종료보다0.35024초 이르다. FSM→STOP 인터페이스→가짜 무선 전송기의 STOP/disarm 호출 및 이후 이동 차단을 확인했다. 결과: results/flight_review_190510/downward_only_replay.json.

이는 새 정책의 오프라인 재생이며 더 이른 종료에서 실제 패드 착륙까지 검증한 결과는 아니다. 반등 시에는 누적 감소량이100mm 이상 남아 있어도 발동하지 않는 회귀시험을 포함해131개 시험을 통과했다. 과거 분석 결과는 당시 정책/재생 버전의 기록이다.
