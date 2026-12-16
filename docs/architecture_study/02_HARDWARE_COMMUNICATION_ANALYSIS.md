# 실기체 및 통신 분석

2026-11-15 · 읽기 전용 조사. 수치는 제공 자료의 관측값이며 비행 제어 성능 보증이 아니다.

## 1 실측 자료와 계산 정의

`MEASURED` 첫 ZIP 의 9 개 summary.json 전체와 analysis_half160_field/{trials,groups,fps_1s}.csv 를 직접 읽었다. 각 시행 분석 구간은 75 초, 총 675 초다. 거리 2/6/12m 는 trials.csv 의 분류이며 독립적으로 거리를 측정한 것은 아니다. 평균은 frames/75, 1 초 변동성은 75 개 고정 창의 모집단 표준편차, 시행간 SD 는 n=3 표본 표준편차다. 순간 FPS 의 역수와 실제 프레임 지연은 다르다.

| 거리군/시행 | 프레임 | 평균 FPS | 1 초 최소/최대 | 1 초 FPS 모집단 SD | 0 FPS 초/최장 연속 초 | 최대 미수신 s | mod256 gap |
|---|---:|---:|---|---:|---|---:|---:|
| near/1 | 3544 | 47.25333 | 14/61 | 15.297 | 0/0 | 0.413549527 | 955 |
| near/2 | 3494 | 46.58667 | 9/61 | 16.617 | 0/0 | 0.419960407 | 1006 |
| near/3 | 3570 | 47.60000 | 12/61 | 15.245 | 0/0 | 0.380265597 | 930 |
| mid/1 | 3232 | 43.09333 | 10/61 | 15.190 | 0/0 | 0.394754831 | 1266 |
| mid/2 | 3290 | 43.86667 | 13/61 | 15.007 | 0/0 | 0.384199401 | 1208 |
| mid/3 | 3351 | 44.68000 | 11/61 | 16.010 | 0/0 | 0.500021357 | 1149 |
| far/1 | 2643 | 35.24000 | 0/61 | 22.569 | 2/1 | 2.488618057 | 1856 |
| far/2 | 397 | 5.29333 | 0/12 | 2.607 | 9/2 | 3.364609915 | 4063 |
| far/3 | 2339 | 31.18667 | 0/61 | 21.238 | 2/1 | 2.456727521 | 2142 |

| 거리(자료상) | 시행 평균의 평균 | 시행간 표본 SD | 시행 평균 최소/최대 | 전체 1 초 최소/최대 |
|---|---:|---:|---|---|
| near (2m) | 47.14667 | 0.51502 | 46.58667/47.60000 | 9/61 |
| mid (6m) | 43.88000 | 0.79342 | 43.09333/44.68000 | 10/61 |
| far (12m) | 23.90667 | 16.24652 | 5.29333/35.24000 | 0/61 |

9 개 모두 summary 상 duplicate_frame_ids=0, tcp_eof=false, parser_error=null, stop_reason=deadline 다. 이는 재연결 시험을 통과했다는 뜻이 아니다. 원본 개별 프레임 CSV 는 첫 ZIP 에 없고 1 초 집계 CSV 만 있다. 순서 역전, 정확한 프레임별 누락 위치 및 capture age 는 UNKNOWN. 0 FPS 창 연속 길이는 고정 1 초 창의 길이일 뿐 실제 no-arrival 구간 길이와 동일하지 않다. 최대 미수신은 summary 가 시작·종료 경계를 포함하여 계산했다고 명시한 값이며 프레임 원자료로 재계산할 수 없다. summary 의 1 초 배열과 fps_1s.csv 는 이후 문서 무결성 검사에서 대조한다.

## 2 USB 연장 B 시험

`MEASURED` 두 번째 ZIP 의 video/frames.csv 에는 프레임 조립 완료 시각과 8bit ID 가 있다. video/fps_1s.csv 및 summary 와 프레임 수를 대조했다. 이 ZIP 은 영상 원본·exposure timestamp·송신 로그를 포함하지 않는다.

B 자료 재계산: 3717 프레임 / 75s = 49.56000 FPS, 1 초 최소/최대=8/61, 1 초 FPS 모집단 SD=14.58606. 프레임 간 최대 간격=0.612018722s. 경계 포함 최대 미수신=0.612018722s. 인접 동일 ID=0, mod256 gap 합=783. Host 시각 역전=0.

| B Radio 블록 | 수 | 관측 span s | (n−1)/span Hz | 최대 수신 간격 ms | CF timestamp 차이 범위 ms |
|---|---:|---:|---:|---:|---|
| AttitudeBatteryToF | 377 | 74.938229991 | 5.01747 | 205.870784 | 0~200 |
| StatePositionVelocity | 376 | 74.938597953 | 5.00410 | 205.849446 | 200~200 |

Radio 설정 period_ms=200, 관측 변수는 stateEstimate.{x,y,z,vx,vy,vz}, stabilizer.{roll,pitch,yaw}, pm.vbat, range.zrange 다. 위치·속도 블록 6 float=24 byte, 자세·배터리 float 4 개와 ToF uint16 로 구성 가능하나 실제 log storage type 은 TOC 와 수신기 소스 대조가 필요하다. 전체 샘플 753 개를 하나의 10Hz 동기 상태로 취급하지 않는다. 서로 다른 두 5Hz 블록이다. 패킷 시각은 로그 실행 시각이며 각 센서의 sampling epoch 와 반드시 같지는 않다.

summary 의 missing_toc_variables=[], errors=[]는 해당 선택 변수 수신 성공이다. 배터리·위치 값이 존재한다고 비행 중 EKF 정확도가 검증된 것은 아니다. USB 연장 A/B/A 비교 원자료가 없으므로 연장선이 개선 원인이라고 결론낼 수 없다. environment_pre.txt 는 wlo1, SSID aideck-nanocockpit, 2437MHz 와 USB 장치 설명 Crazyradio (PA)를 기록한다. 요청 장비 Crazyradio 2.0 과 계측 장치 동일성은 UNKNOWN 이다. 2.4GHz Radio/Wi-Fi 공존 성능은 이 단일 조건을 넘어 일반화하지 않는다.

## 3 Radio 계약과 대역폭

`CODE_VERIFIED` 로컬 cflib/crazyflie/log.py 의 MAX_LEN=26, uint24 ms timestamp unpack, period int(period_in_ms/10)을 확인했다. [공식 CRTP Log](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/crtp/crtp_log/)는 데이터 26byte 와 부팅 후 ms 시각을 설명한다. 최신 공식 V2 millisecond period 지원이 로컬 cflib/실기체 firmware 에서도 쓰인다고 단정하지 않는다. uint24 ms 는 약 4.66 시간에 wrap 한다(계산값). 재부팅과 wrap 은 session identity 로 분리해야 한다.

`PROPOSED` 제어용 로그는 pose/velocity, attitude/rates, supervisor/health 를 독립 블록으로 설계하고 변수별 source epoch, arrival epoch, 단위, 결측을 유지한다. 6float×50Hz 는 데이터만 1200byte/s(설계 예시)이며 CRTP/ACK/재전송/USB 비용을 포함한 전송 여유는 실측해야 한다. 5Hz 동시 영상 수신 시험은 50Hz 제어·로그 공존 검증이 아니다. 명령에 우선순위를 두고 로그 부하를 단계적으로 올려 deadline miss 와 지연 꼬리를 측정한다. 재연결 후 이전 목표를 재전송하지 않고 새 session 및 estimator 원점을 확인한다.

GoTo 는 기내에서 궤적을 생성하므로 Host 발행 부하는 작지만 명령 후에도 계속 실행될 수 있다. Velocity streaming 은 수정·제동에 적합하나 주기와 watchdog 의존성이 높다. 어느 경우도 송신 성공/서비스 응답을 물리적 도달로 해석하지 않는다. 최종 설계는 [04](04_PERCEPTION_LOCALIZATION_DESIGN.md), [09](09_MISSION_MANAGER_AND_SAFETY.md)를 따른다.

## 4 영상 상태 분류와 미션 영향

| 상태 | 판별 가능한 정보 | M1 | M2 및 Gate | M3 |
|---|---|---|---|---|
| 고속 정상 | 수신율·간격 안정, capture age 는 별도 | 지도 갱신 | 정렬 관측 누적 | 운동 추정 |
| 저속 지속 | 낮은 FPS, 단절 길이는 짧음 | 속도 제한 탐색 | 관측 확보 후 정지 상태 정렬 | 추정 불확실성 확대 |
| burst | 긴 간격 뒤 짧은 간격 집중 | 오래된 목표 변화 제한 | 개구부 신뢰도 부족이면 대기 | 현재값으로 오인 금지 |
| 짧은 단절 | last-arrival age 증가 | 안전 경로만 지속 | 접근 제한·제동 | FAR 만 제한 예측 |
| 긴 단절 | budget 초과 | 정지/재탐색 | 진입 금지 | 착륙 진입 금지 |
| 재연결 | session 변화 | 목표 재확인 | 통과 자격 재취득 | tracker 재초기화 |
| 지연 영상 | capture metadata 없으면 판별 불가 | 시간 오차 포함 | 정밀 보정 배제 가능 | terminal 사용 거부 |
| 순서 역전 | 긴 sequence+session 있을 때 식별 | fixed-lag 처리 | 이미 실행한 passage 취소로 회귀 금지 | 과거 상태 갱신 후 현재로 재전파 |
| 장기 미수신 | 통신은 살아 있어도 발생 가능 | 안전구역 종료 | 통로 안 정지 가능성 별도 | 상대 운동 고려 이탈 |

첫 ZIP 원거리 최대 미수신 3.364609915s 동안 로버가 일정 1m/s 이면 3.3646m 이동한다(ASSUMPTION 기반 계산). B 평균 49.56 FPS 에도 최대 0.612s gap 이 있어 평균으로 landing safety 를 결정할 수 없다. 목표 60Hz 는 측정 FPS 가 아니다.

## 5 시간과 하드웨어의 미확인 조건

Host 조립 완료시각은 capture 시각이 아니다. 두 ZIP 만으로 exposure→arrival 지연, Clock Offset, 영상 CRC 무결성, true capture 순서, 실제 flight envelope 를 구할 수 없다. 8bit ID 가 129→130 이라고 중간에 정확히 한 프레임만 생성됐다고 보장하지 않는다. modulo gap 은 reset·wrap·역전과 모호하며 총 유실 수의 정확한 추정치가 아니다. TCP byte ordering 은 응용 frame capture ordering 증거가 아니다.

[공식 NanoCockpit 문서](https://www.bitcraze.io/documentation/repository/aideck-gap8-examples/master/examples/nanocockpit/streamer/)는 HALF 160×160 이 전체 시야의 절반 해상도와 약간의 crop 이라고 설명한다. 현재 실측 binary 설정/commit 이 ZIP 에 없으므로 이 camera pipeline 과 동일한지는 UNKNOWN. 상태를 영상에 실어 보내지 않는 기본안에서도 capture sequence 와 시간 메타데이터는 별도 요구한다.

Flow/ToF/EKF 는 지면 텍스처·조명·표면 이동·높이에 영향을 받는다. 외부 위치 기준이 없으면 yaw 와 global XY 는 drift 가능하다. 실기체 최대/안정 속도·가감속·제동거리·비행 중 Radio jitter 는 TO_BE_MEASURED 이다. [공식 Supervisor](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/supervisor/)의 emergency stop 은 모터 정지이며 안전한 착륙과 같지 않다. 로컬 frozen supervisor.c 의 1000ms keepalive 상수는 확인했으나 실제 탑재 firmware version 과 command-loss 동작은 별도 검증해야 한다.

## 6 운영 규정의 충돌 가능성

운영 조건은 지상 통신 장비 Crazyradio 만 허용하며 영상 평가 화면도 요구한다. 내장 Wi-Fi, 외장 동글, 외부 AP 각각의 허용 여부는 이 문구로 확정할 수 없다. 기술적으로 Wi-Fi 영상+Radio 제어는 가능하지만 규정상 허용은 UNKNOWN 이다. 운영위원회에 세 구성을 구분해 서면 질의한다. GAP8 JTAG 필요성도 준비된 binary/bootloader 경로별로 다르므로 공식 튜토리얼의 요구와 주최 측 무지급 안내를 구분한다. 이번 조사에서는 통신·flash·ARM 을 수행하지 않았다.

## 원자료 식별

- `runs/half16060-ch6-near-r1-20261114-162954-1779b3a3-a81c-4b4e-b85c-fabccb63075b/summary.json`
- `runs/half16060-ch6-near-r2-20261114-164120-2411a459-c5b6-4b75-a189-9571e5a949c4/summary.json`
- `runs/half16060-ch6-near-r3-20261114-165130-1b8fa403-2040-4903-8e93-3f8f47e4704f/summary.json`
- `runs/half16060-ch6-mid-r1-20261114-163300-2f3bd2d0-1d4c-408b-877d-e233674008eb/summary.json`
- `runs/half16060-ch6-mid-r2-20261114-164408-657a0137-2143-4cad-98f5-df3c2d7c24e5/summary.json`
- `runs/half16060-ch6-mid-r3-20261114-164626-9115b862-d438-451f-bfa1-584b30136592/summary.json`
- `runs/half16060-ch6-far-r1-20261114-163546-17440743-4333-4dcb-a004-4785d531fc61/summary.json`
- `runs/half16060-ch6-far-r2-20261114-163829-f0fe6afb-e525-4d40-9ef4-cc59b61f43cb/summary.json`
- `runs/half16060-ch6-far-r3-20261114-164857-852475ac-5e17-46e7-a819-8ea4261935c1/summary.json`

두 ZIP 의 SHA256 및 전체 소스 위치는 [01](01_CURRENT_SYSTEM_AUDIT.md)의 증거 부록 참조.
