# Revision 2 최종 권고

## 핵심 변경

**표준 STM32 EKF 의 Local XY/Z 위치·속도·Quaternion 을 Radio 기본 항법으로 사용하고, 완전한 영상 프레임이 조립되는 순간 최신 Radio 상태를 고정하는 구조를 권고한다.** 촬영 시각 동기화·capture-time 복원·fixed-lag replay 는 이번 기본 구현에서 제외한다. Revision1 은 보존했으며 변경 항목은[R2_10](R2_10_CHANGELOG_AND_CONSISTENCY.md)에 대응시켰다. 동시에 작성한[SQ 최종안](../sensor_quality_extension/SQ_10_FINAL_RECOMMENDATION.md)의 센서 신뢰도 정책을 적용한다.

CODE_VERIFIED 는 로컬 소스,RECORDED_TOC 는 B ZIP 의 과거 TOC,MEASURED 는 CSV 의 실측,PROPOSED 는 신규 설계다. 현재 실기체의 LIVE TOC·firmware binary 는 UNKNOWN 이며 접속/flash/ARM/모터동작은 수행하지 않았다.

## 실제 확인한 사실

1. `stabilizer.c`와 `kalmanCoreExternalizeState`는 stateEstimate 위치·world 속도·Quaternion 을 공개한다. 기본 펌웨어 수정 없이 로그를 받을 수 있다. 현재 ROS 메시지에 XY position 이 없는 것은 STM32 제공 불가의 증거가 아니다.
2. B 시험은 stateEstimate 위치·속도를 실제 376 회 기록했고, 저장 TOC 에는 Quaternion/gyro/Flow/covariance 도 있다. TOC 만 있는 변수의 실수신을 주장하지 않는다. 두 블록 5Hz 설정은 무선 최대치가 아니다.
3. `kalman.statePX/PY/PZ`는 body velocity 다. Quaternion 은 body→EKF local world 이며 Euler pitch 와 compressed pitch-rate 의 legacy 부호를 조심해야 한다.
4. `range.zrange`는 driver 거리버퍼이지 EKF Z 또는 RangeStatus 가 아니다. gyro 는 필터 후 deg/s, acc 는 G specific force 이며 ROS SI 변환이 필요하다.
5. 로컬 `tofSurface` 보정·로그는 SITL 조건부다. 실물 이식은 별도 계획이며 현 기체에 있다고 가정하지 않는다.

근거·항목별 코드 위치는[R2_01](R2_01_CRAZYFLIE_REAL_STATE_CAPABILITIES.md)과[SQ01](../sensor_quality_extension/SQ_01_SENSOR_LOG_INVENTORY.md). 공식 [Logs](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/api/logs/)도 대조했다. 탑재 estimator 와 build 가 출력의 유효성을 결정하므로 이름 존재와 producer 유효성을 구분한다.

## 권장 상태·송수신 구조

StageA 는 Nav24byte,Quaternion16byte,gyro12byte 의 독립 block 을 우선한다. 이 세 블록을 20Hz,health14byte 를 5Hz 로 요청하는 **평가 시작 후보**는 65packets/s,값 1110byte/s,log prefix 포함 1370byte/s 다. RF/ACK/USB/재전송/명령은 제외된 계산값이며 실수신 성능 보장이 아니다. 5/10/20/30/50Hz 와 제어명령 공존을 시험하고 실제 source age/jitter/deadline 으로 선택한다. local legacy10ms 주기에서정확 30Hz 는그대로표현되지않는다.

ROS 는 Navigation,BodyMotion,Range/Flow,EstimatorHealth/Diagnostics 를 분리한다. 각 block source log timestamp·host receive·revision·availability 를 유지하고 누락을 0 으로 채우지 않는다. StageB 가 reset epoch·ToF validity·Flow acceptance 등을 추가해도 상위 인터페이스 의미는 유지한다. 먼저 Logging Group 진단을 확장하고 별도 custom packet 은 원자성 필요가 입증될 때 선택한다.

## 프레임 결합과 오차 제한

프레임 조립 완료 이전에 검증·commit 된 최신 상태를 동일 lock/executor 에서 고정한다. worker 가 나중에 조회한다면 completion cutoff 를 보존한 revision buffer 가 필요하다. 이는 촬영시각 복원 이력이 아니다. 검출/PnP 가 끝난 뒤 최신 상태를 다시 붙이지 않는다. state 없는 영상은 ID 검출용으로 처리할 수 있으나 world 보정에는 사용하지 않는다.

장점은 clock mapping 과 GAP8 firmware 수정 없이 기본 파이프라인을 만들 수 있고 구현·디버깅이 단순해지는 것이다. 한계는 영상의촬영당시상태를모르며 position≈vD,angle≈ωD 오차가남는것이다. D 는실측 UNKNOWN 이다. 가정 D=.3s 에서드론.3m/s 면.09m,로버 1m/s 면.3m 이동한다. hover 는기체운동항을줄여도로버운동이나이전 backlog 를지우지못한다.

따라서 M1 원거리영상은 ID/bearing 우선,정밀보정은저속반복관측과 rate-limited correction,큰보정거부,결과수명제한을쓴다. 시간동기화가없다는이유로기본시스템개발을금지하지않지만정밀통과·착륙성능은시험으로별도자격화한다.

## 경기장 실제 위치

현재`$WORKSPACE/Drone/arena3.sh`는없고 project 내`Dynamic-Drone-Mission-SITL/arena3.sh`가있다. `--gui`는 run.sh→runtime_manager→Native launcher→camera_input/source.py→competition builder→run 별 arena/scene.xml→CrazySim 드론결합→viewer 다. scenarioJSON 은 arena_integrated_v3.json 이다.

기록된 run `20261115_022134_8be122`에는실제 arena/scene.xml,integrated_v3config,LIVE_OPENGL 과 firmwareconnected 가있다. 이번세션은 DISPLAY 가없어새 GUI 를보지않았으며과거 state 를현재실행증거로쓰지않는다. 경기장 원본 자료 폴더(비공개)와 실행 model 은 별개다. R1 의‘해당폴더 XML 없음’을‘MuJoCo 없음’으로일반화하면안된다. 자세한 geometry/치수/가정은[R2_04](R2_04_ARENA3_LAUNCH_AND_MUJOCO_AUDIT.md).

## 개정 미션과 안전

| 임무 | 권고 |
|---|---|
|M1|실제등록한 Local EKF pose 로탐색경로추종,expectedID 검출후저속/hover 추가관측으로목표점진보정;실제추정 pose 로완료 |
|M2|현장 geometry 로 staging 까지 Radio 추종,정지/저속관측에서 free opening 확인;groundheight/Flowtrust 불명시통과거부 |
|Gate|단독 Child,문/네모링 opening 구분,하단바·exit·rotor 전체확인,완료후 generationhandoff |
|M3|수신시점상대 pose·가변 dt 추정의 bias 를관리,로버 route 와기체속도 feasibility 확인;1m/sterminal 성공을가정하지않음 |
|Safety|영상단절과 Radio 항법단절을분리;freshcore 없이정밀진행금지;movingFlow/ToF 전이때 stage 자격재검사 |

기존 M3core 는 max_horizontal_speed .8m/s 초과설정을거부하고 slew 에도제한을적용한다. 1m/s 로버후방추격과 pad/ToF/Flow 조건을그대로해결하지못한다. 로버의상대운동에맞춘전략과 actualspeed/가속/지원면검증을먼저한다.

```mermaid
flowchart LR
 CF[STM32] --> Radio[Radio adapter] --> Cache[Latest Nav and Sensor Cache]
 AI[AI deck] --> Wifi[Frame completion]
 Cache --> Snapshot[Frozen snapshot]
 Wifi --> Snapshot --> Perception --> Goal[Mission goal correction]
 Cache --> Track[Continuous trajectory follower]
 Goal --> Track --> Router[Single writer] --> CF
 Cache --> Health[Sensor Quality] --> Safety --> Router
 Manager[Mission Manager] --> Goal
 Config[Scenario Registry] --> Manager
 Perception --> Display[Evidence display]
```

완전 Radio 단절이면지상명령으로정지/착륙을보장할수없다. frozen supervisor 의 500mswarning/2000msshutdown 과선택적 1000mswatchdog 는 setpoint/state/mode 에따라다르며실제기체로대조해야한다. motorstop 은 safe landing 이아니다. 오염된 EKF 를이용한 HOLD 도 world 정지를보장하지않는다.

## 개발 우선순위와 남은 위험

우선순위는①실제 TOC·단위·frame/epoch 확인②Radio Nav 와 immutablecompletion snapshot③sensor quality/health④공통 trajectory/router/safety⑤M1⑥Gate/M2⑦M3feasibility 와단계시험⑧전체 qualification 이다. StageBfirmware 는 rawdiagnostic/acceptance 노출부터추가한다. captureclock 동기화는선택적미래연구로남긴다.

미해결:160intrinsics·blackcode 변길이,하중별기체성능,제어와로그동시부하,영상 delay,EKFdrift·moving 표면오염,접촉/landing support,Wi-Fi 운영허용. 측정자료없는안전임계값이나성공확률은제시하지않는다. 고품질 Flow·작은공분산도정확한항법을보장하지않고 Hostmonitor 는기내필터오염을되돌리지못한다.

## 요청 기술질문의 답 위치

1~4 상태제공/Flow 신뢰/무수정/확장→R2_01,SQ01/SQ04/SQ08. 5~7 ROS·로그·명령공존→R2_02,SQ05/SQ06. 8~9 수신완료 snapshot/버퍼→R2_03. 10~12 M1/M2/Gate/M3 조건→R2_06,SQ07. 13~16 실행 script/XML/규격차이/모델재사용→R2_04. 17~18 최소변경·필수/선택→R2_05/R2_08. 모든문서는실제프로그램구현과설계제안을구분한다.

## 산출물 점검 기록

이번 작업은 Revision2 10개와 센서 확장10개 Markdown 문서를 작성했다. 내부 상대 링크와 fenced block 닫힘, 저장 TOC의 pytype 기준 Log Block 크기(24/16/12/14/10/16/24byte)를 대조했다. 최소 구성1370byte/s와 선택진단 포함1568byte/s는 로그prefix까지의 계산값이다. 원본 Revision1 및 소스 등 보호 입력512개 파일의SHA256은 변경0개다. 새로운classifier/펌웨어/유도프로그램·오프라인단위테스트를 구현하거나실행한것은아니며, byte검산과문서무결성검사만수행했다. 이번환경은DISPLAY가없어새GUI화면관찰을하지않았다. 현재실기체TOC/firmware·실시간제어성능은UNKNOWN이다.
