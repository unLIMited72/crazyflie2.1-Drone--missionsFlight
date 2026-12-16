# 센서 신뢰도 확장 최종 권고

## 결론과 기본 정책

**표준 EKF 위치·속도·Quaternion 과 body p/q/r 을 항법·인지의 최소 핵심으로 받고, ToF 와 Flow 는 단순 숫자가 아닌 원천·신선도·표면 적합성을 함께 관리한다.** EKF 추정과 센서 측정, Flow 측정 품질과 항법 유효성, ground height 와 pad clearance 를 분리한다. 센서가 불신 상태이면 이전 값을 계속 정상으로 제공하지 않고 미션 행동을 바꾼다.

R2 의 기본 정책은 유지한다. 완전한 160×160 프레임이 조립될 때 그 순간 이전에 commit 된 최신 Radio 블록들을 고정한다. 인지 처리 후 state 를 다시 읽지 않는다. 촬영 시각 동기화나 capture-time 재구성은 이번 필수 개발이 아니다. 이 단순화가 지연 오차를 없애지는 않는다.

이번 조사에서 기존 소스·firmware·설정은 수정하지 않았고 실기체 연결·ARM·모터·flash·비행은 수행하지 않았다. 아래는 CODE_VERIFIED/RECORDED_TOC 와 PROPOSED 설계의 결합이며 비행 안전 인증이 아니다.

## 1 최종 Radio State 와 실제 제공 가능성

Navigation: local EKF XYZ[m], world VX/VY/VZ[m/s], body→local-world Quaternion. BodyMotion: filtered gyro 에서 p/q/r[rad/s]. Height/Sensor: EKF Z 와 driver ToF 거리[m], Flow quality/consistency/suitability. Health: 배터리,Supervisor,가용한 covariance 및 source freshness/epoch.

CODE_VERIFIED: 로컬 stabilizer.c 의 stateEstimate,kalman_core.c 의 ExternalizeState 가 위치·world 속도·Quaternion 을 제공한다. `kalman.statePX/PY/PZ`는 body 속도다. B 시험의 CSV 에는 표준 XYZ/velocity 가 실제 기록됐고 저장 Log TOC 에는 Quaternion·gyro·motion·kalman_pred·covariance 가 있다. 현재 탑재 binary 와 live TOC 는 UNKNOWN 이다. 전체 변수·타입·코드 링크는[SQ01](SQ_01_SENSOR_LOG_INVENTORY.md).

gyro.x/y/z 는 filtered deg/s 이며 ROS 에서π/180 으로 변환한다. Euler pitch 는 legacy 부호가 있고 compressed ratePitch 도 gyro.y 와 부호가 다르므로 Quaternion 과 비압축 gyro 를 우선한다. acc 는 body specific force G, stateEstimate.acc 는 회전·Z 중력제거 후 G 로서 별도 독립 센서가 아니다. Raw ADC 와 혼동하지 않는다.

## 2 영상 인지에서 쓰는 방법

PnP 자체는 K,D,검은 코드 변 길이,코너가 필요하다. body 상대 pose 에는 extrinsic,world target 에는 Nav XYZ/Quaternion 과 map↔EKF 등록이 필요하다. p/q/r 은 빠른 회전 중 관측 제한·특징 변화 원인 판별·lever-arm 운동 점검에 사용한다. 촬영 시점이 없으므로 완전 회전 보상을 보장하지 않는다.

`T_map_target=T_map_ekf T_ekf_body T_body_camera T_camera_target`. Camera velocity 는`v_c=v_b+R(ω×r_bc)`다. ground-ray 거리 계산에는 실제 camera ground height 와 roll/pitch·plane 이 필요하다. ToF 가 pad 를 보고 있거나 EKFz 가 오염됐으면 높이를 확정하지 않고 해당 기하를 거부한다. 자세·높이가 필요 없는 ID 검출과 world 정밀보정을 분리한다. [SQ02](SQ_02_VISUAL_PERCEPTION_STATE_REQUIREMENTS.md).

## 3 ToF 신뢰도와 높이 기준

`range.zrange`는 VL53L1 라이브러리 측정 후 driver buffer mm 다. sensor register raw·RangeStatus·EKF 입력 채택 여부·EKF z 는 각각 다르다. 낮은 단계 raw/status/sigma 와새 measurement seq 는펌웨어 확장 후보다.

PROPOSED: UNKNOWN/GROUND_LIKELY/SURFACE_TRANSITION/OBSTACLE_SURFACE_LIKELY/ROVER_PAD_LIKELY/INVALID 를 range 변화·EKFz/vz·자세·가속도·지도·실제 rover footprint 와 함께 판단한다. jump 하나로 pad 를 확정하지 않는다. .90→.35m 변화는 표면전환·tilt·고도변화·오반사가 모두 가능하다.

광축 거리ρ의 수직성분은 −ρ(Rd_b)_z 이고 센서 lever arm 도 포함한다. surface identity 가 없으면 ground height 로 바꾸지 않는다. 정상 구간은 qualified EKF z, 확인된 pad 구간은 별도 pad-relative reference 를 사용한다. 전환 중에는 height setpoint jump 와 blind descent 를 금지하되 EKFz 도 같은 ToF 로오염됐을수있음을 반영한다. [SQ03](SQ_03_TOF_SURFACE_RELIABILITY.md).

## 4 Optical Flow 의 세 가지 신뢰도

- Measurement quality: squal,shutter,명암/포화,driver outlier.
- EKF consistency: 같은 sample 의예측과측정 차이 및 covariance.
- Navigation suitability: 관측 표면이 정지 지면인가, 높이·회전모델이 적절한가.

높은 squal 은 움직이는 로버 표면에서도 가능하다. 작은 residual 도 EKF 가이미 biased 속도에적응한결과일수있다. `motion.std`는 fixed2 또는 shutter fit 으로설정한 noise 이며관측오차 SD 가아니다. outlierCount 는 uint8 누적 counter 로 wrap 한다. 불규칙샘플에서 256 이상증가/reset 은모호하므로정확한최근률로단정하지않는다.

로컬 Flow driver 는−deltaY/−deltaX 장착축변환과 enqueue 조건을쓰고 mm_flow 는.1scale 과 gyro/height 모델을쓴다. raw motion.delta 와 kalman_pred.meas 를같은숫자로취급하지않는다. Low squal 을 EKF 가항상거부하는코드는현재경로에서확인되지않았다. [SQ04](SQ_04_OPTICAL_FLOW_QUALITY.md).

## 5 EKF 오염과 대응

Host 에서 Flow 를불신한다고이미융합된 EKF 가복구되지는않는다. Guidance 를제한하고 statequality 와이탈경로를다시평가한다. 잘못된 XY 로 HOLD 해도 world 정지가보장되지않는다. 무조건 Flowdisable·flightreset 을기본복구로두지않는다.

StageA 는기본 firmware 의 logger 로 groundmonitor·진입자격·명령제한을만든다. StageB 는먼저 Flowmeasurement seq/dt/enqueue/acceptance 와 ToFRangeStatus/sigma/acceptance,reset epoch 를노출한다. 그다음실물조건에서 noise/reject/surface 전이를검증한다. motion.disable/adaptive/flowStdFixed 가 TOC 에있어도비행중안전한자동토글을뜻하지않는다.

## 6 미션별 최소 정책

| 구간 | 최소 정보와 행동 |
|---|---|
|M1 탐색|XYZ/velocity/Quaternion·등록·Flow 신뢰. 안전 tube 내이동,drift 면감속·재관측 |
|M1 정밀접근|p/q/r·snapshotfreshness·반복 marker pose. 급회전/큰보정제한 |
|Ring|opening·자세/속도·heightreference·Flow/ToFhealth. jump 를실제하강으로단정금지 |
|Pillar/Wall|camera groundheight·groundplane·attitude. 높이미확정시 raygeometry 거부 |
|Gate|rotor 전체·normal·하단바·exit 공간·quality. 부적격진입거부,통과후실제 clearance 확인 |
|M3 approach/follow|relativepose/velocity·Navquality·roverroute·ToF/Flowfootprint. EKF 와 visualworldstate 상관오류인정 |
|M3 terminal|padrelativeclearance·지원면·상대운동·attitude/rates·센서 trust·escape. 접촉미확인 DISARM 금지 |

1m/s 로버의 지연·상대속도·Flowbias·mast 간섭은 별도 feasibility 문제다. 저속영상보정은로버운동을없애지못한다. 기존 v2 .2m/s 및 max .8m/s 설정을실물 1m/s 성공근거로사용하지않는다. [SQ07](SQ_07_MISSION_SENSOR_POLICY.md).

## 7 ROS 와 CRTP 최종 구조

```mermaid
flowchart LR
 STM32 --> Adapter[Typed Radio Telemetry Adapter]
 Adapter --> Nav[Navigation BodyMotion Range Flow Diagnostics]
 Nav --> Quality[Sensor Quality Monitor]
 Quality --> Health[EstimatorHealth reasons and availability]
 Nav --> Snapshot[Frame-completion frozen snapshot]
 Health --> Snapshot
 Image[Completed image] --> Snapshot --> Perception
 Health --> Guidance
 Health --> Safety
 Health --> Manager[Mission Manager]
 Guidance --> Trajectory --> Router --> STM32
 Safety --> Router
```

Navigation/BodyMotion/Range/Flow/Diagnostics 를분리하고 EstimatorHealth 가 derived 판정과원천 sampleID 를제공한다. block 마다 source timestamp,host receive,age,skew,epoch,availability 를둔다. UNKNOWN/UNAVAILABLE/INVALID 를구분한다. StageB 는같은메시지의가용정보만확장해상위 FSM 을대규모변경하지않는다. [SQ06](SQ_06_ROS_SENSOR_HEALTH_ARCHITECTURE.md).

최소평가안:Nav6float24byte,Quaternion4float16byte,gyro3float12byte 각 20Hz 후보,health14byte5Hz 후보. 값 1110byte/s 와 log prefix260byte/s=1370byte/s,65packets/s 다. 선택 diagnostics F10byte5Hz+I16byte5Hz+C24byte1Hz 를추가하면 1568byte/s 와 76packets/s 다. RF/ACK/재전송/USB/명령은제외된값이다. source 생산주기와실수신을분리하고 commanddeadline·jitter·maxgap 으로실제주기를선택한다. 모든센서최고주기수신을권고하지않는다. [SQ05](SQ_05_CRTP_TELEMETRY_DESIGN.md).

## 8 재사용과 개발 우선순위

재사용:단위변환,raw/estimated 분리철학,router 단일 owner/TTL,childtransaction,Gateclearance,ArUco/PnP core,M2 activeview,tracker innovationgate. 수정:Nav XY 와 group freshness,completion snapshot,실물 camera/marker calibration,groundheight validity,미션별 sensortrust.

Frozen ToF 모델의 raw/innovation 분리·temporalconfirmation·선택 measurementgate 는재사용가치가있다. 하지만 SITL 조건부·알려진 pad 높이·단순분류이며독립 slowrelease ramp 는확인되지않았다. 이모델이 movingFlow 편향까지해결한다는근거는없다. 실기체이식전 RangeStatus·표면/반사·height/reference 전환을검증한다. [SQ08](SQ_08_FIRMWARE_EXTENSION_OPTIONS.md).

필수구현순서:①TOC/type/단위/frame/epoch 확정②RadioNav 와 fixedsnapshot③groundquality monitor④trajectory/safety guard⑤M1⑥Gate/M2⑦M3feasibility·surface/contact 시험⑧후속 firmwarediagnostic 확장. 선택고급기능은압축 telemetry,turnmodel/IMM,정밀 capturetime,기내고급표면분류다. 이번에는프로그램을추가하지않고설계와시험계획만작성했다.

## 9 검증과 남은 위험

현재 CrazySim ToF 는 single ray 라기하학 surface step 을만들수있지만실제 cone/반사/validity 는아니다. syntheticFlow 는드론속도·gyro·ToF 높이로만들고로버표면속도를빼지않는다. 따라서 moving surface 와 high-squal bias 시험은모델개선또는명시적 synthetic fault 가필요하다. B 자료에라벨된 Flow/ToF 전환샘플이없어이번에 classifier 검출률을만들지않았다. [SQ09](SQ_09_SIMULATION_AND_VALIDATION.md).

실기체에서추가측정:firmware/TOC 버전,gyro 부호·필터지연,160K/D·extrinsic,ToF RangeStatus/반사·표면전환,Flowtexture/포화/moving 표면,error groundtruth,command/log 공존,braking,landing 지원면·접촉. 외부 GT 는평가용으로만사용할수있고대회항법에 mocap/GPS 를기본가정하지않는다.

## 10 최종 질문 20 개에 대한 답

| 질문 | 답 |
|---|---|
|1 p/q/r CRTP 가능?|표준 gyro.x/y/z 로가능;현재 liveTOC 는추가확인 |
|2 적절한자세·rate?|비압축 Quaternion 과 gyro 우선;legacyEuler/압축 pitch 주의 |
|3 영상에서역할?|world 변환·회전 quality·leverarm 진단;완전보상아님 |
|4 EKFz 와 ToF 차이?|local 추정높이 대 광축반사면거리 |
|5 zrange 원시성?|driver/library 후 buffer,registerraw 아님 |
|6 raw/valid 확장?|필요한 RangeStatus/sigma/seq 가없으면 driver/log 확장 |
|7 Flowquality 변수?|squal/shutter/std/outlier/광도·delta;각의미구분 |
|8 squal 충분?|아니오,moving 표면은높은품질일수있음 |
|9 pred/meas 차이?|같은 scale/epoch 쌍이면진단가능;독립 truth 아님 |
|10 moving 로버 Flow 융합?|정지지면가정으로 ego 속도/XYbias 가능 |
|11 이미오염된 EKF?|Hostignore 로복구불가,행동제한·재검증·안전재등록 |
|12 로버 ToFjump?|range 차분+vz/tilt/geometry/overlap 의일관성검사 |
|13 고도기준?|qualifiedworldz 와 padrelative 를분리,둘다불신이면진입금지 |
|14 급변방지?|참조전환 transaction·slew·hysteresis·새측정 dwell |
|15 부하?|최소후보 1370byte/s(logprefix 포함),RF 명령부하별도 |
|16 필수/진단?|Nav/Quaternion/rates 핵심;range/qualityphase 필수;상세 raw/cov 진단 |
|17 무수정범위?|기본 state 수신·groundmonitor·보수적 guidance,필터치료아님 |
|18 가장효과적확장?|실제 measurement validity/acceptance/seq 와 resetepoch 관측성 |
|19 tofSurface 이식가치?|구조는후보,조건부 SITL 숫자/분류는재검증 |
|20 미션최소센서?|위 phase 표에따른 state+height/Flowtrust;terminal 은별도자격 |

## 산출물 점검 기록

이번 작업은 Revision2 10개와 센서 확장10개 Markdown 문서를 작성했다. 내부 상대 링크와 fenced block 닫힘, 저장 TOC의 pytype 기준 Log Block 크기(24/16/12/14/10/16/24byte)를 대조했다. 최소 구성1370byte/s와 선택진단 포함1568byte/s는 로그prefix까지의 계산값이다. 원본 Revision1 및 소스 등 보호 입력512개 파일의SHA256은 변경0개다. 새로운classifier/펌웨어/유도프로그램·오프라인단위테스트를 구현하거나실행한것은아니며, byte검산과문서무결성검사만수행했다. 이번환경은DISPLAY가없어새GUI화면관찰을하지않았다. 현재실기체TOC/firmware·실시간제어성능은UNKNOWN이다.
