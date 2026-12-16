# 센서 신뢰도 검증 계획

PROPOSED 계획이며이번에시뮬레이터나하드웨어를실행하지않았다. 현재실행 model 경로는[R2_04](../revision_02/R2_04_ARENA3_LAUNCH_AND_MUJOCO_AUDIT.md)다.

## 현재 모델이 재현하는 것과 못하는 것

CODE_VERIFIED: CrazySim `read_tof_down`은 body−Z 방향 ray 와기하교차를사용한다. ground→pad→ground 의거리 step 은 geometry 로생길수있다. 실제 VL53L1 cone·입사각·반사도·RangeStatus·multi-return 은이 ray 만으로재현되지않는다.

`compute_flow`는 bodyvelocity 와 gyro,ToF 높이로 synthetic flow 를만들고 Gaussian noise 를더한다. 로버표면속도나이미지 texture 를직접사용하지않는다. 따라서 moving-surfacebias·높은 squal 이지만잘못된 navigation 은기본 model 에서물리적으로검증되지않는다. Flow Deck firmware 의실제 motion/squal/shutter 경로와 SITLsynthetic 경로도다르다.

## 시험 종류

| 종류 | 설계 | 해석 |
|---|---|---|
|정적기하|드론이실제 ray 로 floor/pad/부재를교차|ToF 표면전환 geometry 시험 |
|물리센서개선|반사·cone·texture·이동 surface 상대속도모델|향후개편후현실근사검증 |
|synthetic fault|rangejump,flowbias,qualityfixedhigh,sourceage/drop 주입|알고리즘반응시험;실제센서재현으로표시금지 |
|recorded replay|B 의 radio/영상 arrival 시간|수신패턴과 snapshot 시험;ToF/Flow 실물진실값없음 |
|bench 후속|바닥 texture/반사/높이변경·움직이는표면|승인된비행없는센서관찰부터;모터시험아님 |
|비행 후속|허가된통제공간단계시험|이번범위밖 |

정적/이동표면,밝고어두운바닥,무늬없음/반사면,tilt/yawrate,gyro noise,delay/drop,EKFbias 를조합한다. ToFjump 가실제 height 변화일때와 surface 전환일때를둘다만들어단순 jumpclassifier 가항상 pad 라고하지않는지확인한다. Ring 하단을 sensorcone 이실제로교차하는경로와교차하지않는경로를비교한다.

## 측정 지표와 Ground Truth

| 지표 | 필요한 증거 |
|---|---|
|ToFjump 검출률/오경보율|labelledjump 및정상고도/tilt 구간 |
|moving-surface 검출률|실제 sensorfootprint·표면속도 GT |
|false trust/false reject|ground/surfaceidentity 와허용정책라벨 |
|EKFXY/velocity/height 오차|독립 GT;운용항법에 mocap 을가정하는것아님 |
|degraded 정지거리|실제 trajectory 와 command/state 시각 |
|M2/Gate clearance|연속 swept collision GT |
|M3 상대오차/landingqualification|pad/기체기하·relative motion·support 증거 |
|Radio rates/drop/latency|source seq/host time·실행시각가능범위 |
|CPU/queue 부하|프로세스 metric 과 frame/stateage |

packet 시간만으로센서 trueerror 를측정하지않는다. source_seq 없는로그는같은 measurement 반복여부가불명확하다. drop count 도 modulo counter 의 wrap/reset 모호성을표시한다.

## 완료 기준

독립 blockstale/UNKNOWN 처리,완성 frame 의미래 state 혼입방지,quality/suitability 분리,surfacejump 에 height 명령급변금지,오염된 EKF 를정상이라고자동복귀하지않음을먼저검사한다. geometry·가감속측정으로숫자합격선을정하고결과후변경하지않는다. 반복조건/seed 별성공률·실패원인을보고하고단일통과를실기체안전성으로표시하지않는다.

기존자료에 Flowraw/squal 과실제 moving 표면라벨이없어독립 hostclassifier 의검출성능을평가할근거가부족하다. 이번에는임의 threshold 로‘검증된진단코드’를추가하지않고계약과시험계획을작성했다. optionalpurefunction 구현은후속라벨자료가준비된후진행할수있다.
