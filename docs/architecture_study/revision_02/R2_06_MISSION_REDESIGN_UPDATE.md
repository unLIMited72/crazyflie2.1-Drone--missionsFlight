# R2 미션 설계 개정

PROPOSED: 모든미션은 frame completion 시고정된최신 Radio snapshot 을사용한다. 촬영시점복원·fixed-lag 는기본안에서요구하지않는다. 추정지연오차는저속관측·반복일관성·보정크기제한과미션별진입자격으로관리한다.

| 임무 | 기본상태기반이동 | 관측과보정 | 완료·실패조건 |
|---|---|---|---|
|M1|현장 marker prior 에서탐색 trajectory 생성,EKF local pose→map 등록|이동중 ID/bearing 우선;근거리저속/hover 후 timed 가아닌 receive-snapshot PnP|실제추정 pose+ID/order 증거;미검출시영역재탐색/대기 |
|Ring|Radio pose 로 staging 접근|저회전·저속상태에서개구부반복관측|오차포함 rotor clearance 와 exit 공간확인후통과 |
|Pillar/Wall|측정된 geometry 에서안전 staging/bypass 계획|ground height 신뢰도확인후 ground-ray geometry|불확실한지면/가려진뒤쪽 gap 이면진입거부 |
|Gate|config pose/normal/opening 으로 staging|문/네모링하단바확인·정렬·개구부검사|rear envelope 와 exit 공간실제진행;단독 Child 완료 |
|M3|현장 route 와초기 rover prior 로접근가능성검사|receive-time 상대 pose 를 variable-dt filter 에넣되지연 bias 를포함|속도/지원면/상대오차/센서신뢰도/이탈자격없으면 terminal 거부 |

## M1

INIT→STATE_ROUTE→ACQUIRE→LOW_SPEED_REFINE→APPROACH→VERIFY→NEXT.이륙 Child 는별도다. snapshot 위치로추정한단일원거리 marker world 좌표를지도에급히 overwrite 하지않고 association ID,innovation,correctionrate 를검사한다.목표도달은실제 Local EKF 추정 pose 로확인하며명령한상대거리합으로대체하지않는다. yaw/flow 신뢰도저하시정렬·재관측하고등록오차를증가시킨다.

## M2 와 Gate

STAGING→OBSERVE→ALIGN→PRECHECK→PASSAGE→CLEARANCE_CONFIRM 의공통 transaction 을유지한다. hover 는 vD,ωD 를줄이지만지연된이전이동프레임을제거하지못한다. settling dwell 과후속반복관측을사용하고불충분하면대기한다. 통과중에도 freshRadio 피드백과사전검증한 tube 를사용하되 ToF/Flow 가오염된경우라면그피드백도정확하다고가정하지않는다. [SQ07](../sensor_quality_extension/SQ_07_MISSION_SENSOR_POLICY.md)의 phasequality 조건을적용한다.

통과완료는영상소실이아니라 map/EKF 등록오차를포함한실제 signed-distance 진행과기체전체 clearance 로판정한다.Gate Child handoff 는 old owner quiesce→neutral tube→new generation commit→freshsetpoint ack 순이다. config 가없는 Gate 는 skip 할수있으나미확인 geometry 를자동 skip 해통과하지않는다.

## M3 수신시점추정의한계

속도추정은 p_rover_approx(t_rx)를수신간격Δt_rx 로차분/필터링한다.이는 capture-time 진실속도가아니다.상태시각오차와가변전송지연때문에측정 noise 와 bias 가생긴다. burst 에서Δt_rx 가작으면오차가증폭되므로최소시간 baseline·속도 bound·innovationgate 를사용한다.기체 EKF 속도가이동표면 Flow 로오염됐으면 roverworldvelocity 도동시에오염될수있다.

SEARCH→TRACK_INIT→MOTION_ESTIMATE→FEASIBILITY→FAR→MID→NEAR→LANDING_PRECHECK→TERMINAL→CONTACT_VERIFY→DISARM_CONFIRM.정밀 time sync 는필수구현아니지만 M3 의상대위치·속도오차시험은생략하지않는다.1m/s 로버의지연.3s 는.3m 위치편차예시이며실측값은아니다.현재 v2core max .8m/s 검증제한과 pad/mast 가정은재설계대상이다.속도제한만바꿔성공을주장하지않는다.

## 코드재사용

유지:ArUco/PnP core,Gate clearance 철학,M2 activeview/geometry 참조,tracker innovationgate,router 와 childtransaction.
변경:perception FrameEgoState 필수 ingress→FrameStateSnapshot,고정 camera/marker 높이·pixel 상수,worldNav 입력,지연근사 quality,ToF/Flow 신뢰도및 M3feasibility.이변경은이번에구현하지않았다.
