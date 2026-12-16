# 미션별 센서 신뢰도 정책

모든정책은 PROPOSED 다. 기본 image-state 연결은프레임조립완료의 latestRadio snapshot 이며 capturetime 동기화를필수로추가하지않는다. 아래필수값이 stale/미제공이면같은질의에 0 이나이전값을넣어자격을만들지않는다.

| 단계 | 필요한 최소 state·센서 | 신뢰도 저하 시 행동 |
|---|---|---|
|M1 nominal/search|XYZ/world velocity/Quaternion,registration,Flow suitability|제동·drift 예산안에서감속/안전 staging;미수신시무제한진행금지 |
|M1 refine/approach|위항목+p/q/r,frame 품질,marker pose|빠른 yaw/불안정 Flow 면 ID/bearing 만,저속재관측 |
|Ring staging|자세·velocity·EKFz·opening,range/Flow health|ToFjump 를고도변화로단정하지않고관측자격해제 |
|Ring passage|swept tube,상태오차·p/q/r·검증된 heightreference|잘못된 z 나 XY 로강제진행하지않음;사전 safeexit/stop 선택 |
|Pillar/Wall|groundplane·cameraheight·attitude·XYstate|groundheight 불명시 raygeometry 거부,경계여유재검사 |
|Gate staging|normal/opening·pose·velocity·회전율·height|정지/저속반복관측,하단바/출구재확인 |
|Gate crossing|full envelope 와 sourcefreshness·quality|영상소실만으로완료금지;통과 tube 불가하면진입거부 |
|M3 일반지면 접근|Nav 와 staticground health|roverworld 추정의 ego 오차를증가시키고추격제한 |
|M3 로버접근|상대 pose·dronevelocity·rovermodel·p/q/r|새속도추정 burst 과신금지,feasibility 재계산 |
|M3 상공진입|ToFsurface·Flow suitability·실제 overlap|moving 표면의심시 terminal 자격취소,검증된 escape 유지 |
|M3 근거리추종|relativepose/velocity·ego health·pad geometry|EKF 와 visionworld 추정상관오류를감안해불확실성확대 |
|M3 terminal|pad-relativeclearance·자세/각속도·support·ToF/Flow trust·이탈|하강중단/escape 도기하검증필요;접촉불명 DISARM 금지 |

## 상황별 해석

M1 에서 ToF jump 는 position 목표를즉시내리는이벤트가아니다. yaw 가빠르면 p/q/r 을 quality 저하근거로쓰고다음반복관측으로목표를보정한다. 마커재검출만으로이미 drift 한 map 등록을완전복구했다고판정하지않는다.

Ring/Gate 에서는 sensor cone 이실제하단부재를교차하는지를경로·tilt·설치위치로검토한다. 항상링이 ToF 를차단한다는모델을쓰지않는다. Pillar/Wall 은 ToF 가다른표면을봤는데 groundheight 로쓰는상황과 Flow texture 가부족한상황을별도원인으로기록한다. 신뢰할대체 height 가없다면 ToF 무시후계속이동하지않는다.

M3 의 Flow/ToF/EKF/visualworldstate 는상호연결돼있다.높은 squal 과작은공분산이어도 moving 표면측정으로항법이틀릴수있다. 로버가정면영상에보임과하향센서 footprint 가로버위임을구분한다. pad-relative 참조로바꾸는경우 trajectoryreference 를원자적으로변경하고 height/rate continuity 를검사한다.

## M3 대안 비교

| 전략 | 이점 | 제한·위험 | 권고 |
|---|---|---|---|
|기본 EKF+groundmonitor|firmware 무수정|이미융합된 bias 를되돌리지못함|StageA 관측·진단에적합 |
|moving 의심시 guidance 제한|의도적고위험진입감소|잘못된상태에서 HOLD 도불안정가능|기본안,escape 확보필수 |
|미리정한구간 Flowweight 조정|전이원인과 noise 를연결|구간측정오류·관측손실·제어불연속|기내검증과대체관측후검토 |
|onboard 선택 reject|오염전차단가능|오거부면 XY 관측급감|StageB 실험,acceptance 진단우선 |
|visualrelative 보조추정|표적상대운동직접활용|영상 delay·burst·ego 상관문제|단계별 quality guard 와함께 |
|ToFsurface 기반 height 관리|world/pad 참조분리|분류오류·knownheight 의존|StageB 후보;rawdiagnostic 먼저 |

단순센서 disable 자동토글은추천하지않는다. 변경후관측가능성,회복 hysteresis,안전속도와비상조건을검증하기전융합정책을바꾸지않는다. 1m/sterminal 의실현가능성은아직 UNKNOWN 이다.
