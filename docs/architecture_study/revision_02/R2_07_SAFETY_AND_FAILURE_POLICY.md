# R2 안전과 실패 정책

Safety 는 Radio 항법상태·영상·geometry·sensorquality 를별도로감시한다. R2 의단순화는 capture-age 가정확하다고선언하는것이아니라정밀동기화구현을제외하는결정이다. maxcaptureage 를알아야만기본 frame 을생성할수있는계약은두지않는다. 결과수명·stateage·blockskew·회전/속도·sensortrust 조건은유지한다.

| 사건 | 판별근거 | M1 | M2/Gate | M3 |
|---|---|---|---|---|
|영상만단절|t_now−last_frame_complete|검증된 tube 내제한이동|staging 까지만;새통과금지|FAR 제한예측;terminal 자격엄격 |
|Radio position stale|block source/hostage|새경로진행중단|진입금지,validated exit 만|접근/착륙자격취소 |
|attitude/gyro stale|독립 blockage|worldcorrection 중단|groundgeometry/정렬자격취소|relativepose quality 저하 |
|link 전체단절|연결/상태/명령 health|지상에서확실한 stop 전송불가|onboard 동작만남음|onboardfallback 범위내;안전착륙보장없음 |
|ToF jump|range/vz/attitude/context|고도명령 jump 금지|groundheight 검증실패시대기|surface-transition·padreference 확인 |
|Flow 높은품질+moving 표면|rover overlap/ToF/context|해당구역항법신뢰도저하|부적절한 ground 가정차단|EKF/roverestimate 상관오류,terminal 재검증 |

PROPOSED 상태:NORMAL→DEGRADED→HOLD/REACQUIRE→RECOVERY 또는 ABORT;즉각위험은 EMERGENCY 로우선한다.HOLD 도위치유효성이없거나 moving 표면위이면안전한제자리유지를보장하지않는다.단계별 validated escape/termination 을사용하고비행중자동 estimator reset·Flowdisable·DISARM 을해결책으로두지않는다.

복구는연속된독립관측·corestatefreshness·config/epoch 일치·새목표검증후새 lease 로한다.영상한장이나 squal 반등만으로 resume 하지않는다. timeout/retry 횟수·제동여유는실측기반후보이며이번에확정하지않는다.

CODE_VERIFIED frozen supervisor.c 는 setpoint age warning500ms,shutdown2000ms,선택적 emergencywatchdog1000ms 를정의한다. warninglevelout 은 XYmode 해제및 roll/pitch0,stop 은 nullsetpoint 다. Radio 단절과 setpointAge 는동일하지않고 highlevelcommander 가 setpoint 를계속만들수있다.실제탑재 firmware 와각 commandmode 를 bench 대조해야한다.어느 watchdog 도본설계가‘자동안전착륙’이라고보장하지않는다.

phaseguard 는 free-space−stateerror−timing 운동오차−brakingmargin 이양수일때만이동을허용한다.센서신뢰도와 EKF 공분산은별개정보로검사한다. [SQ06](../sensor_quality_extension/SQ_06_ROS_SENSOR_HEALTH_ARCHITECTURE.md)의 health vector 가 MissionManager/Guidance/Router 로전달되며 Safety 가 normalgoal 보다우선한다.
