# 향후 구현 로드맵

PROPOSED 계획만 작성한다. 이번 연구에서는 아래 모듈을 구현하지 않았다. 단계별 합격 없이는 다음 단계의 실기체 동작으로 넘어가지 않는다. 일정·성공률·개발인일은 UNKNOWN 이며 임의추정하지 않는다.

| 단계 | 목표·선행 조건 | 수정/신규·재사용 | 기술위험 | 필요한 시험·완료 기준 | 다음 단계 조건 |
|---|---|---|---|---|---|
|0 증거확정 | 장비/firmware/version 및 운영규정 확인 | 기존 logger 와 config 검토;신규 calibration protocol | 잘못된 marker 크기·radio 모델 | code side/geometry/통신허용범위·camera 모드 기록 | 필수 UNKNOWN 의담당자와측정계획 |
|1 입력계약 | offline 자료접근·단위정의 | camera_gateway adapter,CRTP history/time authority 신규;legacy parser 보존 | clocks·wrap·reset·latency |9 회/B replay,중복·역순·재부팅,unknown timestamp 거부 | source/arrival/capture 분리와시간 bound |
|2 calibration/quality |1 계약·장착상태확정 | marker perception 수정;ArUco/PnP core 재사용 |160 코너·motionblur·blacksize | calibration holdout,거리/angle 별 pose 오차,radio 정지/동적계측 | error bound 로 staging 설계가능 |
|3 공통 motion |1,2·제동성능실측계획 | Trajectory Manager 신규,router 재사용·lease 추가 |GoTo/streaming 전환·watchdog | interruption/expiry/mode-switch·변경목표연속성 | 단일 writer·boundedstop·sourcefreshness |
|4 안전·manager |3 common interface |Safety·TopLevel 수정,childtransaction 재사용 |owner handoff·재시작 |crash/지연 ack/duplicatecomplete/configdiff·무관측 resume |불변 조건 충족 및 안전 이탈 기록 |
|5 M1 |1~4·marker config |landmark map/route follower 신규,M1 검출·회복재사용 |drift 와 잘못된 ID |순서변경·시야가림·실측 trace·nominal 구간 bound |stage qualification 반복충족 |
|6 Gate/M2 |5·opening/장애물실측 |Gate 독립 child,obstacleplugin;기하·activeview 재사용 |단안 gap 오인·통과 중 영상 누락 |ring/pillar/wall/gate 변형·sweptclearance·committedexit |충돌·허위 free-space 없음과 제한된 retry |
|7 M3 feasibility |1~4·속도/가속/패드지원·접촉자료 |CVfilter/intercept 신규,tracker candidate gating 재사용 |v_r≥v_d,시간오차,contact |정지→.2→.5→1m/s 단계;NO_GO 도정상결론 |전단계 feasible 와 terminal 불확실성충족 |
|8 전체 qualification |5~7·경기장측정·통신허용 |scenario registry·평가 display,기존진단재사용 |동시부하·장시간 battery·config 실수 |전체 sequence·trace 조합·반복 seed·부하·faultinjection |11 의사전등록 acceptance 와재현기록 |

단계 1 이 가장 먼저 구현할 기능이다. clock metadata 가 없을 때도 bounded state history 와정지관측 fallback 을명확히구분한다. 단계 3 에서측정할속도·가속·commandlatency 없이는 M2/M3threshold 를확정하지않는다. 단계 7 은코드개발을많이하기전에실현가능성부터판정한다.

## 작업 분리와 재현성

sim/real adapter 는같은메시지계약을구현하고 actualfirmware 수정은독립검토한다. 각단계는단일목적 PR·소스/config hash·replay dataset·미해결위험을포함한다. 기존 SITL 회귀시나리오는보존하되새실기체기준과합격표를분리한다. 새알고리즘을모두한번에연결하지않는다. schema 와 offlinevalidator/preview 가준비되면현장 layout 변경은 config 만수정한다.

## 중단과 축소안

capture-time bound 확보실패→정지관측기반 M1/저속 staging 으로축소.160opening 관측실패→검증거리/시야/센서설정재검토후 M2 통과금지.M3 속도/지지면불가→로버추격·착륙구현보다운영조건확인을우선한다.규정상 Wi-Fi 불가→기본통신아키텍처자체재검토.이조건을구현으로은폐하지않는다.
