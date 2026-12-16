# R2 구현 로드맵

PROPOSED 계획만 작성한다. 정밀 capture clock, 과거 ego 복원, fixed-lag replay 는 이 로드맵의 필수 선행조건이 아니다. 실제 기체 연결·비행·flash·기존 source 변경은 이번에 하지 않았다.

| 단계 | 목표·선행 조건 | 수정 패키지·신규 모듈 | 재사용 | 테스트와 완료 기준 |
|---|---|---|---|---|
|0 식별|실제 장비/firmware/estimator/TOC 와 단위 확인|읽기 전용 TOC 진단 계획|cflib logger|기본 Nav/Quaternion/rates 변수와 availability 확정;B 캐시는 과거 증거로 구분 |
|1 Radio Nav|표준 위치·속도·자세 확보|crtp_adapter,crtp_interfaces,Navigation ingress|기존 LogDataGeneric·변환기|xyz/world velocity/body rate·압축 overflow·reset epoch·block stale test |
|2 Frame snapshot|완성 프레임 이벤트 정의|camera_gateway adapter,immutable job/cache|검출/PnP core|미래 state 배제·state 동결·worker 지연·invalid latest·frame 중복/reconnect |
|3 Sensor quality|StageA 기본 원천 로그|sensor_quality_monitor 신설,health interfaces|기존 raw/health 처리|품질/consistency/suitability 분리,ToF jump/Flowmoving 가상/라벨시험 |
|4 공통 유도·안전|1~3 계약과제동/상태오차자료|autonomy/trajectory manager,safety/startup|router lease/TTL/sequence|제어/로그/영상 동시부하,mode 중단·handoff·지연명령·경계 |
|5 M1|현장 route/calibration·map 등록|m1_guidance/marker ingress|marker detection·복구|Radio 기반이동과 ID/bearing→저속 refine,순서변경·drift·관측누락 |
|6 Gate/M2|개구부와고도기준확인|gate child,m2 perception/guidance|기하·active view|staging 관측·sweptclearance·ToF/Flowdegrade·통과전거부·committedexit |
|7 M3 feasibility|속도/가속/지연오차·pad 지원면측정|rover tracker/m3 guidance|candidate/innovation gate|수신시점 bias·burst 차분·movingFlow·정지/.2/.5/1m/s 단계;NO_GO 도정상판정 |
|8 전체 qualification|각단계합격·규정확인|scenario registry·평가 display|기존 log/진단|반복시험·config 원자적적용·재시작·전체 FSM·비정상 DISARM 없음 |

StageB firmware 확장은 0~3 의원천정보부족이확인된후별도진행한다. 우선순위는 ToF 상태·Flow 실제 acceptance/measurementsequence·reset epoch 같은진단노출이다. 그다음검증된 onboardnoise/reject/surface 전이를실험한다. 상위 Navigation/Health 인터페이스는 StageA 와같게유지한다.

합격수치와기간을임의로정하지않는다. sensor/modelerror 와제동공간으로 acceptance 를사전정의하고독립검증한다. 실패시 rate 를낮추거나관측전정지등운용을축소하되미검증데이터를 fresh 로속이지않는다. M3 속도나지원면이불가하면 terminal 개발전운영조건과전략을재검토한다.

오프라인도구는 raw 로그 parser·blockbyte 검증·snapshotordering·qualitypurefunction 부터개발할수있다. 이번에는센서라벨부족으로판정성능시험을실시하지않았다. 새프로그램은별도독립실험디렉터리에서시작하고기존 Mission/Safety 제한을무단변경하지않는다.
