# 미확인 사항과 가정 등록부

UNKNOWN 은 사실을 확인하지 못한 상태, TO_BE_MEASURED 는 측정이 필요한 변수, ASSUMPTION 은 설계를 위해 임시로 둔 조건이다. 담당자/기한은 현재 미지정이다. 필수 UNKNOWN 을 0 이나기본값으로채워실기체실행을허가하지않는다.

## 운영위원회에 확인할 사항

| ID | 질문·상태 | 영향을 받는 결정 | 해소 증거 |
|---|---|---|---|
|O1|내장 Wi-Fi+Crazyradio 허용? UNKNOWN|기본영상수신아키텍처|서면허가 |
|O2|외장동글·별도 AP 각각 허용? UNKNOWN|안테나/중계/장비구매|구성별허용답변 |
|O3|21×20cm 는종이외형/검은 code/여백중무엇인가?|PnP scale·검출거리|실물 code 변측정/제작도면 |
|O4|총 6 개는동시 6 개·ID 고유인가?|marker instance disambiguation|실제목록 |
|O5|마커 70~100cm 는중심/상단/부착기준?|rover height constraint|기준점명시 |
|O6|착륙면크기/높이/허용접촉·DISARM 판정?|landing envelope|평가기준·기하 |
|O7|실제 Gate 수·문/네모링·하단바·마커?|sequence·opening geometry|현장규정확인 |
|O8|비행고도·망접촉·경계·실패/재시도제한?|safety/retry/trajectory|운영규정 |
|O9|실제로버속도/정지/진행방향조정조건?|M3 feasibility|운영조건 |
|O10|JTAG 없이업데이트경로와허용 firmware 범위?|minimalcapturemetadata 구현|승인된 binary/bootloader 절차 |
|O11|영상/인지/연결상태평가화면필수내용?|운영 display·로깅부하|화면요구사항 |

## 실기체에서 직접 측정할 사항

| ID | 측정·상태 | 결정 영향 | 방법·완료증거 |
|---|---|---|---|
|H1|실제 Crazyradio2.0 인가 PA 인가? UNKNOWN|USB/RF 재현성|장치제품·firmware 식별 |
|H2|탑재 CF/GAP8/ESP32 commit 와 Nano 설정|프로토콜·watchdog·crop|binary hash/config source |
|H3|160K,D 와 crop/extrinsic|pose·opening 오차|calibration holdout 오차 |
|H4|capture→arrival/actuation delay 와 clockdrift|time association·agebudget|공유 trigger/clock 교환과 timestamp semantics |
|H5|비행중 Radio 로그·명령동시부하와최대 gap|주기·history·TTL|rate sweep·packet source/rx/tx 기록 |
|H6|하중·배터리별지속속도/가감속|M3 reachable·braking|허가된단계별시험 |
|H7|Flow/ToF 의표면·높이·yawdrift|nominalroute 이동가능거리|외부평가용기준으로 error bound |
|H8|160marker distance/angle/blur 별오차|detection-only/pose 분기|원영상·오검출·거리오차 |
|H9|접촉감지·padToF 전환·mast 간섭|terminal·DISARM|restrainedbench·지지증거 |
|H10|lowlevel watchdog·GoTo 중단·재연결|통신상실정책|탑재버전 source 대조·안전한 bench |
|H11|배터리·모터·prop 외곽·기어지원면|free-space erosion|기하측정·부하검증 |
|H12|실제 landingwindow 상대속도오차|terminal feasibility|GT 평가와 confidence 검증 |

## 경기 당일 확인할 사항

D1 마커 ID/순서/pose/normal/black code side →M1 map 과관측규격.
D2 ring 수·직경·깊이·고도, pillar 폭·간격·뒤면, wall 끝단·높이 →M2plugin 과 tube.
D3 Gate 치수·하단바·normal·출구제동공간 →Gatequalification.
D4 로버 route·방향·속도·가속·marker→pad transform·착륙면 →M3 조건.
D5 이륙위치·heading·EKF 원점·고도상하한 →map↔odom 등록.
D6 실제조명·반사·텍스처·사람과망위치 →인지/Flow/safety.
모두 UNKNOWN 이며확정값만 competition_day snapshot 에넣는다.

## 기존 코드의 추가 분석 항목

C1 latest-value CRTP state 와 VehicleState pose 의 source 시각 차이: history 교체범위에영향.
C2 M3 feedforward 후최종 world 속도 clip 과 phase 별실행경로: .8m/s 상한이적용되는정확한조건.
C3 frozen A4 와실기체 firmware 의 EKF/Flow/ToF 수정차이:이식범위.
C4 Safety actuation disabled 종료이벤트의확정원인:현재 race 설은 ASSUMPTION.
C5 Native protocol 와 NanoCockpit v10 parser 의실제호환필드:adapter 선택.
C6 순수 core 테스트와통합결과 coverage:검증누락우선순위.
C7 firmware loss/lock/stop 우선순위의탑재버전대조:기내 fallback.
이항목은핵심 source 감사를대체하는미룬작업이아니라실기체버전·동적실행근거가더필요한구간이다.

## 설계자가 설정 가능한 항목

S1 제한 Hybrid 의 module 경계와 ROS 메시지스키마(PROPOSED).
S2 covariance/interval 표현과 requiredquality flag(PROPOSED).
S3 retry/time/distancebudget 은실측 bound 안에서선택(PROPOSED;값미확정).
S4 simulationnoise·stressscenario 는 SYNTHETIC 으로명시하여선택.
S5 YAML 입력→resolvedJSONsnapshot+hash+disarmedcommit(PROPOSED).
S6 CVKF 부터시작하고곡선오차가한계를넘을때만 turnmodel 추가(PROPOSED).
S7 nominalroute 는측정오차 tube 와정지거리안에서만유효(ASSUMPTION;실측으로반증가능).

## 모순과 정정 목록

1. 경기장 원본 자료에는 MuJoCo 모델이 없었다(비공개 자료).
2. 이전대화의 21×20cm 규정적용완료는제작외형을 code 영역으로해석한 sim 가정이다. 실물정사각 code 변미확인상태의 PnP 정확성을보장하지않는다.
3. v2 .2m/s 와 v3 1m/s·marker .6m 와.85m 는서로다른 profile 설정이다. 후자는실측아님.
4. 이전 E2E 는 COMPLETE/disarm 을기록했으나 pass_e2e=false 다.
5. 요청 Crazyradio2.0 과 B 환경기록 Crazyradio(PA)의동일성미확인.
6. B 의 PASS 는 75 초수신검사이며자율비행·USB 연장선인과효과·고속 Radio 명령검증이아니다.
7. 공식문서의 JTAG 요구경로와주최측무지급/불필요안내는사용할 firmware 배포경로별로확인해야한다.
