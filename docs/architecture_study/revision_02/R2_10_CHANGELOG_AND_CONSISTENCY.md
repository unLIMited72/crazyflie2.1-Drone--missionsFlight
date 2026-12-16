# R1 에서 R2 로 변경과 일관성

R1 원본 14 개를덮어쓰지않았다. 이번사용자결정에따른상충정책은아래 R2 가우선한다. 소스가부족하다는기존진술을 STM32 능력부재로확대해석하지않는다. R1 본문에서이미실물상태수신가능성과 project v3 모델을구분한부분은유지하고근거를보강한다.

| R1 문서 | 이전 정책·사실 | R2 정책 | 이유 | 영향 패키지 | 검증 |
|---|---|---|---|---|---|
|01 audit|ROS XY 필드부족,규정폴더 XML 없음|STM32/TOC/ROS3 계층분리,실제 runbuilder 확인|기능과전달계약구분|crtp_adapter/interfaces,autonomy|liveTOC·Nav 단위 |
|02 communication|B5Hz,촬영시각없음,향후 metadata 권고|5Hz 는실험설정;현재캐시/XYZCSV 근거추가;capturemetadata 비필수|사용자범위결정|radio/camera ingress|동시부하시험 |
|03 alternatives|제한 Hybrid 와 time-budget 선행|Hybrid 유지,latest snapshot·정지관측우선|복잡도축소|공통 Nav/perception|정밀오차시험 |
|04 localization|capturetick/clockmapping/fixedlag 권고|completion 동결 snapshot;고정밀복원기본범위제외|사용자명시결정|camera_gateway/marker/tracker|미래샘플배제 |
|05 M1|timed 관측·Landmark 보정|LocalEKFroute+ID/bearing→저속 refine|근사오차완화|m1_guidance/marker|미검출·drift·correctionclip |
|06 M2|capture-time 기하/공통 FSM|staging 저속관측·sensortrust,공통 FSM 유지|무동기화운용|m2perception/guidance|clearance·groundheight |
|07 Gate|독립 child/transaction|유지;근사관측으로 opening 자격화|owner 구조장점유지|gate/top_level/router|handoff·exit |
|08 M3|capturetimeego·fixedlagtarget|수신시점 filter 와 bias 검사;feasibility 유지|시간복잡도제외|rovertracker/m3|1m/s·movingFlow |
|09 Safety|capture-age budget/timingqualification|receive/resultage·blockage/skew·센서 trust|측정가능한지표사용|safety/autonomy|Radio 단절·surface 전이 |
|10 Config|exposure timestamp 필수 UNKNOWN 이면거부|기본 profile 에 sync 필수값제거;calibration/registration 필수유지|범위변경|scenario registry|schema·epoch |
|11 validation|clock mapping·capture 복원시험|snapshotrace·근사 delay 감도·sensor 오염시험우선|현구현목표|sim/adapter/평가기|GT 필요지표구분 |
|12 roadmap|timeauthority/history 구현 1 순위|표준 RadioNav+completioncache1 순위|빠른 StageA|ingress/interfaces|statefieldavailability |
|13 final|장기정밀동기화권고|R2_09 로개정,기본동기화제외|명시사용자결정|상위전체|미션별 qualification |
|14 open|captureclock·자료부재질문|clock 은선택연구;cacheTOC/실행 XML 추가근거|조사확장|진단·시나리오|현재 livefirmware 는 UNKNOWN |

## 공통 불변 계약

1. frame completion snapshot 은모든 M1/M2/Gate/M3 에서동일하다. PnP 뒤최신상태재선택없음.
2. source log timestamp 와 Hostreceive 는보존하지만 captureclock 매핑/과거 EKFreplay 는필수구현이아니다.
3. blocks 는서로다른시각일수있고 health/age/skew 를같이전달한다.
4. sensor quality≠EKF consistency≠navigation suitability. 이확장은 SQ 문서로동일하게적용한다.
5. StageA/B firmware 확장전후동일 ROScontract 와 availability 를사용한다.
6. 명령연속성·단일 owner·TTL·missionevidence·confighash·안전경계는유지한다.
7. M3 의물리조건/접촉미확인위험과실험 5Hz 의한계는변하지않는다.
8. 규정폴더/실제 model/실행 script 를구분하고과거 GUI 기록을이번직접관찰로표시하지않는다.

## 더 이상 기본 필수가 아닌 항목

GAP8 capture timestamp 추가,Host↔GAP8↔STM32 clock sync,source capture-time interpolation,fixed-lagmeasurementreplay,정확한 OOS state update,완전 Ego payload 는 R2 기본요구가아니다. 미래성능개선선택지로만남긴다. 단순 completion snapshot 과 source timestamp 의 wrap/중복검사까지제거한것은아니다. 사진전달지연을 0 으로가정하지않고저속운용·반복관측·제한보정으로성능위험을관리한다.
