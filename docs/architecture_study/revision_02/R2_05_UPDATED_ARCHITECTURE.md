# R2 개정 시스템 구조

PROPOSED: Radio 를기본항법상태로,Wi-Fi 영상을비동기보정으로사용한다. USER_DECISION 에따라 capture-time synchronization 은필수선행조건이아니다. 최신상태의뜻은프레임조립완료이전 commit 된 block 별 snapshot 이며검출완료후재선택하지않는다.

```mermaid
flowchart TD
 CF[STM32 EKF] --> Radio[Radio Telemetry Adapter]
 Radio --> Nav[Latest Navigation Cache]
 Radio --> Sensors[Body Range Flow Diagnostics]
 AI[AI deck Wi-Fi mono160] --> Frame[Frame completion parser]
 Nav --> Snap[Immutable FrameStateSnapshot]
 Sensors --> Snap
 Frame --> Snap
 Snap --> Vision[Marker Obstacle Gate Rover perception]
 Vision --> Goals[Mission goal correction]
 Nav --> Track[Independent continuous trajectory follower]
 Goals --> Track
 Track --> Router[Exclusive Command Router]
 Router --> Link[Crazyradio command] --> CF
 Sensors --> Quality[Sensor Quality Monitor]
 Nav --> Quality
 Quality --> Safety[Independent Safety Supervisor]
 Vision --> Quality
 Safety --> Router
 Safety --> Mission[Mission Manager]
 Config[Scenario Registry] --> Mission
 Mission --> Goals
 Config --> Track
 Frame --> Display[Evaluation Display and Recorder]
 Quality --> Display
```

제안노드: radio_telemetry_adapter,latest_state_cache,image_receiver/frame_snapshot,기존 perceptioncore 를감싼 ingress,sensor_quality_monitor,trajectory_manager,기존 router 와 manager 수정본이다. SIM 과 REAL 은같은메시지계약의 adapter 를선택한다. 기존 native full-ego parser 는 SIM 레거시프로파일에보존할수있지만 R2 기본 perception 은 completion snapshot 을소비한다.

Nav 는 local EKF position/velocity/Quaternion,body motion 은 p/q/r,range 는측정거리,quality 는추론과근거를관리한다. Quality Monitor 는높은 squal 과정상항법을동일시하지않는다. 위그림의 sensor 계층은[SQ06](../sensor_quality_extension/SQ_06_ROS_SENSOR_HEALTH_ARCHITECTURE.md)로확장된다.

ArenaMap 등록은초기 pose/heading 에기반한다.경기장절대 pose 를 STM32 가알고있다고가정하지않는다. reset/session 변화는 Nav epoch 를바꿔기존 goal/owner 조건을취소한다. CommandRouter 의 run/generation/TTL 및단일 writer 는재사용한다. Safety 는 state/link/geometry/센서신뢰도를감시하고영상만없을때와항법상태가없을때다르게행동한다.

## 필수와선택

필수:표준 TOC 검증·단위/좌표변환·block freshness/skew·frame completion 고정 snapshot·boundedgoalcorrection·센서 quality·경계/제동거리·stageguard·configversion·evidence logging.
선택:compressedstate,추가 onboarddiagnostic,고차로버 filter,정밀 captureclock/fixed-lagreplay. 마지막항목은이번범위밖이며상위모듈이이것없이동작할수있게한다.

camera 미수신중에도 follower 는유효 Radio 상태와검증된 corridor 로이동한다.영상도착은목표수정이벤트이며명령 publish 를멈추거나주기를바꾸지않는다.게이트·로버 terminal 은각기별도의관측자격이필요하고 R2 단순화로성공이보장되지는않는다.
