# R2 프레임 수신 완료 시 최신 Radio 상태 결합

## 범위 결정

USER_DECISION: Camera capture clock synchronization, capture-time ego 복원, fixed-lag replay 와 out-of-sequence state update 는 **기본 구현 범위에서 제외**한다. R1 의 time_authority 선행조건을 대체한다. source timestamp 는 중복/재부팅/진단에 계속 보존하지만 GAP8 와 STM32 clock 을 매핑하지 않는다. 정밀 동기화는 선택적 미래 연구이며 미구현이라는 이유만으로 기본 M1 구현을 막지 않는다.

## 원자적 completion contract

Wi-Fi byte 일부 수신이 아니라 **유효 프레임 조립 완료 이벤트**에서 `t_complete=Host monotonic`을 기록한다. parser 의 크기·형식·fragment completeness 검증을 거친다. sender checksum 이 없으면 이를 독립 CRC 무결성 보장이라고 부르지 않는다. 검출/PnP 후에 state 를 다시 읽지 않는다.

```mermaid
sequenceDiagram
 participant R as Radio callback
 participant C as State cache
 participant I as Frame assembler
 participant Q as Immutable job queue
 participant P as Perception
 R->>C: validate and commit block at host_rx
 I->>I: complete frame and validate structure
 I->>C: snapshot at t_complete
 C-->>I: latest pre-completion block versions
 I->>Q: image plus frozen snapshot
 R->>C: later state update
 Q->>P: same frozen image-state job
 P->>P: detection PnP correction with original snapshot
```

PROPOSED: cache 는 block 별 source_stamp,host_rx,commit_revision,valid,unavailable 를 가진다. completion 과 radio cache commit 은 같은 serialized executor 또는 같은 lock 으로 선형화한다. 후속 worker 에서 snapshot 을 만드는 경우에는 completion cutoff 이전 commit 만 선택할 수 있도록 짧은 revision history 가 필요하다. 이 history 는 capture-time interpolation 이 아니라 Host 이벤트 순서 보존용이다. 단순 latest pointer 를 worker 에서 읽는 방법은 미래 상태 혼입이므로 불가하다.

각 block 은 `host_rx<=t_complete`이고 completion 이전에 validation/commit 된 최신 유효 sample 을 선택한다. 최신 수신값이 invalid 인 경우 과거 valid 값을 선택하더라도 invalid-latest event 와 증가한 age 를 함께 기록하며 숨기지 않는다. 캐시 lock 안에서 deep copy 또는 immutable reference 를 얻고 image buffer 의 lifetime 도 queue 와 공유한다. state 없는 frame 은 state_valid=false 로 유지하며 ID detection-only 는 가능하나 world correction 은 하지 않는다.

## FrameStateSnapshot 계약

필수: image160×160Mono8,frame/session/sequence-width,t_complete,nav position/velocity/quaternion 과각 block revision/source/host_rx/age,body rates,EKFz,range/Flow quality,quality decision 및 configuration/calibration version. 서로다른 block 은동일시각이라고표시하지않는다. block skew=max(host_rx)−min(host_rx)를지표로둔다. stale/coremissing 은 world correction 자격을취소하고 raw 검출결과는진단으로보존한다.

호스트 frame sequence 는긴 counter 를추가할수있지만 sender8bit 의전체누락을복원한것은아니다. 중복은 session+실제 frameidentity/assembler 정보로제거하고 8bit equality 만으로새 wrap frame 을삭제하지않는다. 재연결은 session 을바꾸고 cache 자격을재검사한다.

## 지연 오차와 사용범위

실제 camera delay D 는 UNKNOWN 이다. 위치 mismatch≈|v|D,각도 mismatch≈|ω|D,원거리 bearing 의횡오차≈r|ω|D 다. Radio state age 와 block skew,검출처리·결과대기·명령송신지연은추가오차다. t_now−t_complete 는처리결과수명이며 capture-age 와다르다.

| 가정 D | v=.1m/s | v=.3m/s | 로버 v=1m/s |
|---|---:|---:|---:|
|.1s|.01m|.03m|.1m|
|.3s|.03m|.09m|.3m|
|.5s|.05m|.15m|.5m|

ASSUMPTION 기반민감도계산이며실측 delay 가아니다. yaw 예시 .2rad/s×.3s=.06rad,거리 2m 에서약.12m lateral 오차다. hover 는기체운동항을줄이지만이전이동때촬영된프레임과로버운동지연은제거하지못한다.

권고: 정밀관측전저속/hover,dwell 후반복일관성,급회전중관측제한,correction 크기·변화율 clip,접근직전재관측,landmark 단일 frame overwrite 금지. delay 상한을기본인터페이스필수 field 로요구하지않지만정밀 M2/Gate/착륙의성능 qualification 에는실제오차시험이필요하다. 측정근거가부족하면관측의사용범위를 ID/bearing·staging 까지제한한다.

## 결과 적용과 시험

Perception output 은 snapshot_id,t_complete,processing_done,valid_until,quality 와기하오차를가진다. Trajectory Manager 는현재 freshRadio 상태로움직이되오래된결과를현재시점정확한 map 측정으로덮어쓰지않는다. 목표보정은 goal revision 과 rate limit 을통해점진반영한다. 기본안에는과거 EKF replay 가없다.

오프라인검사: 상태없는 frame,completion 뒤새상태,invalid latest,stale attitude 만존재,Nav20Hz/Gyro10Hz skew,callback race,queue 적체,duplicate/reconnect,clock jump 를포함한다. snapshot 동결과미래샘플배제를정확성조건으로삼고기본시야검출시험과실기체안전성검증을구분한다.
