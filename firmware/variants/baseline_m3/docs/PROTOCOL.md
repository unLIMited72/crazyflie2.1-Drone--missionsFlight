# M3 AppChannel wire v1

CRTP port13, channel2. payload 최대30byte. 다른 AppChannel 데이터는 기존 경로로 넘기고 첫 byte `0xD3`는 M3가 예약한다. 다른 사용자 앱에서 같은 prefix를 쓰면 충돌한다. 모든 정수와 float는 little-endian. API 외부 단위는 SI다.

## 공통 header 14byte

|offset|형식|의미|
|---|---|---|
|0|u8|magic 0xD3|
|1|u8|version 1|
|2|u8|kind: SYNC1 START2 PAD3 MOTION4 END5 QUERY6 STATUS128|
|3|u8|flags, STATUS에서는 reason|
|4|u32|nonzero session ID|
|8|u16|sequence; host 0..65534, 주기 STATUS 65535|
|10|u32|firmware boot-time ms 도메인의 capture time; STATUS는 생성 시각|

SYNC/END/QUERY=14byte, START/PAD/MOTION/STATUS=30byte. 규정 길이와 version이 다르면 거부한다. wrap은 signed-difference로 비교하며 장시간(시각 2^31ms, sequence 반주기)을 건너뛴 재사용은 지원하지 않는다.

## START payload16, `<fHHHHhH>`

header flags 1=정지 로버, 0=이동 로버. session 전에는 SYNC challenge가 필요하고 1초 내 START한다.

|offset|형식|내용 / 범위|
|---|---|---|
|14|f32|세계 패드 높이 m, .05..1|
|18|u16|패드 width mm, 150..1000; 패드 local Y|
|20|u16|패드 length mm, 150..1000; 패드 local X|
|22|u16|높이 σ mm, 5..50|
|24|u16|target ID, 1..65535|
|26|i16|기체 body 원점 대비 센서 Z mm, -50..50|
|28|u16|추가 경계 여유 mm, 20..80|

START 정확한 재전송만 idempotent이며 lease를 갱신하지 않는다. 활성 세션을 다른 세션이 탈취할 수 없다. 종료/만료 세션은 재사용하지 말고 새 client/session을 만든다.

## PAD payload16, `<hhhHhHHH>`

flags1=valid, 0=invalid. invalid라도 형식/범위/시각은 충족해야 한다.

|offset|형식|내용|
|---|---|---|
|14,16,18|i16×3|패드중심-기체원점, EKF 세계축 XYZ mm; XY±5000 Z±3000|
|20|u16|등방 위치 σ mm, 1..100; 실제 기하 사용은 ≤30|
|22|i16|패드 세계 yaw mrad, ±3142|
|24|u16|패드 normal의 수직 대비 tilt mrad, 0..1571; 실제 사용 ≤87.3|
|26|u16|target ID|
|28|u16|timestamp uncertainty ms, 0..25|

## MOTION payload16, `<hhhhHHHH>`

flags1=valid, 0=invalid. 속도는 로버/패드 중심의 **동일 EKF 세계축** 속도다. 로버 body twist나 기체 상대 속도를 이 필드에 넣지 않는다.

|offset|형식|내용|
|---|---|---|
|14,16,18|i16×3|세계 vx vy vz mm/s; XY±2000, Z±30|
|20|i16|yaw rate mrad/s, ±10|
|22|u16|속도 σ mm/s, 5..500|
|24|u16|target ID|
|26|u16|timestamp uncertainty ms, 0..25|
|28|u16|reserved 0|

정지 모드에서도 신규 MOTION이 필요하다. 각 속도 성분 절대값≤10mm/s 조건이며, 누락을 정지로 가정하지 않는다. 실험 초기에는 측정/확인된 0을 보낸다.

## 시간/순서/lease

동일 PC의 `time.monotonic()` capture timestamp를 Python client가 SYNC 왕복시각의 midpoint로 firmware ms에 변환한다. RTT/2+2ms 및 동기 이후 drift 여유가 25ms 이하여야 하며 clock mapping은 2초 뒤 만료한다. 주기 재동기 .8초. ROS clock은 별도 adapter에서 측정 age로 monotonic에 대응하고 jump/pause를 검출한다. 송신 시각으로 재촬영한 것처럼 찍지 않는다.

관측 age + uncertainty ≤150ms, 두 stream capture skew≤50ms. Python은 송신 전 capture age≤100ms를 요구해 무선 여유를 둔다. 새 sequence와 capture timestamp 모두 전진해야 한다. PAD/MOTION을 모두 검증하고 새로운 쌍으로 commit할 때만 500ms lease를 갱신한다. invalid/new malformed value는 이전 관측 유효성을 해제한다. 부분 수신은 이전 committed 쌍을 freshness 한도 안에서 유지하며 lease를 갱신하지 않는다. 큐에서100ms 초과된 프레임도 폐기한다.

권장 관측 쌍 전송20Hz = 업링크40개×30byte/s. STATUS10Hz = 다운링크10개×30byte/s. 이것은 payload 양일 뿐 CRTP 오버헤드/ACK/재시도/기존 로그 부하를 포함하지 않으며 대역폭 보장 수치가 아니다.

## STATUS payload16, `<BBHHHHHHH>`

|offset|형식|내용|
|---|---|---|
|14|u8|surface: BASE0 WAIT1 PAD2 TRANSITION3 EXIT4 LOCKED5|
|15|u8|아래 flags|
|16,18|u16×2|마지막 committed PAD/MOTION seq; 없음65535|
|20,22|u16×2|마지막 실제 사용 ToF/Flow age ms; 없음65535, 포화65534|
|24,26|u16×2|ToF/Flow 실제 업데이트 누적 횟수 modulo65536|
|28|u16|거부 횟수 modulo65536|

flags: bit0 active; bit1 pad exposure risk; bit2 coherent inputs fresh; bit3 ToF 사용≤100ms; bit4 Flow 사용≤100ms; bit5 vision velocity 사용≤150ms; bit6 estimator-reset locked. 사용 flag는 최근 사용 기록이며 그 순간 신규 측정이 반드시 수용될 것이라는 보장은 없다.

reason: OK0 BAD_PACKET1 BAD_SESSION2 OLD3 BAD_VALUE4 BUSY5 EXPIRED6 OVERFLOW7 RESET8 UNSUPPORTED9. reason은 마지막 처리 결과 진단으로 사용하며 전체 readiness는 flags/surface/freshness와 함께 판단한다.

SYNC/START/END/QUERY에 응답하며, 활성/노출 세션에서는10Hz 주기 STATUS를 보낸다. PAD/MOTION별 ACK는 보내지 않는다. seq로 쌍의 commit 여부를 확인한다. 응답은nonblocking이라 손실될 수 있다. Python control 요청은 동일 프레임을 재전송하고 관측은 캐시를 재전송하지 않는다. 주기 STATUS가250ms 이상 없으면 Python 송신 API가 오류를 낸다. 응답지연이 큰 SYNC는 정확한 clock으로 인정하지 않는다.

`observations_ready`는 active/fresh/recent ToF 및 Flow 또는 vision 사용을 나타낸다. **하강·접지·모터정지 허가가 아니다.** END 시 risk가 남으면 EXIT다. `LOCKED`는 바닥에서 재부팅·기준 재설정이 필요한 상태다.
