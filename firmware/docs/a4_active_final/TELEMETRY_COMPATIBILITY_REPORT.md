# Telemetry compatibility

621 logs/351 params. 이전 ELF 611개와 실기체 CSV 584개를 이름+numeric type으로 모두 비교 PASS.
기존 347 parameters도 이름/타입 보존. 저장 ID는 바뀔 수 있으므로 Host는 TOC 이름으로 resolve.
기존 ddHealth bit 정의/gyro/Quaternion Body→World XYZW/World·Body velocity/range.zrange 의미 유지.
ELF만으로 단위/의미를 증명하지 않으므로 관련 raw drivers/ddHealth/mm_flow/mm_tof/Commander/PID/Supervisor
소스 동일성도 검사했다. A4 기본 실행/복구 정책 변경은 의도한 기능 변경이며 이전 상태 전이와 동일하다는 뜻은 아니다.

기존 A-H/I-L Python 구성 AST 동일. 기본 receiver A-H, --a4-diagnostics I-L 추가 의미 유지.
새 --flight-readiness 옵션은 I-L+M-N을 추가. 신규 없는 firmware에서는 missing/UNAVAILABLE, 정상 가정 없음.
JSONL 기존 기본 필드 유지; values.readiness와 raw 신규 필드만 추가. reset에서 기존 상태와 M/N을 무효화.
Host 기본 field 유효성/연결손실/24bit timestamp unwrap/monotonic 처리 유지.

## 새 로그: ddReady

| 이름 | 타입 | 의미/단위/초기값 |
|---|---|---|
| flags | uint16 | 아래 fact mask; reset0, 다음 EKF tick 갱신 |
| ekfGen | uint32 | 실제 EKF init 횟수, boot init부터1, modulo |
| relHeight | float | 최근 surface projected conservative 거리 m; 미확인NaN |
| bootCount | uint32 | PAD 이전 bootstrap NORMAL 성공 누적, 초기0 |
| groundAge | uint16 | 최근 Ground actual update ms, 아니면65535 |
| blocked | uint8 | recovery failure0..5, reset1; Flow 평가시 갱신 |
| velVar | float | 최근 Flow/Ground 평가의 max(Ppxpx,Ppypy), (m/s)², NaN |
| minHeight | float | 적용된 low threshold m=.10 |
| hyst | float | high-low m=.03 |
| policy | uint8 | bit0bootstrap,1postPad,2legacy override; tick 갱신 |

flags bits:0 ACTIVE hybrid+guard;1 recent Ground;2 recent accepted ToF;3ISO;4NORMAL;
5 initial bootstrap pending;6ISO and no recovery streak;7 model-reset age>=500ms;
8 Ground innovation consistent within surfTol;9 height qualified;10 recent actual Flow this generation;
11 PAD accepted history since boot. bit8은 실제 바닥 원점 증명이 아니다. bit6은 현재 대기 fact이지 영구 실패가 아니다.
각 log는 EKF owner가 갱신; 블록은 log task가 읽어 acquisition 동시 snapshot 보장 없음.

새 param ddBootstrap.enabled uint8=1,postPad uint8=0,minHeight float=.10,hyst float=.03.
기존 recovery=0을 모두금지로 해석하던 Host는 FLOW_RECOVERY_POLICY의 migration을 따라야 한다.

## 블록 검증 결과

```
A: 24 bytes, 20 Hz
B: 16 bytes, 20 Hz
C: 24 bytes, 20 Hz
D: 22 bytes, 10 Hz
E: 10 bytes, 10 Hz
F: 18 bytes, 10 Hz
G: 9 bytes, 5 Hz
H: 12 bytes, 5 Hz
I: 20 bytes, 20 Hz
J: 11 bytes, 10 Hz
K: 20 bytes, 10 Hz
L: 24 bytes, 5 Hz
M: 17 bytes, 10 Hz
N: 13 bytes, 5 Hz
A-H packets/s 100.0 bytes/s incl 5-byte CRTP/log overhead 2385.0
I-L packets/s 45.0 bytes/s incl 5-byte CRTP/log overhead 1055.0
M-N packets/s 15.0 bytes/s incl 5-byte CRTP/log overhead 310.0
All packets/s 160.0 bytes/s incl 5-byte CRTP/log overhead 3750.0
PASS: 611 log names/numeric types, 347 param names/types; A-H and I-L AST identical
PASS: raw sensor drivers, ddHealth, Supervisor, mm_tof/mm_flow unchanged from prior A4; PID/Commander/Kalman core unchanged from HEAD
{"ddReady.flags": 2, "ddReady.ekfGen": 3, "ddReady.relHeight": 7, "ddReady.bootCount": 3, "ddReady.groundAge": 2, "ddReady.blocked": 1, "ddReady.velVar": 7, "ddReady.minHeight": 7, "ddReady.hyst": 7, "ddReady.policy": 1}
{"ddBootstrap.enabled": 8, "ddBootstrap.postPad": 8, "ddBootstrap.minHeight": 6, "ddBootstrap.hyst": 6}

```

M flags/ekfGen/relHeight/bootCount/groundAge/blocked=17B10Hz, N velVar/minHeight/hyst/policy=13B5Hz.
전체14블록은 firmware16 제한, 변수 operation128 제한, 개별26B 제한 이내.
전체160 packet/s,3750B/s는 CRTP/log5B overhead 포함; RF ACK/retry/TOC/poll overhead 미포함.
Commander20Hz를 더하면 최소180 packets/s의 작업량이며 실제 uplink/downlink scheduling 처리량은 미검증.
상세 진단을 끄면 기존100packet/s. 이전2999패킷 실측은 이전 펌웨어 결과이며 새 성능 PASS 근거가 아니다.

읽기 전용 실행 예(이번 작업에서 radio 연결 실행 안 함):
`./.venv/bin/python dd_telemetry_receiver.py --uri radio://0/80/2M --flight-readiness`
이 옵션은 파라미터/비행 명령을 보내지 않으며 readiness facts 수신이다. 평가 모듈은 별도로 호출한다.


기준: 2026-11-17, HEAD `d794c5ca081d19aa1e1bbcb6fd4a3711784fb8b1`, branch `feature/a4-active-final-flight-candidate`, 미커밋 사용자 작업 보존. Final Candidate는 빌드 후보이며 비행 안전성 인증이 아니다. REAL HARDWARE VALIDATION: NOT PERFORMED. FLASH EXECUTED: NO.
