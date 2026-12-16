# M1 마커 탐색과 경로 이동 재설계

## 근거와 권고

CODE_VERIFIED: 기존 dynamic_drone_m1_guidance/{src/core.cpp,src/node.cpp,config/m1_guidance_integrated_gate.yaml}는 marker 관측·기체 상태를 이용한 접근/회전/복구와 공통 GateCore 를 포함한다. 현재 native camera calibration/ego association 을 전제로 한 결과다. 파일별 주기·topic·상태전이는 01 부록에 기록했다. 실기체 160×160 성공률은 UNKNOWN.

PROPOSED: 후보 A(waypoint 수정)와 B(탐색영역→정밀접근)를 결합하고, 관측이 충분할 때만 C(landmark map 갱신)를 추가한다. D 의 시각 상대유도는 접근 말기에 제한한다. 명령했던 상대 이동량을 실제 위치로 누적하지 않는다. 상대 목표는 요청 당시 유효한 source-state pose 에서 odom 목표로 고정하고, 실제 추정 위치로 도달을 판정한다.

## 인지와 관측 qualification

1. 160 모드 보정 K,D 와 실측 black code size 로 ID/코너를 검출한다. 보정 절차는 04.
2. 작은 코드는 ID·bearing 만 사용한다. corner refinement 는 작은 edge 에서 노이즈를 키울 수 있으므로 pixel span 별 실측 오차로 허가한다. 부분 가림은 정상 ID/pose 가 없으면 incomplete observation 이다.
3. PnP reprojection 오차뿐 아니라 positive depth, view angle, corner uncertainty, temporal innovation 을 검사한다. 작은 reprojection 이 정확한 depth 의 충분조건은 아니다.
4. expected ID/order 를 scenario 에서 읽고, 동일 frame 중 duplicate ID 는 pose 용으로 거부한다. 물리적으로 같은 ID 가 여러 곳에 쓰이면 instance disambiguation 이 필요하다.
5. 서로 다른 마커의 상대 배치와 route prior 의 일관성을 확인한다. map 불일치를 즉시 EKF reset 으로 해결하지 않는다.

## 제안 FSM

```mermaid
stateDiagram-v2
 [*] --> INIT
 INIT --> NOMINAL_SEARCH: takeoff child qualification
 NOMINAL_SEARCH --> ACQUIRE: expected ID candidate
 ACQUIRE --> REFINE: independent observations agree
 REFINE --> APPROACH: bounded pose and feasible corridor
 APPROACH --> VERIFY: actual pose and speed inside goal region
 VERIFY --> NEXT: ordered task evidence latched
 NEXT --> NOMINAL_SEARCH: target remains
 NEXT --> TASK_COMPLETE: all targets verified
 ACQUIRE --> REACQUIRE: evidence budget exceeded
 APPROACH --> HOLD: stopping budget insufficient
 HOLD --> REACQUIRE: safe observable staging
 REACQUIRE --> NOMINAL_SEARCH: revised search approved
 REACQUIRE --> ABORT: retries or safe region exhausted
```

Gate 는 이 FSM 밖의 독립 child 로 07 에서 정의한다. TAKEOFF 는 전체 manager 의 별도 child 이며 M1 INIT 이 다시 ARM 하지 않는다.

| 상태 | 진입·완료 조건 | Timeout/복구·안전 동작 |
|---|---|---|
| INIT | owner lease 와 config hash, odom/map/yaw valid | 불일치시 시작 거부 |
| NOMINAL_SEARCH | collision-free tube 와 유효 drift budget; expected region 도착 | 구간 소요시간 bound 초과시 staging HOLD |
| ACQUIRE | expected ID, 새 frame identity | 독립 관측 부족시 제한 yaw scan; 무제한 이동 금지 |
| REFINE | 시간결합 유효, pose consistency | pose 불가시 bearing-only 정렬/재관측 |
| APPROACH | stopping corridor 와 marker standoff 유효 | 매 tick 관측·state budget 재검사, 초과시 감속 |
| VERIFY | 실제 pose/speed 조건 + 목표 ID/order 충족 dwell | 명령 완료응답만으로 완료 금지 |
| NEXT | run/target transaction 완료 latch | 중복 이벤트는 같은 ack 만 반환 |
| REACQUIRE | 마지막 안전 staging 과 uncertainty 여유 | 거리·횟수·시간 budget 초과면 ABORT |

각 deadline 은 path length/보수적 속도+관측 대기 budget 으로 계산하고 실험으로 상한을 정한다. 수치를 이번 연구에서 확정하지 않는다.

## 명령과 누락 정책

안전한 넓은 이동 구간은 local-world trajectory 또는 GoTo 후보, 목표 변경이 많은 접근은 world velocity+yaw rate 후보로 비교한다. High-level GoTo 는 취소·중단·저수준 takeover 계약을 검증하기 전 병행 사용하지 않는다. yaw 회전 후 body→world 변환은 최신 유효 orientation 으로 수행하며, 목표 frame 을 임의로 바꾸지 않는다.

영상 없이 허용 이동거리 L 은 남은 free corridor C 보다 작아야 한다: L + d_stop + E_pose + E_map < C. drift/time uncertainty 가 커지면 nominal route 도 신뢰할 수 없다. 영상이 없는 상태로 marker 완료를 선언하지 않는다. 마지막 마커로 돌아가는 복구도 역방향 통로가 지도와 상태 오차로 검증될 때만 허용한다.

## 검증과 한계

PROPOSED 시험: ID 순서 교환, marker 위치/yaw 변경,160 에서 pixel-size 별 detection-only/pose 오차, 9 회 수신 패턴, 초기 yaw/위치 오차, drift injection, duplicate completion, out-of-order 관측. 성공조건은 충돌 없음·정해진 순서 실제 목표영역 방문·bounded uncertainty 이며 시간초과는 실패다. 현재 이 실험은 NOT_RUN. 명암·반사·가림과 비행 중 motion blur 때문에 정적 Spawn 영상 인식 성공을 M1 성공으로 일반화하지 않는다.
