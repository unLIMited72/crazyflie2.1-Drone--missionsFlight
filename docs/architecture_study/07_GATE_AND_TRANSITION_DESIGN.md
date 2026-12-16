# Gate 와 미션 전환 설계

## 현 구현과 독립 Child 권고

CODE_VERIFIED: dynamic_drone_gate_core/src/gate_core.cpp 는 acquisition, pixel margin, alignment dwell, passage prediction 및 post-gate clearance 를 관리한다. M1/M2 child 내부에서 사용한다. known opening width·고정 pixel thresholds·기존 카메라 형상은 실기체에 그대로 유효하지 않다(01). 문 형상과 네모 링은 PROPOSED 공통 opening polygon 으로 표현할 수 있으나 문은 하단 바가 없고 네모 링은 있으므로 floor clearance 와 underside collision 을 구분해야 한다.

## GateGeometry 계약

| 필드 | 의미·단위·유효성 |
|---|---|
| id/type | unique ID, door 또는 rectangular_ring, 필수 |
| pose/frame | T_map_gate, m 및 normalized quaternion, 필수 |
| width/height/depth | 실제 개구부 m·두께 m, 양수; 측정 오차 포함 |
| opening_polygon | gate plane 의 2D vertex[m], simple polygon, 필수 |
| normal_vector | 진행 방향을 정의하는 unit vector, 필수 |
| approach_side | signed distance 의 진입측, normal 과 일관 |
| lower_bar/floor | 바 존재 여부와 지면 높이; UNKNOWN 이면 통과 자격 없음 |
| exit_free_volume | 통과 후 제동 가능한 3D 영역, 필수 |
| clearance/error/confidence | m 단위 envelope margin·측정오차·근거, 필수 |
| version/valid_until | 설정·관측 epoch 와 시간 유효성 |

마커 유무와 부착 transform 은 optional 이다. 마커가 없어도 edges/corners 와 prior 로 pose 를 추정하되 plane normal ambiguity 가 해소되지 않으면 통과하지 않는다. 일부만 보이는 Gate 는 알려진 prior 의 불확실성을 제한할 수 있어야 하며 missing boundary 를 임의 완성하지 않는다.

## FSM 과 통과 검증

```mermaid
stateDiagram-v2
 [*] --> SEARCH
 SEARCH --> APPROACH: gate candidate plus prior
 APPROACH --> ALIGNMENT: staging reached
 ALIGNMENT --> PASSAGE_ARMED: pose speed yaw and uncertainty qualified
 PASSAGE_ARMED --> CROSSING: owner and corridor lease acknowledged
 CROSSING --> POST_CLEARANCE: rear envelope crosses far face
 POST_CLEARANCE --> COMPLETED: exit braking region reached
 PASSAGE_ARMED --> APPROACH: observation qualification revoked
 CROSSING --> RECOVERY_EXIT: bounded committed fallback
 RECOVERY_EXIT --> FAILED: unable to certify exit
```

진행 방향 signed distance s=n·(p−p_gate). 완료는 s > depth/2 + vehicle_rear_extent + E_s 이고, swept envelope 의 개구부 포함 증거와 exit 도달을 함께 요구한다. 좌표는 04 를 따른다. 영상에서 사라진 것만으로 완료하지 않는다.

PROPOSED: rotor 외형, roll/pitch 변화, yaw, latency, 위치오차를 포함한 3D swept volume 을 검사한다. 접근은 06 의 제동거리식, 통과는 exit 까지의 오차전파를 사용한다. Gate 개수·형상·순서는 config 로 변경한다.

## 제어권 handoff transaction

| 이벤트 | 증거 | owner 처리 |
|---|---|---|
| M1_TASK_DONE | marker-route 과제 완료 | 즉시 M2 로 변경하지 않음 |
| GATE_READY | staging, geometry qualification | Gate child PREPARED |
| GATE_ACTIVE | router generation 갱신 ack 와 fresh goal | Gate 단독 owner |
| GATE_CLEARED | rear envelope 와 exit region | 다음 child 초기화 |
| NEXT_READY | 목표/상태/config hash 확인 | 다음 child PREPARED |
| NEXT_ACTIVE | 새 generation ack 와 setpoint ready | 이전 lease 만료 후 시작 |

독립 Gate Child 는 Top-Level 에서 관찰하기 쉽고 Gate 없는 순서도 설정할 수 있다. Child 내부 Gate 는 변경 범위가 작지만 완료 의미와 owner 경계를 숨기므로 최종안에서는 선택하지 않는다. 이전 owner 정지 → neutral trajectory 유지 → 새 generation commit → fresh setpoint 확인을 하나의 transaction 으로 처리한다. 늦은 명령은 run/generation/sequence 로 거부한다. neutral hover 도 drift 상태에서는 안전하지 않을 수 있으므로 검증한 handoff tube 안에서만 허용한다.

Timeout 이나 Child crash 시 두 owner 를 동시에 활성화하지 않는다. 다음 Child 가 준비되지 않으면 Gate 뒤 안전 staging 을 유지하고 budget 초과 시 ABORT 한다. 구체적 deadline 은 상태·명령 지연을 측정한 후 정한다.
