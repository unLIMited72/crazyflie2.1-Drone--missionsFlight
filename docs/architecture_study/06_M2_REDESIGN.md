# M2 Ring Pillar Wall 재설계

## 코드 근거와 공통 설계

CODE_VERIFIED: dynamic_drone_m2_perception/src/{ring_detector_core,ring_tracker_core,block_geometry_core,wall_geometry_core}.cpp 와 dynamic_drone_m2_guidance/src/{core,block_core,wall_core}.cpp 에 링 검출·추적, 지면 접점 gap 기하, 벽 우회 및 능동 관측이 있다. wall_geometry_core.cpp 에는 321 pixel 경계 등 324 폭 의존 조건이 있으며 무조건 160 에 축소 적용할 수 없다. block gap 검증은 원형 pillar 의 앞면·뒷면·가려짐 검증과 다르다.

PROPOSED 공통 ObstacleTransaction 을 두고 Perception/Geometry/PassageStrategy plugin 을 바꾼다. 완전 독립 FSM 3 개는 timeout/owner/완료 검증을 중복시키므로 비추천이다. 다만 ring crossing 과 wall bypass 의 경로 형태를 동일 control law 로 강제하지 않는다.

## 장애물별 관측

| 대상 | 후보 알고리즘 | 기하·불확실성 |160 영상에서 위험·대응 |
|---|---|---|---|
| Ring | grayscale contour hierarchy, ellipse fit, edge tracking | 개구부 polygon/plane, 알려진 직경으로 depth | oblique view·부분경계는 depth 모호; staging 재관측 |
| Pillar | 수직 edge, 바닥접점, 다중시점 triangulation | 두 기둥 실체의 좌우 경계와 swept gap | block 의 평평한 면 가정은 부적합; 뒤쪽 최소폭 확인 |
| Wall | 끝단/바닥 edge, line·corner fitting | wall polygon 과 안전 우회 tube | 끝이 화면 밖이면 gap 을 비어있다고 추정 금지 |

흑백 160 에서 색상 segmentation 은 단독 기본안으로 채택하지 않는다. 현장 grayscale 대비를 측정하고 크기/pose prior 와 결합한다. 링 image width≈fD/Z 는 정면·작은 왜곡 가정이며 ellipse minor axis 를 그대로 실제 폭으로 쓰지 않는다. 마커 pose 는 장애물 geometry 를 대체하지 않고 marker→obstacle transform 이 측정됐을 때만 prior 가 된다.

Pillar 바닥 ray 와 ground plane 의 교점은 camera height/attitude/평면이 알려져야 계산된다. 수평선 부근 ray 는 수직 성분이 작아 오차가 발산하므로 거부한다. ToF 가 로버나 장애물을 보면 ground height 가정도 깨진다. lateral active view 는 사전 검증한 공간에서만 수행하고 ego drift·지연이 parallax 와 섞이지 않도록 timestamp 결합한다.

Wall 은 좌우 bypass 후보 각각에 대해 벽 옆 clearance, 경기장 경계, 후방 끝단, 재진입 경로를 검증한다. 고도 상한을 모르면서 벽 위를 넘는 전략을 쓰지 않는다. yaw 회전으로 이미지가 바뀌는 동안 과거 pixel boundary 를 현재 corridor 로 사용하지 않는다.

## 충돌 여유와 진행 조건

공통 free-space 는 obstacle opening 을 기체 swept envelope 로 침식한 집합이다. 보수적 횡방향 조건은 W_gap > D_rotor + 2(m_structure + E_lateral + E_time + E_attitude). 이득이나 고정 pixel margin 이 아닌 실측 rotor 외곽을 사용한다. 확률값 kσ는 covariance 보정이 확인된 경우에만 쓰며 그렇지 않으면 bounded error 를 쓴다.

정지거리 d_stop = v τ_total + v²/(2 a_brake_min) + E_longitudinal + margin. a_brake_min 은 실제 하중·배터리에서 측정한 보수값이어야 한다. 알려진 waypoint-only 우회는 관측부족 위험, vision-only 유도는 지연 위험이 있다. 권고는 waypoint staging→active observation→vision alignment→uncertainty-qualified passage 다.

## 공통 FSM

```mermaid
stateDiagram-v2
 [*] --> SEARCH
 SEARCH --> STAGING: prior route qualified
 STAGING --> ACTIVE_OBSERVATION: stopped in safe region
 ACTIVE_OBSERVATION --> ALIGN: geometry bounded
 ALIGN --> PRECHECK: relative speed and heading qualified
 PRECHECK --> PASSAGE: swept tube and exit space certified
 PASSAGE --> CLEARANCE_CONFIRM: plane or bypass end crossed
 CLEARANCE_CONFIRM --> NEXT_OBSTACLE: entire envelope clear
 PRECHECK --> HOLD: stale or ambiguous observation
 ACTIVE_OBSERVATION --> RECOVER: observation budget exceeded
 PASSAGE --> COMMITTED_EXIT: stopping inside is less safe
 RECOVER --> ABORT: safe budget exhausted
```

| 상태 | 위치·속도 | 인지·시간 | 실패시 |
|---|---|---|---|
| SEARCH/STAGING | obstacle 전의 collision-free staging | state fresh, map version fixed | 감속 후 HOLD |
| ACTIVE_OBSERVATION | 제자리/제한 lateral safe tube | 다른 관측 epoch, geometry consistency | 제한 횟수 재관측 |
| ALIGN | normal 방향, 횡오차·yaw·속도 한계 | calibrated pose·age bound | staging 으로 복귀 |
| PRECHECK | 입구 전 정지 가능한 지점 | opening erosion, pass-time uncertainty bound | 진입 거부 |
| PASSAGE | 가감속 제한, 한 corridor lease | commit 시 확보한 전체 통과 tube 유지 | 가장 안전한 exit/stop 경로 |
| CLEARANCE_CONFIRM | rear envelope 와 obstacle plane/끝단 분리 | odom 실제 진행+불확실성 | frame disappearance 만으로 완료 금지 |

상태별 timeout 은 관측 및 제동 budget 으로 계산한다. PASSAGE 중 영상 유실의 대응을 무조건 STOP 으로 고정하지 않는다. 진입 전부터 entry-stop·commit-exit·post-stop 대안을 준비한다.

## 0.5 초 1 초 2 초 영상 단절 시험

이 시간은 스트레스 시나리오이며 안전 임계값이 아니다. 매 경우 free distance − d_stop − propagated error 를 계산한다. 양수이면 staging 접근 일부만 허용하고, 음수면 즉시 감속한다. 통과 직전은 세 경우 모두 관측 age budget 이 초과되면 PRECHECK 를 해제한다. 이미 commit 한 passage 는 새 관측 없이도 exit 까지의 uncertainty tube 가 opening 에 포함되는 경우만 유지한다. 2 초 동안 geometry bounds 를 유지하지 못하면 해당 진입 계획 자체를 부적격으로 처리한다.

## 검증

160 mono 링 contrast/ellipse angle sweep, pillar 원형·가림·간격 변화, wall 길이/yaw/끝단 offscreen, calibration/ToF 오차,9 회 burst 와 단절, braking confidence 를 조합한다. 최소 clearance·false free-space·무관측 commit 발생 수를 측정한다. 기존 block/wall core 가 존재한다는 사실을 실기체 160 성공으로 표현하지 않는다.
