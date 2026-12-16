# 아키텍처 후보 비교

PROPOSED: 아래 평점은 설계자의 상대평가이며 성공확률·벤치마크가 아니다. 실측 근거는 02, 코드 근거는 01 이다. 영상 gap 최대 3.36s, B Radio 블록 5Hz, M3 속도제약 때문에 영상주도 제어를 그대로 유지할 수 없다.

## 후보별 구조

```mermaid
flowchart LR
 subgraph A[후보 A]
 A1[Nominal route] --> A2[State follower]
 A3[Visual event] --> A1
 end
 subgraph B[후보 B]
 B1[Radio plus landmark observations] --> B2[Local map] --> B3[Planner]
 end
 subgraph C[후보 C]
 C1[Belief propagation] --> C2[Risk and observation planner] --> C3[Control]
 end
 subgraph D[후보 D]
 D1[Nominal trajectory] --> D2[Common follower]
 D3[Lightweight landmark map] --> D1
 D4[Uncertainty guards] --> D2
 D4 --> D5[Mission-specific passage or intercept]
 end
```

A 는 구현·디버깅이 가장 쉽고 기존 router 를 재사용한다. 그러나 radio drift 와 capture-time 미확인으로 waypoint correction 이 잘못될 때 위험하며 M3 에는 표적 운동추정이 별도로 필요하다. CPU 는 waypoint/간단 보정 수준으로 낮음(질적 추정).

B 는 재관측과 경로 변경을 일관되게 관리한다. 알려진 arena 의 landmark graph 와 제한된 map→odom 정렬이면 충분할 가능성이 높다. 전체 monocular SLAM 은 160 mono·프레임 단절·scale·yaw observable 조건과 복잡도를 늘리므로 기본안에서 제외한다. 지도와 ego 오차의 상관관계를 무시하면 자신감만 증가한다. map 최적화 범위를 제한해야 한다.

C 는 불확실성이 큰 경우 감속/관측을 선택하기 쉽지만 covariance 자체가 틀리면 안전하지 않다. POMDP·belief-space MPC 는 모델·튜닝·현장 디버깅 부담이 가장 높다. 단순 uncertainty guard 와 full optimal controller 는 별개다. Radio5Hz 자료만으로 고차 동역학 모델을 식별할 수 없다.

D 는 A 의 연속 추종에 B 의 소규모 landmark map, C 의 단순 risk guard 를 붙인다. M1/M2/M3 control law 는 다르지만 goal/trajectory/router 계약을 통일한다. 장점은 영상 단절 중 안전경로 추종과 고위험 통과 금지를 함께 표현하는 것. 단점은 module 경계·시간·covariance·owner 통합 오류가 늘어나는 것. 상용 수준 SLAM/POMDP/IMM/MPC 를 한꺼번에 넣지 않는 범위 제한이 필수다.

## 가중치 평가

1=불리,5=유리. 계산량·복잡도·튜닝·위험은 작을수록 높은 점수다. 가중치 합 100. 평점 차이는 전문가 가설이며 TO_BE_MEASURED 로 갱신한다.

| 기준 | 가중치 | A | B | C | D |
|---|---:|---:|---:|---:|---:|
| 실제 구현 가능성 |10|5|3|2|4|
| 재사용성 |5|5|3|2|4|
| 영상 단절 강건성 |12|3|4|4|4|
| Radio drift 강건성 |10|2|4|4|4|
| 충돌 회피 구조 |15|2|3|4|4|
| 명령 연속성 |8|4|4|3|4|
| ROS 복잡도 |5|5|3|2|3|
| 계산량 |3|5|3|2|3|
| 튜닝 용이성 |4|4|3|1|3|
| 현장 설정 |6|4|4|3|4|
| 디버깅 |5|5|3|1|3|
| M1 적합성 |4|4|4|3|4|
| M2 적합성 |5|2|3|4|4|
| M3 적합성 |5|1|3|3|3|
| 실기체 적용 위험 |3|2|3|2|3|

가중 평균: A=3.35, B=3.40, C=2.98, D=3.75. M1/M2/M3 점수는 성공 가능성의 정성 순위이며 실험 성공률이 아니다.

## 선택과 반론

추천은 범위를 제한한 D 다. 후보 A 만으로는 drift·지연·M3 운동을 제대로 다루지 못하고, B 만으로는 충돌·observability qualification 이 부족하다. C 의 full optimization 은 필요한 측정과 모델이 없고 구현위험이 크다. 다만 D 도 시간이 모자라면 A+안전 guard 를 우선 구현하고 map/intercept 를 단계적으로 추가한다. 관측 시점 복원이나 부하 시험이 실패하면 D 점수를 낮추고 정지 관측 기반 저속 A/B 로 축소한다. M3 는 별도의 physical feasibility gate 가 통과되지 않으면 어느 후보에서도 성공 가능이라고 판정하지 않는다.

평가 민감도: 가중치 각±20% 재정규화와 점수±1 의 범위로 순위 안정성을 검토하는 것을 제안한다. 이 민감도 실험은 아직 수행하지 않았다. full C 가 더 높은 안전성을 증명한 데이터는 없다.
